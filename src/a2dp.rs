//! The A2DP source: an SBC-encoded tone streamed to the paired sink.
//!
//! [`A2dpTone`] owns the A2DP source facade, the PCM ring it encodes from, and
//! the [`Tone`] oscillator that fills the ring. The AVDTP PSM is registered once
//! the controller is ready, and every service pass drives the facade's actions,
//! tops up the PCM ring, and sends the RTP packets it produces. A sink that
//! opens the AVDTP signaling channel itself is allowed to drive the setup;
//! otherwise the source initiates after a short grace period.

use bt_classic_a2dp::codec::{Capabilities, MAX_PCM_SAMPLES, Preferences, SamplingFrequency};
use bt_classic_a2dp::{A2dpEvent, A2dpSource, DEFAULT_PCM_SAMPLES, SourceConfig, SourceState};
use bt_classic_core::pcm::PcmRing;
use bt_classic_core::{
    BdAddr, ConnHandle, Duration, Error as CoreError, Event, Instant, PendingActions, StackOps,
};
use defmt::{debug, info, warn};
use static_cell::StaticCell;

use crate::tone::{FREQUENCY_HZ, Tone};

/// Encoded PCM. `StaticCell` hands out the `&'static mut` that `PcmRing` needs.
static PCM: StaticCell<[i16; DEFAULT_PCM_SAMPLES]> = StaticCell::new();

/// How long to wait before reconnecting the profile after a failure.
const RETRY_DELAY: Duration = Duration::from_secs(2);

/// How long to wait for the sink to open the AVDTP signaling channel itself.
///
/// Many sinks, including the Bose QC35, are the AVDTP initiator: they open the
/// signaling channel and send Discover, GetCapabilities, SetConfiguration, and
/// Open themselves. A source that opens its own signaling channel first races
/// those commands and can leave both sides waiting forever. Give the peer this
/// long to claim the channel, then initiate setup if it did not.
const PEER_INITIATE_GRACE: Duration = Duration::from_secs(1);

/// SBC frames per RTP packet.
///
/// Three frames is about 8 ms at 48 kHz. The MTU would allow five, but smaller
/// packets cut the packetisation part of the latency in half.
const FRAMES_PER_PACKET: u8 = 3;

/// How much audio to keep queued in the PCM ring, in SBC frames.
///
/// Enough for several full packets, so the encoder is never handed an
/// almost-empty ring and forced into one-frame packets.
const TARGET_BUFFERED_FRAMES: usize = 8;

/// The A2DP source facade and its tone generator.
pub struct A2dpTone {
    source: A2dpSource<'static>,
    pending: PendingActions,
    tone: Tone,
    /// Set after a profile failure, so a reconnect cannot hammer the peer.
    retry_at: Option<Instant>,
    /// When to open the signaling channel if the peer has not done so first.
    initiate_at: Option<Instant>,
    psms_registered: bool,
}

impl A2dpTone {
    /// Creates the source, encoding from the static PCM ring.
    pub fn new() -> Self {
        let preferences = Preferences {
            // SBC supports 48 kHz on every A2DP sink, so asking for it first
            // keeps the tone at a rate most sinks handle without resampling.
            frequency: SamplingFrequency::Hz48000,
            ..Preferences::default()
        };
        let config = SourceConfig {
            local_capabilities: Capabilities::a2dp_mandatory(),
            preferences,
            frames_per_packet: FRAMES_PER_PACKET,
            ..SourceConfig::default()
        };
        let source = A2dpSource::new(config, PcmRing::new(PCM.init([0; DEFAULT_PCM_SAMPLES])))
            .expect("A2DP source configuration");

        Self {
            source,
            pending: PendingActions::new(),
            tone: Tone::new(),
            retry_at: None,
            initiate_at: None,
            psms_registered: false,
        }
    }

    /// Applies a core event.
    pub fn on_event(&mut self, now: Instant, event: &Event<'_>) {
        if let Err(error) = self.source.handle_core_event(now, event) {
            warn!("a2dp: input rejected: {}", error);
        }
    }

    /// Registers the AVDTP PSM.
    ///
    /// A source normally opens the signaling channel itself, but registering
    /// the PSM also lets a sink that initiates the connection reach us.
    pub fn register(&mut self, stack: &mut impl StackOps) {
        if self.psms_registered {
            return;
        }
        match self.source.register_psms(stack) {
            Ok(()) => self.psms_registered = true,
            Err(error) => debug!("a2dp: registering the AVDTP PSM failed: {}", error),
        }
    }

    /// Points the facade at an established, secure ACL link.
    ///
    /// Cheap to call every pass: it only acts while the facade is idle, and a
    /// recent failure holds it back until [`RETRY_DELAY`] has elapsed.
    pub fn attach(&mut self, now: Instant, handle: ConnHandle, addr: BdAddr) {
        if !matches!(self.source.state(), SourceState::Idle) {
            return;
        }
        if let Some(at) = self.retry_at
            && !Instant::reached(now, at)
        {
            return;
        }
        self.retry_at = None;

        // A sink that opened the signaling channel itself is driving the
        // setup. Answer its commands as the AVDTP acceptor instead of opening
        // a second channel.
        if self.source.session().signaling_cid().is_some() {
            self.initiate_at = None;
            return;
        }

        // Give the peer a chance to initiate; see [`PEER_INITIATE_GRACE`].
        match self.initiate_at {
            None => {
                self.initiate_at = Some(now.wrapping_add(PEER_INITIATE_GRACE));
                info!("a2dp: waiting for the sink to open AVDTP");
                return;
            }
            Some(at) if !Instant::reached(now, at) => return,
            Some(_) => {}
        }
        self.initiate_at = None;

        info!("a2dp: opening a tone stream to {}", addr);
        // The peer is already connected and its class of device said it renders
        // audio, so skip the SDP search and go straight to AVDTP.
        if let Err(error) = self.source.connect_direct(now, handle, addr) {
            warn!("a2dp: connecting to {} failed: {}", addr, error);
            self.retry_at = Some(now.wrapping_add(RETRY_DELAY));
        }
    }

    /// Applies facade actions, feeds the tone, and sends the media.
    pub fn service<S: StackOps>(&mut self, now: Instant, stack: &mut S) {
        if let Err(error) = bt_classic_core::drive(&mut self.source, stack, now, &mut self.pending)
        {
            warn!("a2dp: action failed: {}", error);
        }

        while let Some(event) = self.source.poll_event() {
            self.on_profile_event(now, event);
        }

        self.feed();

        // `poll_media` only produces when the pacing deadline is due.
        while let Some(media) = self.source.poll_media() {
            match media.apply(stack) {
                Ok(()) => {}
                Err(CoreError::WouldBlock) => {
                    // A busy channel drops the packet; the sink conceals it as a
                    // gap and the next packet carries the marker.
                    debug!("a2dp: media channel busy, packet dropped");
                }
                Err(error) => debug!("a2dp: media send failed: {}", error),
            }
        }
    }

    /// Returns the next facade or retry deadline.
    pub fn next_deadline(&self) -> Option<Instant> {
        bt_classic_core::earliest([self.source.next_deadline(), self.retry_at, self.initiate_at])
    }

    /// Expires the facade's timers.
    pub fn handle_timeout(&mut self, now: Instant) {
        self.source.handle_timeout(now);
    }

    /// Returns whether audio is currently streaming.
    pub fn streaming(&self) -> bool {
        matches!(self.source.state(), SourceState::Streaming)
    }

    /// Returns whether a stream is being negotiated or is running.
    fn feeding(&self) -> bool {
        matches!(
            self.source.state(),
            SourceState::Opening | SourceState::Streaming
        )
    }

    /// Logs a profile event and reacts to state changes.
    fn on_profile_event(&mut self, now: Instant, event: A2dpEvent) {
        match event {
            A2dpEvent::Connected { handle, addr } => {
                // A fresh ACL link starts a fresh setup attempt.
                self.retry_at = None;
                self.initiate_at = None;
                info!("a2dp: connected to {} on {}", addr, handle)
            }
            A2dpEvent::Configured { codec, .. } => {
                let sample_rate = codec.sample_rate();
                let channels = codec.channels();
                self.tone.set_format(sample_rate, channels);
                info!(
                    "a2dp: {} Hz, {} channel(s), streaming a {} Hz tone",
                    sample_rate, channels, FREQUENCY_HZ
                );
            }
            A2dpEvent::Streaming { handle } => info!("a2dp: streaming on {}", handle),
            A2dpEvent::Suspended { .. } => info!("a2dp: stream suspended"),
            A2dpEvent::Disconnected { reason, .. } => {
                info!("a2dp: disconnected: {}", reason);
                self.retry_at = None;
                self.initiate_at = None;
            }
            A2dpEvent::SecurityRequired { .. } => debug!("a2dp: link security required"),
            A2dpEvent::DelayReported { delay, .. } => {
                debug!("a2dp: sink reports {} tenth(s) of a ms of delay", delay)
            }
            A2dpEvent::PcmUnderrun { frames, .. } => {
                debug!("a2dp: {} frame(s) of PCM underrun", frames)
            }
            A2dpEvent::PcmOverrun { frames, .. } => {
                debug!("a2dp: {} frame(s) of PCM overrun", frames)
            }
            A2dpEvent::RtpLoss { lost, .. } => debug!("a2dp: {} SBC frame(s) lost", lost),
            A2dpEvent::Error(error) => {
                // Abandon the attempt and let `attach` start over once the link
                // is quiet; a stale negotiation would wedge the facade.
                warn!("a2dp: {}", error);
                let _ = self.source.disconnect(now);
                self.retry_at = Some(now.wrapping_add(RETRY_DELAY));
                self.initiate_at = None;
            }
        }
    }

    /// Keeps the PCM ring stocked with tone while a stream can consume it.
    ///
    /// Feeding through [`A2dpSource::buffered_frames`] keeps the ring at a few
    /// packets, so [`A2dpSource::poll_media`] always finds enough audio for a
    /// full packet and never falls back to one-frame packets.
    fn feed(&mut self) {
        if !self.feeding() {
            return;
        }
        let Some(codec) = self.source.codec() else {
            return;
        };
        let frame_samples = codec.pcm_samples();
        if frame_samples == 0 || frame_samples > MAX_PCM_SAMPLES {
            return;
        }

        let mut block = [0i16; MAX_PCM_SAMPLES];
        let mut buffered = self.source.buffered_frames();
        while buffered < TARGET_BUFFERED_FRAMES {
            self.tone.fill(&mut block[..frame_samples]);
            match self.source.write_pcm(&block[..frame_samples]) {
                Ok(written) if written == frame_samples => buffered += 1,
                // The ring is full (or the write failed); try again next pass.
                _ => break,
            }
        }
    }
}

impl Default for A2dpTone {
    fn default() -> Self {
        Self::new()
    }
}
