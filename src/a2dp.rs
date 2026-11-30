//! The A2DP source: an SBC-encoded tone streamed to the paired sink.
//!
//! [`A2dpTone`] owns the A2DP source facade, the PCM ring it encodes from, and
//! the [`Tone`] oscillator that fills the ring. The AVDTP PSM is registered once
//! the controller is ready, and every service pass drives the facade's actions,
//! tops up the PCM ring, and sends the RTP packets it produces. A sink that
//! opens the AVDTP signaling channel itself is allowed to drive the setup;
//! otherwise the source initiates after a short grace period.

use core::mem::MaybeUninit;

use bt_classic_a2dp::codec::{
    BitpoolPolicy, Capabilities, MAX_PCM_SAMPLES, Preferences, SamplingFrequency,
};
use bt_classic_a2dp::{A2dpEvent, A2dpSource, SourceConfig, SourceState};
use bt_classic_core::pcm::PcmRing;
use bt_classic_core::{
    BdAddr, ChannelId, ConnHandle, Duration, Error as CoreError, Event, Instant, PendingActions,
    StackOps,
};
use defmt::{debug, info, warn};
use static_cell::StaticCell;

use crate::tone::{FREQUENCY_HZ, Tone};

/// SBC frames the PCM ring holds at the worst-case stereo frame size.
///
/// One SBC frame is at most [`MAX_PCM_SAMPLES`] interleaved samples (128 per
/// channel at two channels), so sizing the ring by frames keeps its capacity and
/// the fill target from drifting apart. 96 frames is about 256 ms at 48 kHz.
const PCM_FRAMES: usize = 96;

/// PCM ring capacity in interleaved samples.
///
/// Deriving this from [`PCM_FRAMES`] and the codec's maximum frame size keeps
/// the ring and [`TARGET_BUFFERED_FRAMES`] in sync. The ESP32 has only 128 KiB of
/// static DRAM shared with the embassy main future and the Bluetooth stack, so
/// the ring is kept at this size to leave stack headroom.
const PCM_SAMPLES: usize = PCM_FRAMES * MAX_PCM_SAMPLES;

/// Encoded PCM. `StaticCell` hands out the `&'static mut` that `PcmRing` needs.
static PCM: StaticCell<[i16; PCM_SAMPLES]> = StaticCell::new();

/// How long to wait before reconnecting the profile after a failure.
const RETRY_DELAY: Duration = Duration::from_secs(2);

/// Preferred SBC sampling rate.
///
/// 44.1 kHz is the A2DP mandatory rate and the safest choice for TWS sinks;
/// 48 kHz remains advertised, but is only used if the sink rejects 44.1 kHz.
const SAMPLE_RATE: SamplingFrequency = SamplingFrequency::Hz44100;

/// Target SBC bitrate in bits per second.
///
/// 229 kbps leaves the controller and the link more headroom than the 328 kbps
/// A2DP high-quality point, which matters when the controller's ACL queue
/// stalls during RF retries. The tone does not need the extra bitrate.
const TARGET_BITRATE: u32 = 229_000;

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
/// Eight frames is about 23 ms at 44.1 kHz. The facade clamps this to the
/// negotiated packet budget, so a higher bitpool simply yields fewer frames.
/// Larger packets mean the controller's fixed ACL queue covers more audio and
/// the packet rate is lower, which gives the link more slack during RF retries.
const FRAMES_PER_PACKET: u8 = 8;

/// How much audio to keep queued in the PCM ring, in SBC frames.
///
/// The ring holds [`PCM_FRAMES`] frames at the stereo maximum, so keeping it
/// near full leaves about 256 ms of pre-buffer. A mono stream fits twice as many
/// frames, so the same target leaves extra headroom there. This covers a burst
/// of baseband retransmissions and keeps `poll_media` from falling into the
/// one-frame fallback or underrunning the sink.
const TARGET_BUFFERED_FRAMES: usize = PCM_FRAMES;

// The ring and the fill target are derived from the same frame count; make that
// invariant explicit so a future capacity change cannot silently overfill it.
const _: () = assert!(PCM_SAMPLES.is_multiple_of(MAX_PCM_SAMPLES));
const _: () = assert!(TARGET_BUFFERED_FRAMES <= PCM_SAMPLES / MAX_PCM_SAMPLES);

/// Log a warning when media production stalls longer than this.
///
/// Normal packet spacing is about 13 ms, so anything this large is a real gap
/// rather than scheduler jitter. The warning is emitted at boundaries only, so
/// it does not spam the log.
const MEDIA_GAP_LOG_MS: u64 = 50;

/// The A2DP source facade and its tone generator.
pub struct A2dpTone {
    source: A2dpSource<'static>,
    tone: Tone,
    /// Set after a profile failure, so a reconnect cannot hammer the peer.
    retry_at: Option<Instant>,
    /// When to open the signaling channel if the peer has not done so first.
    initiate_at: Option<Instant>,
    /// The media channel has no SDU outstanding, so `poll_media` can produce
    /// the next packet without hitting a busy L2CAP channel.
    media_ready: bool,
    /// When the last media packet was queued, for gap diagnostics.
    last_media_at: Option<Instant>,
    /// When the current media SDU became outstanding, for stall diagnostics.
    media_blocked_at: Option<Instant>,
    psms_registered: bool,
}

impl A2dpTone {
    /// Creates the source, encoding from the static PCM ring.
    pub fn new() -> Self {
        let preferences = Preferences {
            frequency: SAMPLE_RATE,
            bitpool: BitpoolPolicy::TargetBitrate(TARGET_BITRATE),
            ..Preferences::default()
        };
        let config = SourceConfig {
            local_capabilities: Capabilities::a2dp_mandatory(),
            preferences,
            frames_per_packet: FRAMES_PER_PACKET,
            ..SourceConfig::default()
        };
        let source = A2dpSource::new(config, PcmRing::new(PCM.init([0; PCM_SAMPLES])))
            .expect("A2DP source configuration");

        Self {
            source,
            tone: Tone::new(),
            retry_at: None,
            initiate_at: None,
            media_ready: false,
            last_media_at: None,
            media_blocked_at: None,
            psms_registered: false,
        }
    }

    /// Applies a core event.
    pub fn on_event(&mut self, now: Instant, event: &Event<'_>) {
        let media_cid = self.source.media_cid();
        if let Event::L2capTxReady { cid } = event
            && Some(*cid) == media_cid
        {
            if let Some(at) = self.media_blocked_at.take() {
                let stalled = now.elapsed_since(at).as_millis();
                if stalled >= MEDIA_GAP_LOG_MS {
                    warn!("a2dp: media channel stalled {} ms", stalled);
                }
            }
            self.media_ready = true;
        }
        if let Event::L2capChannelClosed { cid, .. } = event
            && Some(*cid) == media_cid
        {
            self.media_ready = false;
            self.media_blocked_at = None;
        }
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
    ///
    /// `pending` is shared with the other profiles: the application services
    /// them sequentially over one stack, so they also share one deferred-action
    /// queue.
    pub fn service<S: StackOps>(
        &mut self,
        now: Instant,
        stack: &mut S,
        pending: &mut PendingActions,
    ) {
        if let Err(error) = bt_classic_core::drive(&mut self.source, stack, now, pending) {
            warn!("a2dp: action failed: {}", error);
        }

        while let Some(event) = self.source.poll_event() {
            self.on_profile_event(now, event);
        }

        self.feed();

        // `poll_media` only produces when the pacing deadline is due. Produce
        // at most one packet per pass and only when the previous SDU has left
        // the L2CAP channel; the runner re-enters `service` while the deadline
        // is still due, so a backlog drains without dropping encoded packets.
        if self.media_ready
            && let Some(media) = self.source.poll_media()
        {
            match media.apply(stack) {
                Ok(()) => {
                    if let Some(last) = self.last_media_at {
                        let gap = now.elapsed_since(last).as_millis();
                        if gap >= MEDIA_GAP_LOG_MS {
                            warn!("a2dp: media gap {} ms", gap);
                        }
                    }
                    self.last_media_at = Some(now);
                    self.media_blocked_at = Some(now);
                    self.media_ready = false;
                }
                Err(CoreError::WouldBlock) => {
                    // The previous SDU is still queued; its `L2capTxReady` will
                    // make the channel available again.
                    debug!("a2dp: media channel busy");
                    self.media_ready = false;
                    self.media_blocked_at = Some(now);
                }
                Err(error) => {
                    debug!("a2dp: media send failed: {}", error);
                    self.media_ready = false;
                    self.media_blocked_at = None;
                }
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

    /// Returns the local media channel, once it is open.
    pub fn media_cid(&self) -> Option<ChannelId> {
        self.source.media_cid()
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
                self.media_ready = false;
                self.last_media_at = None;
                self.media_blocked_at = None;
                info!("a2dp: connected to {} on {}", addr, handle)
            }
            A2dpEvent::Configured { codec, .. } => {
                let sample_rate = codec.sample_rate();
                let channels = codec.channels();
                self.tone.set_format(sample_rate, channels);
                info!(
                    "a2dp: {} Hz, {} channel(s), bitpool {}, streaming a {} Hz tone",
                    sample_rate, channels, codec.sbc.bitpool, FREQUENCY_HZ
                );
            }
            A2dpEvent::Streaming { handle } => {
                self.media_ready = true;
                self.last_media_at = Some(now);
                self.media_blocked_at = None;
                info!("a2dp: streaming on {}", handle)
            }
            A2dpEvent::Suspended { .. } => {
                self.media_ready = false;
                self.media_blocked_at = None;
                info!("a2dp: stream suspended")
            }
            A2dpEvent::Disconnected { reason, .. } => {
                info!("a2dp: disconnected: {}", reason);
                self.retry_at = None;
                self.initiate_at = None;
                self.media_ready = false;
                self.last_media_at = None;
                self.media_blocked_at = None;
            }
            A2dpEvent::SecurityRequired { .. } => debug!("a2dp: link security required"),
            A2dpEvent::DelayReported { delay, .. } => {
                debug!("a2dp: sink reports {} tenth(s) of a ms of delay", delay)
            }
            A2dpEvent::PcmUnderrun { frames, .. } => {
                warn!("a2dp: {} frame(s) of PCM underrun", frames)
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
                self.media_ready = false;
                self.last_media_at = None;
                self.media_blocked_at = None;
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

        // `fill` writes every sample it is given, so the scratch does not need
        // to be zeroed first. This avoids a memset on every service pass.
        let mut block = [MaybeUninit::<i16>::uninit(); MAX_PCM_SAMPLES];
        let mut buffered = self.source.buffered_frames();
        while buffered < TARGET_BUFFERED_FRAMES {
            let samples = self.tone.fill(&mut block[..frame_samples]);
            match self.source.write_pcm(samples) {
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
