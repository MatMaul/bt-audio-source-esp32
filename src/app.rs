//! Bluetooth Classic Audio Source: pairing, bond persistence, and an A2DP
//! tone.
//!
//! The board behaves like the source side of an A2DP link (a phone, in
//! Bluetooth terms):
//!
//! - it is discoverable and connectable (`ScanEnable::Both`), advertises the
//!   Audio Source service in its Extended Inquiry Response, and serves the A2DP
//!   Audio Source SDP record, so peers can find the service;
//! - it actively looks for an Audio/Video peer (the earbuds in pairing mode),
//!   pages it, and authenticates the link. Just Works Secure Simple Pairing and
//!   legacy PIN pairing are both answered automatically;
//! - it accepts an inbound link from a peer that pages us instead;
//! - once the link is secure it opens an AVDTP stream and plays a fixed sine
//!   tone, which makes the audio path testable with nothing but the board;
//! - it serves an AVRCP target record and accepts the sink's AVCTP channel, so
//!   earbuds that probe the remote-control service find it instead of hanging
//!   up after the A2DP stream starts;
//! - it persists the most recent link key in a dedicated flash partition, so
//!   the next boot pages the same peer and reconnects without pairing again.

use bt_classic_a2dp::AUDIO_SOURCE_RECORD;
use bt_classic_avrcp::{
    AvrcpConfig, AvrcpEvent, ControlOnlyAvrcpTarget, NotificationEvent, NotificationValue,
    PlayStatus,
};
use bt_classic_core::sdp::{BROWSE_GROUP_LIST, SERVICE_CLASS_ID_LIST, SERVICE_RECORD_HANDLE};
use bt_classic_core::{
    AUTH_REQUIREMENT_BONDING, Attribute, BdAddr, ClassOfDevice, ConnHandle, DeviceInfo, Duration,
    EirAdvertisement, Event, InquiryMode, InquiryParams, Instant, IoCapabilities, LinkKey,
    PairingAuthorization, PendingActions, PinCode, Role, ScanEnable, SdpConfig, SecurityConfig,
    SecurityManager, ServiceRecord, Stack, StackConfig, Status, Value, sdp_records, well_known,
};
use bt_classic_embassy::Application;
use defmt::{debug, info, warn};

use crate::a2dp::A2dpTone;
use crate::bond::BondStore;

/// The name the source advertises and serves over SDP.
const DEVICE_NAME: &str = "ESP32 A2DP Source";

/// Audio/Video major device class, Portable Audio minor class, Audio and
/// Rendering major service classes.
const LOCAL_CLASS_OF_DEVICE: ClassOfDevice = ClassOfDevice::new(0x24_04_1C);

/// The local SDP database.
///
/// The Device ID (PnP Information) record comes first because common sinks,
/// including the Bose QC35, query it before anything else and stop service
/// discovery when no record matches.
/// The AVRCP target record. Sinks such as TWS earbuds query it after A2DP and
/// some do not play audio until they find it.
static AVRCP_TARGET_RECORD: ServiceRecord = bt_classic_avrcp::avrcp_target_record!(
    bt_classic_avrcp::sdp::target_features::DEFAULT,
    bt_classic_avrcp::sdp::AVRCP_PROFILE_VERSION
);

static SDP_RECORDS: &[ServiceRecord] = sdp_records![
    PNP_INFORMATION_RECORD,
    AUDIO_SOURCE_RECORD,
    AVRCP_TARGET_RECORD
];

/// Device ID (PnP Information) record handle, in the application range.
const PNP_RECORD_HANDLE: u32 = 0x0009_0001;

/// Device ID attribute IDs, from the Bluetooth Device ID specification.
const SPECIFICATION_ID: u16 = 0x0200;
const VENDOR_ID: u16 = 0x0201;
const PRODUCT_ID: u16 = 0x0202;
const VERSION: u16 = 0x0203;
const PRIMARY_RECORD: u16 = 0x0204;
const VENDOR_ID_SOURCE: u16 = 0x0205;

/// Bluetooth specification version advertised by the Device ID record (1.3).
const PNP_SPECIFICATION_ID: u16 = 0x0103;
/// Bluetooth SIG company identifier of the radio vendor (Espressif).
const PNP_VENDOR_ID: u16 = 0x02e5;
/// Product identifier for this firmware.
const PNP_PRODUCT_ID: u16 = 0x0001;
/// Product version for this firmware.
const PNP_VERSION: u16 = 0x0001;
/// The vendor identifier is assigned by the Bluetooth SIG.
const PNP_VENDOR_ID_SOURCE_BLUETOOTH_SIG: u16 = 1;

static PNP_CLASSES: [Value<'static>; 1] = [Value::Uuid(well_known::PNP_INFORMATION)];
static PNP_BROWSE_GROUP: [Value<'static>; 1] = [Value::Uuid(well_known::PUBLIC_BROWSE_GROUP)];

static PNP_ATTRIBUTES: [Attribute; 9] = [
    Attribute {
        id: SERVICE_RECORD_HANDLE,
        value: Value::Uint(PNP_RECORD_HANDLE as u64),
    },
    Attribute {
        id: SERVICE_CLASS_ID_LIST,
        value: Value::Sequence(&PNP_CLASSES),
    },
    Attribute {
        id: BROWSE_GROUP_LIST,
        value: Value::Sequence(&PNP_BROWSE_GROUP),
    },
    Attribute {
        id: SPECIFICATION_ID,
        value: Value::Uint16(PNP_SPECIFICATION_ID),
    },
    Attribute {
        id: VENDOR_ID,
        value: Value::Uint16(PNP_VENDOR_ID),
    },
    Attribute {
        id: PRODUCT_ID,
        value: Value::Uint16(PNP_PRODUCT_ID),
    },
    Attribute {
        id: VERSION,
        value: Value::Uint16(PNP_VERSION),
    },
    Attribute {
        id: PRIMARY_RECORD,
        value: Value::Bool(true),
    },
    Attribute {
        id: VENDOR_ID_SOURCE,
        value: Value::Uint16(PNP_VENDOR_ID_SOURCE_BLUETOOTH_SIG),
    },
];

static PNP_INFORMATION_RECORD: ServiceRecord =
    ServiceRecord::new(PNP_RECORD_HANDLE, &PNP_ATTRIBUTES);

/// Page timeout in baseband slots (0.625 ms): 10.24 s.
///
/// A peer that is paged without a prior inquiry has no clock offset, so the
/// page has to cover its whole page-scan window. The HCI default of 5.12 s can
/// be too short for a slow-speaking earbud.
const PAGE_TIMEOUT: u16 = 0x4000;

/// How long the stack waits for an outbound connection before cancelling it.
/// Must exceed [`PAGE_TIMEOUT`].
const CONNECT_TIMEOUT: Duration = Duration::from_secs(15);

/// Link supervision timeout in 0.625 ms units (5.12 s), so a peer that vanished
/// does not leave a phantom link that refuses every reconnect.
const SUPERVISION_TIMEOUT: u16 = 0x2000;

/// How long to wait before paging a peer again after a link drop or a failed
/// connection. A paired earbud often reconnects on its own.
const RECONNECT_DELAY: Duration = Duration::from_secs(10);

/// How long to wait before starting another inquiry when nothing was found.
const INQUIRY_RETRY_DELAY: Duration = Duration::from_secs(5);

/// How many failed pages a target gets before the source searches again.
///
/// The bond is kept, so the peer stays preferred if it turns up, but a stale
/// bond cannot pin the board to a speaker that is powered off or was re-paired
/// elsewhere.
const MAX_PAGE_ATTEMPTS: u8 = 3;

/// A single-connection stack: one earbud, the AVDTP signaling and media
/// channels, the AVCTP channel AVRCP uses, and the inbound SDP server channel.
/// That is exactly four L2CAP channels, with no spare. The source skips its own
/// SDP search (`connect_direct`), so it never needs a fifth channel. Each L2CAP
/// channel carries `L2CAP_MTU`-sized RX and TX buffers, so the capacity is kept
/// tight.
///
/// `ACL_MTU` is 704: an L2CAP PDU on the A2DP media channel is a four-octet
/// header plus the 672-octet SBC packet, so 704 is the smallest fragment that
/// never splits a PDU across two ACL packets. A smaller MTU would save another
/// kilobyte but would fragment every media packet.
pub type BtStack = Stack<1, 4, 704, 672, 8, 64>;

/// Ignores the bond stored in flash at boot.
///
/// The board then behaves as it does on a first run: it restores neither the
/// stored peer nor its link key, so the next connection pairs again, and the
/// fresh link key is written over the stored record. Set this to `true` while
/// developing the pairing flow so a stale test bond cannot short-circuit it.
const IGNORE_STORED_BOND: bool = false;

/// Optional fixed peer to page when no bond is stored, in HCI wire order
/// (least-significant octet first, i.e. the reverse of the printed
/// `AA:BB:CC:DD:EE:FF`).
///
/// When `None`, the first Audio/Video device found by the inquiry is used. A
/// restored bond always takes precedence over this address.
const TARGET_ADDR: Option<BdAddr> = None;

/// Advertises the Audio Source in the Extended Inquiry Response.
///
/// SDP remains the authoritative discovery path, but the service UUID, name,
/// and class of device make the board recognizable in an inquiry list.
fn eir() -> EirAdvertisement {
    let mut eir = EirAdvertisement::new();
    // Audio Source (0x110A) and A/V Remote Control Target (0x110C).
    let _ = eir.add_service_uuids16(true, &[0x110a, 0x110c]);
    let _ = eir.add_local_name(DEVICE_NAME);
    let _ = eir.add_class_of_device(LOCAL_CLASS_OF_DEVICE);
    eir
}

/// The stack configuration for a discoverable A2DP source.
pub fn stack_config() -> StackConfig {
    StackConfig {
        local_name: DEVICE_NAME.try_into().unwrap_or_default(),
        class_of_device: LOCAL_CLASS_OF_DEVICE,
        eir: Some(eir()),
        inquiry_mode: Some(InquiryMode::RssiAndExtended),
        // Discoverable and connectable: a phone can find the source, and an
        // earbud that pages its bonded source is answered.
        scan_enable: ScanEnable::Both,
        page_timeout: PAGE_TIMEOUT,
        connect_timeout: CONNECT_TIMEOUT,
        link_supervision_timeout: Some(SUPERVISION_TIMEOUT),
        // Just Works pairing with bonding: no display and no keypad, so the
        // local IO capability is NoInputNoOutput and the controller pairs with
        // a numeric-confirmation (or legacy PIN) exchange. Answering the
        // prompts is the [`SecurityManager`]'s job.
        security: SecurityConfig {
            io_capability: IoCapabilities::NoInputNoOutput,
            auto_reply_io_capability: true,
            pairing_authorization: PairingAuthorization::Always,
            authentication_requirements: AUTH_REQUIREMENT_BONDING,
            ..SecurityConfig::default()
        },
        auto_accept_connections: false,
        // A source owns the piconet, like the phone it emulates.
        accept_role: Role::Central,
        accept_incoming_sco: false,
        // Enable HCI flow control in both directions: outbound ACL is gated on
        // the controller's buffer count, and the stack returns inbound host
        // buffers with `Host Number Of Completed Packets`.
        controller_to_host_flow_control: true,
        host_acl_mtu: 704,
        host_acl_packets: 8,
        sdp: SdpConfig {
            server: Some(SDP_RECORDS),
            ..SdpConfig::default()
        },
        ..StackConfig::default()
    }
}

/// Returns `true` when `cod` describes an Audio/Video device (major device
/// class 0x04), the class an earbud or speaker reports.
fn is_audio_device(cod: ClassOfDevice) -> bool {
    ((cod.raw() >> 8) & 0x1f) == 0x04
}

/// The pairing, discovery, and audio application.
pub struct App {
    security: SecurityManager,
    /// Persisted bond, if the `bond` flash partition was usable.
    bonds: Option<BondStore>,
    /// The A2DP tone stream.
    stream: A2dpTone,
    /// The AVRCP target, so a sink finds the remote-control service it probes
    /// for and can send its media keys and absolute-volume updates.
    avrcp: ControlOnlyAvrcpTarget,
    /// Deferred actions for both profiles. A2DP and AVRCP are serviced
    /// sequentially over the same stack, so they share one queue instead of
    /// paying for a second `PendingActions`.
    pending: PendingActions,
    avrcp_registered: bool,
    avrcp_listening: bool,
    /// The AVRCP target currently reports this play status.
    avrcp_playing: bool,
    /// Inquiry/page scanning is disabled while the A2DP stream is running.
    scan_quiet: bool,
    /// The negotiated media L2CAP mode has been logged for this stream.
    media_mode_logged: bool,
    ready: bool,
    /// The address to page now.
    target: Option<BdAddr>,
    /// The address from the persisted bond, preferred when it is in range.
    bonded: Option<BdAddr>,
    /// How many pages to `target` failed in a row.
    failed_pages: u8,
    connected: Option<(ConnHandle, BdAddr)>,
    /// A pending inbound link request: the address and whether to accept it.
    incoming: Option<(BdAddr, bool)>,
    connecting: bool,
    inquiry_active: bool,
    /// Earliest time the next inquiry or page may start.
    next_attempt: Option<Instant>,
    /// A link key waiting to be persisted once the link is quiet.
    pending_bond: Option<(BdAddr, LinkKey)>,
    /// Whether the stored bond was rejected by the peer and has to be erased.
    forget_bond: bool,
}

impl App {
    /// Creates the application and restores the stored bond.
    pub fn new(mut bonds: Option<BondStore>) -> Self {
        let stored = bonds.as_mut().and_then(BondStore::load);
        // Loading still advances the store's sequence number and active sector,
        // so a bond saved after this fresh pairing supersedes the ignored
        // record on the next boot instead of losing to its higher sequence.
        let saved = if IGNORE_STORED_BOND {
            if stored.is_some() {
                info!("bond: ignoring the stored bond; pairing afresh");
            }
            None
        } else {
            stored
        };
        let mut security = SecurityManager::new(PinCode::DEFAULT);
        if let Some(bond) = saved {
            // The core logs addresses in HCI order; print the conventional
            // form too, so the stored peer can be compared with a scan result.
            info!(
                "bond: restored for {} ({})",
                bond.addr,
                defmt::Display2Format(&bond.addr)
            );
            security.set_link_key(bond.addr, bond.key);
        } else if bonds.is_some() && !IGNORE_STORED_BOND {
            info!("bond: none stored; the first pairing will be saved");
        }

        let bonded = saved.map(|bond| bond.addr);
        Self {
            security,
            bonds,
            stream: A2dpTone::new(),
            avrcp: ControlOnlyAvrcpTarget::new(AvrcpConfig {
                browsing: false,
                ..AvrcpConfig::default()
            })
            .expect("AVRCP target configuration"),
            pending: PendingActions::new(),
            avrcp_registered: false,
            avrcp_listening: false,
            avrcp_playing: false,
            scan_quiet: false,
            media_mode_logged: false,
            ready: false,
            target: bonded.or(TARGET_ADDR),
            bonded,
            failed_pages: 0,
            connected: None,
            incoming: None,
            connecting: false,
            inquiry_active: false,
            next_attempt: None,
            pending_bond: None,
            forget_bond: false,
        }
    }

    /// Returns whether the last link-security procedure failed, which stops the
    /// application.
    pub fn security_failed(&self) -> bool {
        self.security.failed()
    }

    fn schedule_retry(&mut self, now: Instant) {
        self.next_attempt = Some(now.wrapping_add(RECONNECT_DELAY));
    }

    /// Returns the linked peer, once the link is secure enough for A2DP.
    fn link_for_profile(&self) -> Option<(ConnHandle, BdAddr)> {
        let (handle, addr) = self.connected?;
        (self.security.is_ready() && self.is_our_peer(addr)).then_some((handle, addr))
    }

    /// Returns whether `addr` is the peer this link chose or bonded with.
    ///
    /// A stray inbound device is not our peer even while its link is up, so it
    /// can neither receive the tone nor replace the stored bond.
    fn is_our_peer(&self, addr: BdAddr) -> bool {
        self.target == Some(addr) || self.bonded == Some(addr)
    }

    /// Records a freshly generated link key for the quiet path to persist.
    fn remember_bond(&mut self, addr: BdAddr, key: LinkKey) {
        if !self.is_our_peer(addr) {
            info!("bond: ignoring the link key for unknown {}", addr);
            return;
        }
        self.pending_bond = Some((addr, key));
    }

    /// Forgets the session key and asks for the stored record to be erased.
    fn reject_bond(&mut self) {
        self.security.clear_link_key();
        self.pending_bond = None;
        self.forget_bond = true;
    }

    /// Persists a fresh link key once the link is quiet.
    ///
    /// Writing flash stalls the core for tens of milliseconds with interrupts
    /// off, so it is deferred out of the event path and only done while no
    /// stream is playing. The same pass erases a stored key the peer rejected,
    /// so a stale bond does not survive a reboot.
    fn flush_bond(&mut self, streaming: bool) {
        if streaming {
            return;
        }
        if core::mem::take(&mut self.forget_bond) {
            match self.bonds.as_mut() {
                Some(bonds) => match bonds.clear() {
                    Ok(()) => {
                        info!("bond: erased; the next connection pairs afresh");
                        self.bonded = None;
                    }
                    Err(error) => {
                        warn!("bond: erasing the stored link key failed: {}", error);
                        self.forget_bond = true;
                    }
                },
                None => self.bonded = None,
            }
        }

        let Some((addr, key)) = self.pending_bond else {
            return;
        };
        let Some(bonds) = self.bonds.as_mut() else {
            // No usable flash partition: nothing to persist.
            self.pending_bond = None;
            return;
        };
        match bonds.save(addr, key) {
            Ok(()) => {
                info!("bond: link key stored for {}", addr);
                self.bonded = Some(addr);
                self.pending_bond = None;
            }
            Err(error) => warn!("bond: storing the link key failed: {}", error),
        }
    }

    /// Records an inbound link request for [`App::service`] to answer.
    ///
    /// The stack reports the request instead of accepting it, so the source
    /// only lets in the peer it chose or bonded with. With no target yet, an
    /// audio device that pages us is adopted, which makes a first pairing
    /// possible from either side.
    fn on_incoming(&mut self, addr: BdAddr, cod: ClassOfDevice) {
        let accept = self.is_our_peer(addr) || (self.target.is_none() && is_audio_device(cod));
        if accept {
            if self.target.is_none() {
                info!(
                    "inbound link from {} ({}); adopting it as the target",
                    defmt::Display2Format(&addr),
                    cod
                );
                self.target = Some(addr);
            } else {
                info!(
                    "inbound link from {} ({}); accepting the known peer",
                    defmt::Display2Format(&addr),
                    cod
                );
            }
        } else {
            info!(
                "inbound link from {} ({}); refusing: not our peer",
                defmt::Display2Format(&addr),
                cod
            );
        }
        self.incoming = Some((addr, accept));
    }

    /// Accepts or refuses a pending inbound connection request.
    fn answer_incoming(&mut self, stack: &mut BtStack) {
        let Some((addr, accept)) = self.incoming.take() else {
            return;
        };
        let result = if accept {
            stack.accept_connection(addr, Role::Central)
        } else {
            stack.reject_connection(addr, Status::CONNECTION_REJECTED_SECURITY_REASONS)
        };
        match result {
            Ok(()) => {
                if accept {
                    // Keep `drive_link` quiet until the accepted link comes up.
                    self.connecting = true;
                    self.inquiry_active = false;
                    self.next_attempt = None;
                }
            }
            // The request expired before it could be answered.
            Err(bt_classic_core::Error::NotFound) => {}
            Err(error) => warn!(
                "answering the link request from {} failed: {}",
                defmt::Display2Format(&addr),
                error
            ),
        }
    }

    /// Pages the target or runs an inquiry, when no connection is in flight.
    fn drive_link(&mut self, now: Instant, stack: &mut BtStack) {
        if !self.ready || self.connected.is_some() || self.connecting || self.inquiry_active {
            return;
        }

        if let Some(deadline) = self.next_attempt {
            if !Instant::reached(now, deadline) {
                return;
            }
            self.next_attempt = None;
        }

        match self.target {
            Some(target) => match stack.connect(now, target) {
                Ok(()) => {
                    info!("paging {} to pair", defmt::Display2Format(&target));
                    self.connecting = true;
                }
                Err(bt_classic_core::Error::WouldBlock) => {
                    // A connection attempt is already tracked by the stack.
                    self.connecting = true;
                }
                Err(error) => {
                    warn!(
                        "paging {} failed: {}",
                        defmt::Display2Format(&target),
                        error
                    );
                    self.schedule_retry(now);
                }
            },
            None => match stack.start_inquiry(now, InquiryParams::default()) {
                Ok(()) => {
                    info!("inquiry started: looking for an Audio/Video peer to pair with");
                    self.inquiry_active = true;
                }
                Err(bt_classic_core::Error::WouldBlock) => {
                    self.inquiry_active = true;
                }
                Err(error) => {
                    warn!("inquiry failed: {}", error);
                    self.next_attempt = Some(now.wrapping_add(INQUIRY_RETRY_DELAY));
                }
            },
        }
    }

    /// Chooses the next target after a page failed.
    ///
    /// The bond stays in `bonded`, so the peer is preferred if a later inquiry
    /// finds it; `target` is only the address this attempt is working on.
    fn on_page_failed(&mut self) {
        self.failed_pages = self.failed_pages.saturating_add(1);
        if self.failed_pages < MAX_PAGE_ATTEMPTS {
            return;
        }
        self.failed_pages = 0;

        if self.bonded.is_some() && self.target == self.bonded {
            info!("the bonded peer is not answering; searching for a peer again");
            self.target = None;
        } else if let Some(bonded) = self.bonded {
            info!("the current peer is not answering; returning to the bonded peer");
            self.target = Some(bonded);
        } else {
            info!("the current peer is not answering; searching for a peer again");
            self.target = None;
        }
    }

    fn on_discovered(&mut self, device: DeviceInfo<'_>) {
        info!(
            "discovered {} name \"{}\" CoD {=u32} RSSI {}",
            defmt::Display2Format(&device.addr),
            device.name.unwrap_or(""),
            device.class_of_device.raw(),
            device.rssi.unwrap_or(0),
        );

        // The bonded peer wins over a candidate that answered first, so a room
        // with several speakers does not silently switch devices.
        if self.bonded == Some(device.addr) {
            if self.target != Some(device.addr) {
                info!(
                    "found the bonded peer {}",
                    defmt::Display2Format(&device.addr)
                );
            }
            self.target = Some(device.addr);
            return;
        }

        if self.target.is_none() && is_audio_device(device.class_of_device) {
            self.target = Some(device.addr);
            info!(
                "selected {} as the pairing target (put the earbuds in pairing mode)",
                defmt::Display2Format(&device.addr)
            );
        }
    }

    /// Logs the media channel's negotiated L2CAP mode once per stream.
    fn log_media_mode(&mut self, stack: &BtStack) {
        let Some(cid) = self.stream.media_cid() else {
            self.media_mode_logged = false;
            return;
        };
        if self.media_mode_logged {
            return;
        }
        if let Some(info) = stack.l2cap_channel(cid) {
            self.media_mode_logged = true;
            info!("a2dp: media channel mode {}", info.mode);
        }
    }

    /// Stops inquiry/page scanning while audio is streaming.
    ///
    /// The source is the central and already connected, so scan windows only
    /// steal radio time from the ACL link. They are restored as soon as the
    /// stream stops, so a dropped link can still page us.
    fn update_scan_mode(&mut self, stack: &mut BtStack) {
        let streaming = self.stream.streaming();
        if streaming && !self.scan_quiet {
            match stack.set_scan_enable(ScanEnable::None) {
                Ok(()) => {
                    self.scan_quiet = true;
                    info!("radio: scans disabled while streaming");
                }
                Err(error) => debug!("radio: disabling scans failed: {}", error),
            }
        } else if !streaming && self.scan_quiet {
            match stack.set_scan_enable(ScanEnable::Both) {
                Ok(()) => {
                    self.scan_quiet = false;
                    info!("radio: scans re-enabled");
                }
                Err(error) => debug!("radio: enabling scans failed: {}", error),
            }
        }
    }

    /// Reports the A2DP stream state through AVRCP.
    ///
    /// The default target state is `Stopped`; some sinks mute themselves until
    /// the remote-control state says `Playing`.
    fn update_avrcp_play_status(&mut self, now: Instant) {
        let playing = self.stream.streaming();
        if playing == self.avrcp_playing {
            return;
        }
        self.avrcp_playing = playing;

        let status = if playing {
            PlayStatus::Playing
        } else {
            PlayStatus::Stopped
        };
        let mut target = self.avrcp.target();
        target.play_status = status;
        if let Err(error) = self.avrcp.set_target(target) {
            debug!("avrcp: setting play status failed: {}", error);
        }
        if let Err(error) = self.avrcp.notify(
            now,
            NotificationEvent::PlaybackStatusChanged,
            NotificationValue::PlaybackStatus(status),
        ) {
            debug!("avrcp: play-status notification failed: {}", error);
        }
    }

    /// Drains the AVRCP target: the sink is the controller and sends its media
    /// keys, notifications, and absolute-volume updates to us.
    fn service_avrcp(&mut self, now: Instant, stack: &mut BtStack) {
        while let Some(event) = self.avrcp.poll_event() {
            match event {
                AvrcpEvent::Connected { handle, role } => {
                    info!(
                        "avrcp: connected on {} ({})",
                        handle,
                        defmt::Debug2Format(&role)
                    );
                }
                AvrcpEvent::Disconnected { handle, reason } => {
                    info!("avrcp: disconnected on {}: {}", handle, reason);
                }
                AvrcpEvent::Passthrough {
                    operation, pressed, ..
                } => {
                    debug!(
                        "avrcp: passthrough {:?} (pressed={})",
                        defmt::Debug2Format(&operation),
                        pressed
                    );
                }
                AvrcpEvent::Volume { absolute, .. } => {
                    info!("avrcp: absolute volume {}", absolute);
                }
                AvrcpEvent::Notification { event, .. } => {
                    debug!("avrcp: notification {:?}", defmt::Debug2Format(&event));
                }
                AvrcpEvent::SecurityRequired { requirements, .. } => {
                    debug!(
                        "avrcp: link security required: {:?}",
                        defmt::Debug2Format(&requirements)
                    );
                }
                AvrcpEvent::Error(error) => {
                    warn!("avrcp: {}", defmt::Debug2Format(&error));
                }
                _ => {}
            }
        }

        while let Some(action) = self.avrcp.poll_action() {
            if let Err(error) = action.apply(stack, now, &mut self.pending) {
                warn!("avrcp: action failed: {}", error);
            }
        }
        if let Err(error) = self.pending.retry(stack, now) {
            warn!("avrcp: deferred action retry failed: {}", error);
        }
    }
}

impl Default for App {
    fn default() -> Self {
        Self::new(None)
    }
}

impl Application for App {
    type Stack = BtStack;

    fn handle_event(&mut self, now: Instant, event: Event<'_>) {
        // The profile needs every link, security, and L2CAP event to follow the
        // AVDTP setup. It never calls the stack from here; its actions are
        // applied from `service`.
        self.stream.on_event(now, &event);
        if let Err(error) = self.avrcp.handle_core_event(now, &event) {
            warn!("avrcp: input rejected: {}", error);
        }

        match &event {
            Event::Ready { bd_addr, acl_mtu } => {
                self.ready = true;
                info!(
                    "ready: local address {}, controller ACL MTU {}, advertising as \"{}\"",
                    defmt::Display2Format(bd_addr),
                    *acl_mtu,
                    DEVICE_NAME
                );
            }
            Event::InitFailed { stage, status } => {
                warn!("controller initialization failed at {}: {}", stage, status);
            }
            Event::DeviceDiscovered(device) => {
                self.on_discovered(*device);
            }
            Event::ConnectionRequest { addr, cod } => {
                self.on_incoming(*addr, *cod);
            }
            Event::InquiryComplete { status } => {
                info!("inquiry complete: {}", status);
                self.inquiry_active = false;
                if self.target.is_none() {
                    // A headset only answers inquiries in pairing mode, so a
                    // bonded peer the inquiry does not report is still
                    // reachable by paging. Go back to it rather than inquiring
                    // for the rest of the boot.
                    if let Some(bonded) = self.bonded {
                        info!("inquiry: no peer found; paging the bonded peer again");
                        self.target = Some(bonded);
                    }
                    self.next_attempt = Some(now.wrapping_add(INQUIRY_RETRY_DELAY));
                } else {
                    // Connect as soon as the inquiry has released the radio.
                    self.next_attempt = None;
                }
            }
            Event::Connected { handle, addr, role } => {
                info!("connected to {} as {}", defmt::Display2Format(addr), role);
                // Normally the target is already set (outbound page, accepted
                // inbound request, or a restored bond). Adopt the peer if the
                // stack somehow accepted a link on its own.
                if self.target.is_none() {
                    self.target = Some(*addr);
                }
                self.connected = Some((*handle, *addr));
                self.connecting = false;
                self.inquiry_active = false;
                self.failed_pages = 0;
                self.next_attempt = None;
                self.security.on_connected(*handle);
            }
            Event::Disconnected { addr, reason, .. } => {
                info!(
                    "disconnected from {}: {}",
                    defmt::Display2Format(addr),
                    reason
                );
                // A peer that refused the stored key disconnects with one of
                // these reasons, often without a failed `Authentication
                // Complete`: the flash record would fail the same way next
                // boot, so forget it here too.
                if *reason == Status::AUTHENTICATION_FAILURE
                    || *reason == Status::PIN_OR_KEY_MISSING
                {
                    self.reject_bond();
                }
                self.connected = None;
                self.connecting = false;
                self.inquiry_active = false;
                self.security.reset();
                self.schedule_retry(now);
            }
            Event::ConnectionFailed { addr, status } => {
                warn!(
                    "connection to {} failed: {}",
                    defmt::Display2Format(addr),
                    status
                );
                self.connected = None;
                self.connecting = false;
                if *status == Status::CONNECTION_ALREADY_EXISTS {
                    // The peer opened the link inbound while our page was in
                    // flight. This is common when a headset that already
                    // remembers us reconnects on its own: the page loses the
                    // race, but the inbound request is the connection we
                    // wanted. Keep the address as the target so that request
                    // is accepted.
                    self.schedule_retry(now);
                    return;
                }
                self.security.reset();
                self.on_page_failed();
                self.schedule_retry(now);
            }
            Event::PairingRequest { addr, .. } => {
                // `PairingAuthorization::Always` normally answers this in the
                // stack; accepting here keeps the application deterministic if
                // the configuration ever changes.
                info!("pairing requested by {}", defmt::Display2Format(addr));
                self.security.accept_pairing(*addr);
            }
            Event::LinkKeyNotification {
                addr,
                key,
                key_type,
            } => {
                // The key is secret material, so it is not printed; it is
                // persisted once the link is quiet.
                info!(
                    "paired with {} ({}), link key received",
                    defmt::Display2Format(addr),
                    key_type
                );
                self.remember_bond(*addr, *key);
            }
            Event::AuthenticationComplete {
                addr,
                status: result,
                ..
            } if !result.is_success() => {
                warn!(
                    "authentication with {} failed: {}",
                    defmt::Display2Format(addr),
                    result
                );
                // A stored key the peer no longer accepts would otherwise fail
                // authentication on every attempt: drop it so the next try
                // pairs afresh. A timeout is not proof the key is bad (the peer
                // may simply have been busy reconnecting), so keep it and let
                // the next connection retry.
                if *result == Status::AUTHENTICATION_FAILURE
                    || *result == Status::PIN_OR_KEY_MISSING
                {
                    self.reject_bond();
                }
            }
            _ => {}
        }

        if let Some(notice) = self.security.handle_event(&event) {
            info!("security: {}", defmt::Debug2Format(&notice));
        }
    }

    fn next_deadline(&self) -> Option<Instant> {
        let link =
            if !self.ready || self.connected.is_some() || self.connecting || self.inquiry_active {
                None
            } else {
                self.next_attempt
            };
        bt_classic_core::earliest([
            link,
            self.stream.next_deadline(),
            self.avrcp.next_deadline(),
        ])
    }

    fn handle_timeout(&mut self, now: Instant) {
        self.stream.handle_timeout(now);
        self.avrcp.handle_timeout(now);
    }

    fn handle_core_error(&mut self, error: bt_classic_core::Error) {
        warn!("controller packet rejected: {}", error);
    }

    fn service(
        &mut self,
        now: Instant,
        stack: &mut Self::Stack,
    ) -> Result<(), bt_classic_core::Error> {
        // Answer controller security prompts (IO capability, confirmation,
        // link key, PIN) and drive authentication/encryption. This must run on
        // every pass, including while connecting.
        self.security.service(now, stack);

        if self.ready {
            self.stream.register(stack);
            if !self.avrcp_registered {
                match self.avrcp.register_psms(stack) {
                    Ok(()) => self.avrcp_registered = true,
                    Err(error) => debug!("avrcp: registering PSMs failed: {}", error),
                }
            }
            if !self.avrcp_listening {
                match self.avrcp.listen(now) {
                    Ok(()) => self.avrcp_listening = true,
                    Err(error) => debug!("avrcp: listen failed: {}", error),
                }
            }
        }

        // Answer any inbound page before starting our own connection logic.
        self.answer_incoming(stack);

        self.drive_link(now, stack);

        // The flash write stalls the core, so only do it while no stream is
        // playing. Running it before `attach` also keeps it out of the AVDTP
        // setup handshake.
        let streaming = self.stream.streaming();
        self.flush_bond(streaming);

        // The profile only attaches once the link is authenticated; the AVDTP
        // channels then open over a link that already satisfies their policy.
        if let Some((handle, addr)) = self.link_for_profile() {
            self.stream.attach(now, handle, addr);
        }

        self.stream.service(now, stack, &mut self.pending);
        self.log_media_mode(stack);
        self.update_scan_mode(stack);
        self.update_avrcp_play_status(now);
        self.service_avrcp(now, stack);
        Ok(())
    }
}
