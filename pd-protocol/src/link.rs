//! SOP, SOP′ and SOP″ protocol layer (sections 9.1.2.1 and 9.1.2.2). GoodCRC and retries
//! stay in the PHY. Only SOP can negotiate unchunked messages.

use embassy_time::{Duration, Instant, with_timeout};
use pd_message::enter_usb::EnterUsb;
use pd_message::epr_mode::{EprModeAction, EprModeObject};
use pd_message::extended::{
    Assembler, ChunkProgress, EXTENDED_HEADER_LEN, ExtendedControl, ExtendedHeader, chunk_count,
};
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::message::{self, Objects};
use pd_message::pdo::SourcePdo;
use pd_message::status::PartnerSinkCaps;
use pd_message::units::Millivolts;
use pd_message::vdm::{self, CableKind, SvdmVersion, VdmHeader};
use pd_message::{
    Body, DataRole, HEADER_LEN, Header, MAX_DATA_OBJECTS, MAX_EXTENDED_MSG_CHUNK_LEN,
    MAX_FRAME_LEN, Message, MessageType, OBJECT_LEN, ParseError, PowerRole, SpecRevision,
};
use pd_phy::{Phy, Received, Roles, RxError, Sop, TxError, TxMode};

use crate::modes::Attentions;
use crate::{CablePlug, PayloadKind, timers};

/// Ping (Type-C PD 2.0 §6.3.5); deprecated by PD 3.x.
const PD2_PING: u8 = 0b00101;

/// nMessageIDCount (Table 7.12), also the mask for the three-bit counter.
const ID_MASK: u8 = 7;

/// The length of a message in the transmit buffer.
pub type Encoded = Result<usize, message::EncodeError>;

/// Why an exchange has failed. This says nothing about the errors of the driver or
/// of the power supply, on purpose: a type of theirs in here would make every
/// step of the engines larger. They wait where the run ends, see [`Link::error`].
#[derive(Debug)]
pub enum Fault {
    /// An error of the hardware, which ends the run.
    Fatal,
    DataRoleConflict,
    /// Requires Type-C Error Recovery (§9.2.6).
    DataResetFailed,
    Timeout,
    Deferred,
    Discarded,
    Protocol,
    /// No GoodCRC after all retries. A protocol error once a PD connection
    /// exists; before that, the partner may simply not speak PD.
    Unacknowledged,
    /// A malformed SOP′ response must not reset the SOP partner.
    CableProtocol,
    /// SOP traffic that displaced an exchange (§9.1.2.1.2.6, §9.1.2.1.3.9).
    Intervening(Kept),
    /// The same, but it displaced the first message, which can be sent again.
    Displaced(Kept),
    SoftReceived(SpecRevision),
    HardReceived,
    HardRequired,
    /// The local application asked for a Hard Reset.
    HardRequested,
    /// A sink has received the Fast Role Swap signal, or a source has to send it.
    FastRoleSwap,
}

impl Fault {
    /// Once an AMS is under way a discard is no longer lost arbitration, and
    /// a missing chunk is not an unanswered optional query (§9.1.2.1.2.6).
    pub fn during_ams(self) -> Self {
        match self {
            Self::Discarded | Self::Timeout => Self::Protocol,
            _ => self,
        }
    }

    /// The first message of an AMS was not sent, so nothing has changed and it
    /// can be sent again.
    pub fn unsent(&self) -> bool {
        matches!(self, Self::Deferred | Self::Discarded | Self::Displaced(_))
    }

    /// No local soft recovery during a supply transition or a failed soft reset.
    pub fn escalate(self) -> Self {
        match self {
            Self::Fatal
            | Self::DataRoleConflict
            | Self::DataResetFailed
            | Self::HardReceived
            | Self::HardRequested
            | Self::FastRoleSwap => self,
            _ => Self::HardRequired,
        }
    }
}

/// SOP* share the same submission and MessageID rules (§9.1.2.2.1).
async fn transmit<P: Phy>(
    phy: &mut P,
    sop: Sop,
    frame: &[u8],
    mode: TxMode,
    id: &mut u8,
    error: &mut Option<P::Error>,
) -> Result<Instant, Fault> {
    let start = Instant::now();
    let result = match phy.transmit(sop, frame, mode).await {
        // Only an unsent AMS start can be deferred. A PHY must never
        // leave a response or continuation half-complete.
        Err(TxError::Deferred) => {
            return Err(match mode {
                TxMode::StartAms => Fault::Deferred,
                TxMode::Normal => Fault::HardRequired,
            });
        }
        Ok(at) if (start..=Instant::now()).contains(&at) => Ok(at),
        Ok(_) | Err(TxError::InvalidFrame) => Err(Fault::HardRequired),
        Err(TxError::Phy(e)) => {
            *error = Some(e);
            Err(Fault::Fatal)
        }
        Err(TxError::HardReset) => Err(Fault::HardReceived),
        Err(TxError::FastRoleSwap) => Err(Fault::FastRoleSwap),
        Err(TxError::NoGoodCrc) => Err(Fault::Unacknowledged),
        Err(TxError::Discarded) => Err(Fault::Discarded),
    };
    // Success, transmission error and queued discard all consume an ID.
    *id = (*id + 1) & ID_MASK;
    result
}

impl From<message::EncodeError> for Fault {
    fn from(_: message::EncodeError) -> Self {
        Self::Protocol
    }
}

#[derive(Debug, Clone, Copy)]
pub enum Packet {
    Control(C),
    /// Its objects are available through [`Link::words`] until the next read.
    Data(D),
    /// The same goes for its reassembled data and [`Link::block`].
    Extended(X),
}

/// SOP is always serviced; cable replies must match the requested plug.
#[derive(Clone, Copy)]
pub enum Receive {
    Sop,
    /// The answer to a message of this port. What may cross it is kept for later.
    Answer,
    /// Accept SPR capabilities only in the response window of Get_Source_Cap.
    SprOffer(Instant),
    Cable(CablePlug, u8),
    Chunk(u8),
    /// Between two exchanges: also a late answer of the plug that owes one.
    Idle,
}

/// A message that waits for the end of an exchange, with its data.
pub(crate) struct Crossed {
    pub packet: Packet,
    pub words: Objects,
    len: usize,
    data: [u8; MAX_EXTENDED_MSG_CHUNK_LEN],
    answer_by: Instant,
}

impl Crossed {
    pub fn data(&self) -> &[u8] {
        &self.data[..self.len]
    }
}

#[derive(Debug, Clone, Copy)]
pub enum Frame {
    Complete(Packet),
    More(X, u8),
    ChunkRequest(X, u8),
    /// Only returned while explicitly awaiting a cable reply.
    Cable(Header, Packet),
    CableMore(X, u8),
    CableChunkRequest(X, u8),
}

/// Stands for a frame that [`Link::keep`] has put aside. Every step between the
/// exchange that it displaced and the engine passes this on, so it is small.
#[derive(Debug)]
pub struct Kept(());

impl Frame {
    pub fn from_plug(&self) -> bool {
        matches!(
            self,
            Self::Cable(..) | Self::CableMore(..) | Self::CableChunkRequest(..)
        )
    }

    /// The answer to a payload.
    fn answers_payload(&self) -> bool {
        match self {
            Self::Complete(Packet::Extended(kind)) | Self::More(kind, _) => matches!(
                PayloadKind::from_type(*kind),
                Some(
                    PayloadKind::SecurityResponse
                        | PayloadKind::FirmwareUpdateResponse
                        | PayloadKind::Vendor
                )
            ),
            _ => false,
        }
    }

    /// A type that only ever answers a query of this port. Arriving late, it
    /// needs no service, unlike the start of a new AMS.
    fn is_reply(&self, role: PowerRole) -> bool {
        match self {
            // What a source may offer to a sink is information for a source.
            Self::Complete(Packet::Data(D::SourceCapabilities))
            | Self::Complete(Packet::Extended(X::EprSourceCapabilities))
            | Self::More(X::EprSourceCapabilities, _) => role == PowerRole::Source,
            Self::Complete(
                Packet::Control(C::Accept | C::Reject | C::Wait | C::NotSupported)
                | Packet::Data(D::SinkCapabilities | D::Revision | D::SourceInfo | D::BatteryStatus),
            ) => true,
            Self::Complete(Packet::Extended(x)) | Self::More(x, _) => is_reply_block(*x),
            _ => false,
        }
    }
}

fn is_reply_block(kind: X) -> bool {
    matches!(
        kind,
        X::SourceCapabilitiesExtended
            | X::SinkCapabilitiesExtended
            | X::EprSinkCapabilities
            | X::Status
            | X::PpsStatus
            | X::BatteryCapabilities
            | X::ManufacturerInfo
            | X::CountryCodes
            | X::CountryInfo
    )
}

/// nRetryCount of PD 2.0. PD 3.x repeats a message only twice.
const MAX_RETRIES: u8 = 3;
/// nDiscoverIdentityCount: a plug that ignores this many requests in a row is
/// left alone, also after a VCONN swap (§7.31.12.4, Table 7.12).
const DISCOVER_IDENTITY_LIMIT: u8 = 20;
/// A plug that works does not miss so many of these requests in a row.
const SILENT_PLUG: u8 = 3;

/// Each plug synchronizes its MessageIDs separately after a VCONN swap.
#[derive(Default)]
struct PlugState {
    synced: bool,
    tx_id: u8,
    rx_id: Option<u8>,
}

fn sop(plug: CablePlug) -> Sop {
    match plug {
        CablePlug::Near => Sop::SopPrime,
        CablePlug::Far => Sop::SopDoublePrime,
    }
}

#[derive(Clone, Copy)]
pub enum CableTx<'a> {
    Reset,
    /// VDM Header and VDOs.
    Vdm(VdmHeader, Objects),
    EnterUsb(EnterUsb),
    Manufacturer,
    Revision,
    Status,
    ChunkRequest(X, u8),
    /// One chunk of this block.
    Chunk(X, u8, &'a [u8]),
}

/// Both plugs use the same PD revision (§6.1.3) and discovery results
/// (§8.7.1.2), independent of the partner.
pub struct Cable {
    pub ready_at: Instant,
    /// Set by the plug's first answer.
    pub revision: Option<SpecRevision>,
    /// The revision to use until then. A plug that ignores 3.x may still
    /// answer PD 2.0 (§6.1.3.2).
    probe: SpecRevision,
    pub kind: Option<CableKind>,
    pub discovery: Discovery,
    near: PlugState,
    far: PlugState,
    /// This plug has got a payload that it answers in its own time.
    owes: Option<CablePlug>,
    /// Its answer, if it came in the middle of another exchange.
    late: Option<(Received, [u8; CHUNK_FRAME])>,
}

/// The longest frame of a plug: header, extended header and one chunk.
const CHUNK_FRAME: usize = HEADER_LEN + EXTENDED_HEADER_LEN + MAX_EXTENDED_MSG_CHUNK_LEN;

impl Cable {
    pub fn powered() -> Self {
        Self {
            ready_at: Instant::now() + timers::VCONN_STABLE,
            revision: None,
            probe: SpecRevision::Rev3,
            kind: None,
            discovery: Discovery::new(),
            near: PlugState::default(),
            far: PlugState::default(),
            owes: None,
            late: None,
        }
    }

    /// The initial VCONN Source meets a plug that was just powered, so their
    /// MessageIDs already agree and no Soft_Reset is needed (§8.6.1.2). The
    /// same holds after Cable Reset, which acts like a power cycle (§7.1.4).
    pub fn attached() -> Self {
        let mut cable = Self::powered();
        cable.near.synced = true;
        cable.far.synced = true;
        cable
    }

    /// Choose the revision for the next attempt while the plug is silent.
    pub fn probe_at(&mut self, revision: SpecRevision) {
        if self.revision.is_none() {
            self.probe = revision;
            self.discovery.version = match revision {
                SpecRevision::Rev2 => SvdmVersion::V1_0,
                SpecRevision::Rev3 => SvdmVersion::V2_1,
            };
        }
    }

    fn limit_to_rev2(&mut self) {
        self.revision = self.revision.map(|_| SpecRevision::Rev2);
        self.probe = SpecRevision::Rev2;
        self.discovery.version = SvdmVersion::V1_0;
    }

    pub fn latch_revision(&mut self, header: Header) -> bool {
        let Some(revision) = header.revision() else {
            return false;
        };
        if *self.revision.get_or_insert(revision) != revision {
            return false;
        }
        if revision == SpecRevision::Rev2 {
            self.discovery.version = SvdmVersion::V1_0;
        }
        true
    }

    fn plug(&mut self, plug: CablePlug) -> &mut PlugState {
        match plug {
            CablePlug::Near => &mut self.near,
            CablePlug::Far => &mut self.far,
        }
    }

    pub fn synced(&self, plug: CablePlug) -> bool {
        match plug {
            CablePlug::Near => self.near.synced,
            CablePlug::Far => self.far.synced,
        }
    }

    pub fn accept_reset(&mut self, plug: CablePlug, header: Header) -> bool {
        if header.message_id() != 0 || !self.latch_revision(header) {
            return false;
        }
        self.plug(plug).synced = true;
        true
    }
}

/// Discovery phases in §8.7.1, tracked separately for partner and cable.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Identity,
    // Carry the same discovery generation through every page and mode.
    Svids(u32),
    More(u32),
    Modes(u32),
}

pub struct Discovery {
    pub version: SvdmVersion,
    pub phase: Phase,
    pub retry_at: Instant,
}

impl Discovery {
    pub(crate) fn new() -> Self {
        Self {
            version: SvdmVersion::V2_1,
            phase: Phase::Identity,
            retry_at: Instant::now(),
        }
    }
}

/// The active supply, not the offer under negotiation. EPR mode can
/// still have an SPR object selected (§7.30.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Contract {
    Default,
    Spr,
    Epr { epr_object: bool },
}

/// Highest voltage of an SPR fixed supply (Table 6.10).
const SPR_MAX: Millivolts = Millivolts(20_000);

/// Fixed supplies above 20 V and EPR AVS belong in positions 8 to 11 (§6.5.18).
fn is_epr_supply(raw: u32) -> bool {
    match SourcePdo::from_raw(raw) {
        SourcePdo::Fixed(p) => p.voltage() > SPR_MAX,
        SourcePdo::EprAvs(_) => true,
        _ => false,
    }
}

/// What the partner has agreed to, or is about to, when the signal of a Fast Role
/// Swap interrupts an exchange. A message that settles it may have arrived before.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Due {
    /// Accept of a VCONN_Swap, and then PS_RDY.
    VconnSwap,
    /// PS_RDY: from then on the partner supplies VCONN.
    Vconn,
    /// Accept of a DR_Swap.
    DataRole,
}

/// What the signal of a Fast Role Swap has cut short.
#[derive(Default)]
pub(crate) struct Interrupted {
    /// When it came.
    signal: Option<Instant>,
    pub due: Option<Due>,
    /// The data roles have changed, but the PHY and the application don't know yet.
    data_role: bool,
    /// Another attempt to supply the cable. VCONN may be on.
    vconn: bool,
}

pub struct Link<'a, P: Phy> {
    pub phy: &'a mut P,
    /// What the driver has said to [`Fault::Fatal`].
    pub error: Option<P::Error>,
    roles: Roles,
    /// This port is the VCONN Source, even if nothing needs VCONN.
    pub vconn: bool,
    /// While this port supplies VCONN. Without `vconn`, or after
    /// [`Self::interrupt_vconn`], it may do so by mistake: a Hard Reset, or
    /// [`Self::end_vconn_swap`], switches it off.
    pub cable: Option<Cable>,
    /// The partner has taken VCONN: do not ask for it before this time (§7.13).
    pub vconn_after: Instant,
    /// tAMSRepeat after a negative reply (§7.4.5). A new offer or another power
    /// role does not end it.
    pub ams_after: Instant,
    /// This port could not bring VCONN up in a swap, which costs a Hard Reset. It
    /// does not try that again of its own accord, not even after the reset.
    pub no_vconn: bool,
    /// Whether the plug has ever sent a GoodCRC. False after some attempts. A Hard
    /// Reset changes nothing.
    plug_answers: Option<bool>,
    /// This plug has cost a Hard Reset, because it did not cooperate while the
    /// port was UFP. Once is enough, even if it sends a GoodCRC now and then.
    pub(crate) plug_failed: bool,
    /// When to try VCONN again, see [`Self::unpowered`].
    pub vconn_retry: Option<Instant>,
    /// A Data Reset has been asked for and is not over. Only a Hard Reset or USB
    /// Type-C error recovery can end it early.
    pub data_reset: bool,
    pub(crate) interrupted: Interrupted,
    /// The last power role swap was a fast one. VBUS came up at this time.
    pub fast_swap: Option<Instant>,
    pub(crate) attentions: Attentions,
    unanswered: u8,
    /// Already taken from the PHY, but not processed yet. Until then it voids
    /// everything that is to be sent (Table 7.3).
    held: Option<Received>,
    /// The only buffers for whole frames. `rx` belongs to `held` as long as there
    /// is one: until it is processed, nothing else is sent or received.
    pub(crate) rx: [u8; MAX_FRAME_LEN],
    tx: [u8; MAX_FRAME_LEN],
    /// A message that crossed an exchange, until that is over.
    crossed: Option<Crossed>,
    /// When it is too late to answer the last frame, if it had to wait.
    answer_by: Option<Instant>,
    /// Whatever was acknowledged before the last Hard Reset is void, even if
    /// the PHY still had it queued.
    epoch: Instant,
    /// Cable-only traffic must not extend the source's watchdog (§7.31.18).
    pub last_sop: Instant,
    pub last_cable: Instant,
    /// The frame behind the latest [`Kept`]. There is only ever one: it ends the
    /// exchange that it displaced.
    kept: Frame,
    revision: Option<SpecRevision>,
    /// None until the initial Source_Capabilities / Request exchange.
    pub unchunked: Option<bool>,
    tx_id: u8,
    rx_id: Option<u8>,
    /// MessageID of the PS_RDY that ended a power role swap.
    swapped_by: Option<u8>,
    assembler: Assembler,
    /// Kept here because passing them through every step costs a lot of code.
    pub(crate) words: Objects,
    pub discovery: Discovery,
    /// Applies the mandatory hard-reset rules even inside a query or chunk
    /// transfer (§7.30.7.3). Keep in step with the policy engine.
    pub contract: Contract,
    /// This port supports EPR Mode. If not, EPR_Request is merely unsupported.
    pub epr: bool,
}

impl<'a, P: Phy> Link<'a, P> {
    pub fn new(phy: &'a mut P, roles: Roles) -> Self {
        Self {
            phy,
            error: None,
            roles,
            vconn: roles.power == PowerRole::Source,
            cable: None,
            vconn_after: Instant::MIN,
            ams_after: Instant::MIN,
            vconn_retry: None,
            data_reset: false,
            interrupted: Interrupted::default(),
            no_vconn: false,
            plug_answers: None,
            plug_failed: false,
            fast_swap: None,
            attentions: Attentions::default(),
            unanswered: 0,
            held: None,
            rx: [0; _],
            tx: [0; _],
            crossed: None,
            answer_by: None,
            epoch: Instant::MIN,
            last_sop: Instant::MIN,
            last_cable: Instant::MIN,
            kept: Frame::ChunkRequest(X::ExtendedControl, 0),
            revision: None,
            unchunked: None,
            tx_id: 0,
            rx_id: None,
            swapped_by: None,
            assembler: Assembler::new(),
            words: Objects::default(),
            discovery: Discovery::new(),
            contract: Contract::Default,
            epr: false,
        }
    }

    /// Keep an error of the driver for the end of the run.
    pub fn check<T>(&mut self, result: Result<T, P::Error>) -> Result<T, Fault> {
        result.map_err(|error| {
            self.error = Some(error);
            Fault::Fatal
        })
    }

    fn check_rx<T>(&mut self, result: Result<T, RxError<P::Error>>) -> Result<T, Fault> {
        match result {
            Ok(received) => Ok(received),
            Err(RxError::HardReset) => Err(Fault::HardReceived),
            Err(RxError::FastRoleSwap) => Err(Fault::FastRoleSwap),
            Err(RxError::Phy(e)) => self.check(Err(e)),
        }
    }

    /// Switch VCONN, for an exchange that depends on it.
    pub(crate) async fn set_vconn(&mut self, on: bool) -> Result<(), Fault> {
        match self.phy.set_vconn(on).await {
            Ok(()) => Ok(()),
            Err(TxError::HardReset) => Err(Fault::HardReceived),
            Err(TxError::FastRoleSwap) => Err(Fault::FastRoleSwap),
            Err(TxError::Phy(e)) => self.check(Err(e)),
            Err(_) => Err(Fault::HardRequired),
        }
    }

    /// The signal of a Fast Role Swap has cut a Soft_Reset off. The partner may have
    /// got it or not, so the next MessageID has to be new in both cases.
    pub fn restore_id(&mut self, before: u8) {
        self.tx_id = before.max(1);
    }

    pub fn next_id(&self) -> u8 {
        self.tx_id
    }

    pub fn reset_ids(&mut self) {
        self.tx_id = 0;
        self.rx_id = None;
    }

    pub fn hard_reset(&mut self) {
        self.epoch = Instant::now();
        self.reset_ids();
        self.revision = None;
        self.unchunked = None;
        self.discovery = Discovery::new();
        self.contract = Contract::Default;
        // Rp and Rd stay, and the port with Rp supplies VCONN (§7.1.3).
        self.vconn = self.roles.power == PowerRole::Source;
        self.cable = None;
        self.vconn_after = Instant::MIN;
        self.ams_after = Instant::MIN;
        self.data_reset = false;
        self.interrupted = Interrupted::default();
        self.fast_swap = None;
        self.unanswered = 0;
        self.held = None;
        self.crossed = None;
    }

    /// Forget messages whose answer would be overdue (tReceiverResponse), after
    /// a time without reading any. The partner has given up on them.
    pub fn drop_overdue(&mut self) {
        let oldest = Instant::now().saturating_sub(timers::RECEIVER_RESPONSE);
        self.epoch = self.epoch.max(oldest);
    }

    /// The new source's PS_RDY ended a power role swap. Any MessageID may follow,
    /// but this port's counter runs on (§7.32.1.3). The partner repeats that
    /// PS_RDY if it missed GoodCRC.
    pub fn end_swap(&mut self) {
        let last = self.rx_id.take();
        self.swapped_by = last.filter(|_| self.roles.power == PowerRole::Sink);
        self.interrupted = Interrupted::default();
        self.contract = Contract::Default;
    }

    /// A Fast Role Swap is not over until the first contract is (§10.4.2).
    pub fn in_fast_swap(&self) -> bool {
        self.fast_swap.is_some() && self.contract == Contract::Default
    }

    pub(crate) fn other_power_role(&mut self) -> Roles {
        self.roles.power = match self.roles.power {
            PowerRole::Sink => PowerRole::Source,
            PowerRole::Source => PowerRole::Sink,
        };
        self.roles
    }

    pub fn power_role(&self) -> PowerRole {
        self.roles.power
    }

    /// This frame only ever answers a query, so it needs no service if late.
    pub(crate) fn is_reply(&self, frame: &Frame) -> bool {
        frame.is_reply(self.roles.power)
    }

    /// Answers to payloads and vendor messages come when the partner is done with
    /// them, maybe just when this port has asked something else. Attention needs
    /// no answer, so there is no harm in it either. A new request may not come
    /// then.
    pub(crate) fn may_cross(&self, frame: &Frame) -> bool {
        match frame {
            Frame::Complete(Packet::Data(D::VendorDefined)) => {
                let header = VdmHeader(self.words()[0]);
                if header.is_structured() {
                    header.command() == vdm::Command::Attention
                } else {
                    self.is_dfp()
                }
            }
            frame => frame.answers_payload(),
        }
    }

    /// Keep a message that may cross an exchange for [`Receive::Idle`]. Any other
    /// comes back, and so does one that is too long. There is room for one: the
    /// second takes the place of the first, which is returned. Until there is a
    /// contract, nothing may come in between (§10.4.2).
    pub(crate) fn set_aside(&mut self, frame: Frame) -> Result<Option<Crossed>, Frame> {
        if self.contract == Contract::Default || !self.may_cross(&frame) {
            return Err(frame);
        }
        let Frame::Complete(packet) = frame else {
            return Err(frame);
        };
        let block = match packet {
            Packet::Extended(_) => self.assembler.data(),
            _ => &[],
        };
        let mut data = [0; MAX_EXTENDED_MSG_CHUNK_LEN];
        let Some(start) = data.get_mut(..block.len()) else {
            return Err(Frame::Complete(packet));
        };
        start.copy_from_slice(block);
        let new = Crossed {
            packet,
            words: self.words,
            len: block.len(),
            data,
            answer_by: self.last_sop + timers::RECEIVER_RESPONSE,
        };
        Ok(self.crossed.replace(new))
    }

    fn unpack(&mut self, crossed: Crossed) -> Option<Frame> {
        if let Packet::Extended(kind) = crossed.packet {
            let header = ExtendedHeader::unchunked(crossed.len as u16);
            (self.assembler.push(kind.bits(), header, crossed.data())).ok()?;
        }
        self.words = crossed.words;
        self.answer_by = Some(crossed.answer_by);
        Some(Frame::Complete(crossed.packet))
    }

    /// The message that was set aside, if it is a VDM.
    pub(crate) fn take_vdm(&mut self) -> Option<Crossed> {
        self.crossed
            .take_if(|c| matches!(c.packet, Packet::Data(D::VendorDefined)))
    }

    /// The sender of the last frame does not expect an answer any more
    /// (tReceiverResponse).
    pub(crate) fn too_late(&self) -> bool {
        self.answer_by.is_some_and(|at| Instant::now() >= at)
    }

    /// Put a frame aside that the engine has to serve.
    #[inline(never)]
    pub fn keep(&mut self, frame: Frame) -> Kept {
        self.kept = frame;
        Kept(())
    }

    /// The frame that was put aside.
    pub fn kept(&self, _: &Kept) -> Frame {
        self.kept
    }

    /// What a message means that comes instead of the answer to a structured
    /// VDM. PD 2.0 lets the partner interrupt such an exchange (§6.4.4.2), but
    /// PD 3.x does not (Table 7.1).
    pub(crate) fn unexpected(&mut self, frame: Frame) -> Fault {
        if self.revision() == SpecRevision::Rev2 || self.may_cross(&frame) {
            Fault::Intervening(self.keep(frame))
        } else {
            Fault::Protocol
        }
    }

    /// With a PD 2.0 partner in an Explicit Contract, the cable must also be
    /// addressed as PD 2.0 (Table 6.1). Before a message to it is put together.
    pub(crate) fn limit_cable(&mut self) {
        if self.revision() == SpecRevision::Rev2
            && let Some(cable) = &mut self.cable
        {
            cable.limit_to_rev2();
        }
    }

    /// Whether the plug may still be asked who it is. If it does not cooperate, a
    /// UFP has to send a Hard Reset (§9.2.26.2.4), a DFP only a Cable Reset. So a
    /// UFP is careful: after a VCONN_Swap the plug needs a Soft_Reset first, which
    /// is not for a cable without PD (§8.7.1).
    pub fn can_discover(&self) -> bool {
        let synced = (self.cable.as_ref()).is_some_and(|c| c.synced(CablePlug::Near));
        self.unanswered < DISCOVER_IDENTITY_LIMIT
            && self.trusts_plug()
            && (synced || self.is_dfp() || self.plug_answers != Some(false))
    }

    /// Whether this port may still talk to the plug. A UFP may not, once that has
    /// cost a Hard Reset.
    pub(crate) fn trusts_plug(&self) -> bool {
        self.is_dfp() || !self.plug_failed
    }

    /// Set if the cable needs VCONN, but this port has failed to supply it.
    pub fn unpowered(&self) -> Option<Instant> {
        self.vconn_retry
            .filter(|_| self.vconn && self.cable.is_none())
    }

    /// One of the ports has signaled a Fast Role Swap: whatever arrived before, or was
    /// about to be sent, is void (§10.4), even if its GoodCRC took longer.
    pub fn signaled(&mut self, at: Instant) {
        self.epoch = self.epoch.max(at);
        self.interrupted.signal = Some(at);
        self.crossed = None;
    }

    /// Is this message void, because a reset or the signal of a Fast Role Swap came
    /// after it? But if the partner has got the GoodCRC, what it settles is a fact.
    fn is_void(&mut self, at: Instant, header: Option<Header>) -> bool {
        let kind = header.map(|h| h.message_type());
        let old = at < self.epoch;
        let is_old = |signal| at < signal + timers::LAST_GOODCRC;
        if !old
            && (kind == Some(MessageType::Control(C::FrSwap))
                || !self.interrupted.signal.is_some_and(is_old))
        {
            return false;
        }
        if old || self.interrupted.signal.is_some_and(|signal| at <= signal) {
            match (self.interrupted.due, kind) {
                (Some(Due::VconnSwap), Some(MessageType::Control(C::Accept))) => {
                    self.interrupted.due = Some(Due::Vconn);
                }
                (Some(Due::Vconn), Some(MessageType::Control(C::PsRdy))) => {
                    self.interrupted.due = None;
                    self.vconn = false;
                    self.vconn_after = at + self.vconn_retry_delay();
                }
                (Some(Due::DataRole), Some(MessageType::Control(C::Accept))) => {
                    self.interrupted.due = None;
                    self.roles.data = self.other_data_role();
                    self.interrupted.data_role = true;
                }
                _ => {}
            }
        }
        true
    }

    /// tVconnSwapDelayDFP or tVconnSwapDelayUFP, after the partner took VCONN.
    pub(crate) fn vconn_retry_delay(&self) -> Duration {
        if self.is_dfp() {
            timers::VCONN_RETRY_DFP
        } else {
            timers::VCONN_RETRY_UFP
        }
    }

    /// The partner accepted a DR_Swap just before the signal. Returns the new role.
    pub async fn end_data_swap(&mut self) -> Result<Option<DataRole>, Fault> {
        if !core::mem::take(&mut self.interrupted.data_role) {
            return Ok(None);
        }
        self.set_data_role(self.roles.data).await?;
        Ok(Some(self.roles.data))
    }

    /// The signal came while VCONN was switched on, after a failure or at the start.
    pub fn interrupt_vconn(&mut self) {
        self.cable = Some(Cable::attached());
        self.interrupted.vconn = true;
    }

    /// A Fast Role Swap was faster than PS_RDY, or than the Hard Reset for a VCONN
    /// switch that failed, or it has interrupted an attempt to supply the cable. Switch
    /// VCONN off then. True if the partner has become the VCONN Source.
    pub async fn end_vconn_swap(&mut self) -> Result<bool, Fault> {
        if self.cable.is_none() || self.vconn && !self.interrupted.vconn {
            return Ok(false);
        }
        self.set_vconn(false).await?;
        self.cable = None;
        Ok(!self.vconn)
    }

    /// A Hard Reset switches VCONN off (§7.1.3). The partner may repeat the reset
    /// that is already being served, and the hardware may signal that it loses its
    /// power, but no contract is left that a Fast Role Swap could save.
    pub async fn cut_vconn(&mut self) -> Result<(), TxError<P::Error>> {
        for _ in 0..2 {
            match self.phy.set_vconn(false).await {
                Err(TxError::HardReset | TxError::FastRoleSwap) => {}
                result => return result,
            }
        }
        match self.phy.set_vconn(false).await {
            Err(TxError::HardReset) => Ok(()),
            result => result,
        }
    }

    /// Discard everything the PHY reports, also Hard Resets, for a while. PD
    /// communication is off until a Hard Reset is complete (§9.1.2.4.1), and
    /// what crossed it must not start another one.
    pub async fn discard_for(&mut self, duration: Duration) -> Result<(), Fault> {
        self.held = None;
        let failed = async {
            loop {
                if let Err(RxError::Phy(e)) = self.phy.receive(&mut self.rx).await {
                    return e;
                }
            }
        };
        match with_timeout(duration, failed).await {
            Ok(e) => self.check(Err(e)),
            Err(_) => Ok(()),
        }
    }

    pub fn is_dfp(&self) -> bool {
        self.roles.data == DataRole::Dfp
    }

    pub fn data_role(&self) -> DataRole {
        self.roles.data
    }

    /// Exchange DFP and UFP after Accept (§7.12.1). For USB this is a detach,
    /// so the partner has to be discovered again. MessageIDs carry on.
    pub async fn swap_data_role(&mut self) -> Result<(), Fault> {
        self.set_data_role(self.other_data_role()).await
    }

    fn other_data_role(&self) -> DataRole {
        match self.roles.data {
            DataRole::Dfp => DataRole::Ufp,
            DataRole::Ufp => DataRole::Dfp,
        }
    }

    /// After a Hard Reset the port with Rp is the DFP and the other one the UFP
    /// (§7.1.3). Returns whether the role has changed.
    pub async fn restore_data_role(&mut self) -> Result<bool, Fault> {
        let default = match self.roles.power {
            PowerRole::Source => DataRole::Dfp,
            PowerRole::Sink => DataRole::Ufp,
        };
        let changed = self.roles.data != default;
        if changed {
            self.set_data_role(default).await?;
        }
        Ok(changed)
    }

    async fn set_data_role(&mut self, data: DataRole) -> Result<(), Fault> {
        self.roles.data = data;
        self.discovery.phase = Phase::Identity;
        let set = self.phy.set_roles(self.roles).await;
        self.check(set)
    }

    pub fn revision(&self) -> SpecRevision {
        self.revision.unwrap_or(SpecRevision::Rev3)
    }

    /// The revision is fixed: a sink has received Source_Capabilities, or a
    /// source has received a Request, since attach or the last Hard Reset
    /// (§6.1.3.1).
    pub fn negotiated(&self) -> bool {
        self.revision.is_some()
    }

    pub fn response_deadline(&self) -> Instant {
        self.last_sop
            + match self.revision() {
                SpecRevision::Rev2 => timers::LEGACY_RESPONSE,
                SpecRevision::Rev3 => timers::RESPONSE,
            }
    }

    fn header(&self, kind: MessageType) -> Header {
        self.header_at(kind, self.revision())
    }

    fn header_at(&self, kind: MessageType, revision: SpecRevision) -> Header {
        Header::new(
            kind,
            self.tx_id,
            self.roles.power,
            self.roles.data,
            revision,
        )
    }

    pub fn accept_soft_reset(
        &mut self,
        revision: SpecRevision,
    ) -> impl Future<Output = Result<(), Fault>> {
        let header = self.header_at(MessageType::Control(C::Accept), revision);
        self.send_header(header, TxMode::Normal)
    }

    fn send_header(
        &mut self,
        header: Header,
        mode: TxMode,
    ) -> impl Future<Output = Result<(), Fault>> {
        self.tx[..HEADER_LEN].copy_from_slice(&header.to_bytes());
        self.send(Ok(HEADER_LEN), mode)
    }

    /// Send what was just encoded.
    pub async fn send(&mut self, message: Encoded, mode: TxMode) -> Result<(), Fault> {
        let len = message?;
        let mode = match self.revision() {
            SpecRevision::Rev2 => TxMode::Normal,
            SpecRevision::Rev3 => mode,
        };
        if self.held.is_some() {
            return Err(Fault::Discarded);
        }
        let id = self.tx_id;
        let mut repeats = 0;
        self.last_sop = loop {
            let id_after = &mut self.tx_id;
            let error = &mut self.error;
            match transmit(self.phy, Sop::Sop, &self.tx[..len], mode, id_after, error).await {
                Err(Fault::Discarded)
                    if mode == TxMode::Normal
                        && repeats <= MAX_RETRIES
                        && self.displaced_by_repeat().await? =>
                {
                    // It is still the same message.
                    self.tx_id = id;
                    repeats += 1;
                }
                result => break result?,
            }
        };
        Ok(())
    }

    pub(crate) fn rev3_plug(&self) -> bool {
        self.cable.as_ref().and_then(|c| c.revision) == Some(SpecRevision::Rev3)
    }

    pub async fn send_cable(
        &mut self,
        plug: CablePlug,
        tx: CableTx<'_>,
        mode: TxMode,
    ) -> Result<(), Fault> {
        // As in `Exchange::ask_plug`.
        if !P::VCONN_SWAP {
            return Err(Fault::CableProtocol);
        }
        self.limit_cable();
        let cable = self.cable.as_mut().ok_or(Fault::CableProtocol)?;
        // The next exchange gives up on an answer that is still due.
        cable.owes = None;
        cable.late = None;
        let kind = match tx {
            CableTx::Reset => {
                *cable.plug(plug) = PlugState::default();
                MessageType::Control(C::SoftReset)
            }
            CableTx::Vdm(..) => MessageType::Data(D::VendorDefined),
            CableTx::EnterUsb(_) => MessageType::Data(D::EnterUsb),
            CableTx::Status => MessageType::Control(C::GetStatus),
            CableTx::Revision => MessageType::Control(C::GetRevision),
            CableTx::Manufacturer => MessageType::Extended(X::GetManufacturerInfo),
            CableTx::ChunkRequest(x, _) | CableTx::Chunk(x, ..) => MessageType::Extended(x),
        };
        // B8 = 0 (from port), B5 reserved = 0 on SOP′/SOP″ (Table 6.2).
        let header = Header::new(
            kind,
            cable.plug(plug).tx_id,
            Roles::SINK.power,
            Roles::SINK.data,
            cable.revision.unwrap_or(cable.probe),
        );
        let buf = &mut self.tx;
        let len = match tx {
            CableTx::Reset | CableTx::Status | CableTx::Revision => {
                buf[..HEADER_LEN].copy_from_slice(&header.to_bytes());
                HEADER_LEN
            }
            CableTx::Vdm(vdm, vdos) => {
                let vdos = vdos.as_slice();
                let mut words = [vdm.0; MAX_DATA_OBJECTS];
                let len = 1 + vdos.len();
                words
                    .get_mut(1..len)
                    .ok_or(Fault::Protocol)?
                    .copy_from_slice(vdos);
                message::encode_data(header, &words[..len], buf)?
            }
            CableTx::EnterUsb(object) => message::encode_data(header, &[object.raw()], buf)?,
            // Target 0 = port/cable plug (Table 6.65); always chunked (§6.5).
            CableTx::Manufacturer => message::encode_chunk(header, 0, &[0, 0], buf)?,
            CableTx::ChunkRequest(_, n) => message::encode_chunk_request(header, n, buf)?,
            CableTx::Chunk(_, n, block) => message::encode_chunk(header, n, block, buf)?,
        };
        if self.held.is_some() {
            return Err(Fault::Discarded);
        }
        let start = Instant::now();
        let id = &mut cable.plug(plug).tx_id;
        match transmit(
            self.phy,
            sop(plug),
            &self.tx[..len],
            mode,
            id,
            &mut self.error,
        )
        .await
        {
            // Only Discover Identity is exempt from cable Soft_Reset on
            // missing GoodCRC (§8.6.1.2.1).
            Err(Fault::Unacknowledged) if matches!(tx, CableTx::Vdm(v, _) if v.is_discover_identity()) =>
            {
                self.unanswered += 1;
                if self.unanswered >= SILENT_PLUG {
                    self.plug_answers.get_or_insert(false);
                }
                cable.ready_at = start + timers::DISCOVER_IDENTITY;
                Err(Fault::Timeout)
            }
            Err(Fault::Unacknowledged) => Err(Fault::CableProtocol),
            Ok(at) => {
                self.last_cable = at;
                self.unanswered = 0;
                self.plug_answers = Some(true);
                Ok(())
            }
            Err(e) => Err(e),
        }
    }

    pub fn control(&mut self, kind: C, mode: TxMode) -> impl Future<Output = Result<(), Fault>> {
        let message = self.encode_control(kind);
        self.send(message, mode)
    }

    pub fn data(
        &mut self,
        kind: D,
        objects: &[u32],
        mode: TxMode,
    ) -> impl Future<Output = Result<(), Fault>> + use<'_, 'a, P> {
        let message = self.encode_data(kind, objects);
        self.send(message, mode)
    }

    // Whoever has a choice of messages encodes one of them and then waits in one
    // place for `send`: every `.await` costs code.

    pub fn encode_control(&mut self, kind: C) -> Encoded {
        let header = self.header(MessageType::Control(kind));
        self.tx[..HEADER_LEN].copy_from_slice(&header.to_bytes());
        Ok(HEADER_LEN)
    }

    pub fn encode_data(&mut self, kind: D, objects: &[u32]) -> Encoded {
        let header = self.header(MessageType::Data(kind));
        message::encode_data(header, objects, &mut self.tx)
    }

    pub fn encode_extended_control(&mut self, control: ExtendedControl) -> Encoded {
        self.encode_extended(X::ExtendedControl, 0, &control.to_bytes())
    }

    pub fn chunked(&self) -> bool {
        self.unchunked != Some(true)
    }

    /// One chunk of `block`, or all of it.
    pub fn encode_extended(&mut self, kind: X, number: u8, block: &[u8]) -> Encoded {
        let header = self.header(MessageType::Extended(kind));
        if self.chunked() {
            message::encode_chunk(header, number, block, &mut self.tx)
        } else {
            message::encode_unchunked(header, block, &mut self.tx)
        }
    }

    pub fn request_chunk(&mut self, kind: X, next: u8) -> impl Future<Output = Result<(), Fault>> {
        let header = self.header(MessageType::Extended(kind));
        let encoded = message::encode_chunk_request(header, next, &mut self.tx);
        self.send(encoded, TxMode::Normal)
    }

    /// The objects of the last [`Packet::Data`].
    pub fn words(&self) -> &[u32] {
        self.words.as_slice()
    }

    /// The same as a copy to keep.
    pub fn objects(&self) -> Objects {
        self.words
    }

    /// The data of the last [`Packet::Extended`].
    pub fn block(&self) -> &[u8] {
        self.assembler.data()
    }

    /// Only a new message voids a pending one (Figure 9.10), but a PHY cannot
    /// tell. If our GoodCRC was lost, the partner repeats its message just when
    /// the answer to it is due. Anything else is kept for the next read.
    async fn displaced_by_repeat(&mut self) -> Result<bool, Fault> {
        let receive = self.phy.receive(&mut self.rx);
        let received = match with_timeout(timers::DISPLACED, receive).await {
            Ok(received) => self.check_rx(received)?,
            Err(_) => return Ok(false),
        };
        let header = Header::from_bytes([self.rx[0], self.rx[1]]);
        let repeat = received.sop == Sop::Sop
            && received.len >= HEADER_LEN
            && (self.last_sop..=Instant::now()).contains(&received.acknowledged_at)
            && header.message_type() != MessageType::Control(C::SoftReset)
            && self.rx_id == Some(header.message_id());
        if repeat {
            self.last_sop = received.acknowledged_at;
        } else {
            self.held = Some(received);
        }
        Ok(repeat)
    }

    /// The plug has got a payload, and may answer whenever it is ready.
    pub(crate) fn await_answer(&mut self, plug: CablePlug) {
        if let Some(cable) = &mut self.cable {
            cable.owes = Some(plug);
        }
    }

    /// The plug that owed an answer, once it has come.
    pub(crate) fn answered(&mut self) -> Option<CablePlug> {
        self.cable.as_mut()?.owes.take()
    }

    /// The answer that came in the middle of another exchange. The plug does not
    /// wait long for somebody to ask for the rest of it.
    fn late_answer(&mut self) -> Option<(Received, [u8; CHUNK_FRAME])> {
        let (received, frame) = self.cable.as_mut()?.late.take()?;
        let bytes = &frame[..received.len];
        let complete = !matches!(
            Message::parse(bytes).map(|message| message.body),
            Ok(Body::Extended { header, .. }) if chunk_count(header.data_size()) > 1
        );
        let recent = Instant::now() < received.acknowledged_at + timers::CHUNK_REQUEST;
        (complete || recent).then_some((received, frame))
    }

    /// The answer of the plug makes no sense.
    pub(crate) fn dismiss_answer(&mut self) {
        if let Some(plug) = self.answered() {
            self.distrust(plug);
        }
    }

    /// The plug has broken off an exchange: reset it before the next one.
    pub(crate) fn distrust(&mut self, plug: CablePlug) {
        if let Some(cable) = &mut self.cable {
            cable.owes = None;
            cable.late = None;
            cable.plug(plug).synced = false;
        }
    }

    /// The next frame between two exchanges, see [`Receive::Idle`]. Cancel-safe.
    pub async fn idle_frame(&mut self) -> Result<Frame, Fault> {
        loop {
            match self.frame(Receive::Idle).await {
                Err(Fault::CableProtocol) => self.dismiss_answer(),
                result => return result,
            }
        }
    }

    /// Cancel-safe: only the PHY receive can suspend here. Never race sending a
    /// chunk request against a local policy command.
    pub async fn frame(&mut self, expected: Receive) -> Result<Frame, Fault> {
        self.answer_by = None;
        if matches!(expected, Receive::Idle)
            && let Some(crossed) = self.crossed.take()
            && let Some(frame) = self.unpack(crossed)
        {
            return Ok(frame);
        }
        loop {
            let late = match expected {
                Receive::Idle => self.late_answer(),
                _ => None,
            };
            let received = if let Some((received, _)) = late {
                received
            } else if let Some(received) = self.held.take() {
                received
            } else {
                let received = self.phy.receive(&mut self.rx).await;
                self.check_rx(received)?
            };
            let buf = late.as_ref().map_or(&self.rx[..], |(_, frame)| frame);
            let header = (buf.get(..received.len))
                .and_then(<[u8]>::first_chunk)
                .copied()
                .map(Header::from_bytes);
            // Nothing that a plug says settles anything between the ports.
            let from_partner = header.filter(|_| received.sop == Sop::Sop);
            if self.is_void(received.acknowledged_at, from_partner) {
                continue;
            }
            let buf = late.as_ref().map_or(&self.rx[..], |(_, frame)| frame);
            let bytes = buf.get(..received.len).unwrap_or_default();
            if bytes.len() == HEADER_LEN
                && header.is_some_and(|h| h.message_type() == MessageType::Control(C::GoodCrc))
            {
                continue;
            }
            let (last, rx_id, cable) = match received.sop {
                Sop::Sop => (&mut self.last_sop, &mut self.rx_id, None),
                sop => {
                    let Some(cable) = &mut self.cable else {
                        continue;
                    };
                    if header.is_some_and(|h| !h.cable_plug()) {
                        continue;
                    }
                    let plug = if sop == Sop::SopPrime {
                        CablePlug::Near
                    } else {
                        CablePlug::Far
                    };
                    let (revision, owes) = (cable.revision, cable.owes);
                    let rx_id = &mut cable.plug(plug).rx_id;
                    match expected {
                        Receive::Cable(target, chunk) if target == plug => {
                            (&mut self.last_cable, rx_id, Some((revision, chunk)))
                        }
                        Receive::Idle if owes == Some(plug) => {
                            (&mut self.last_cable, rx_id, Some((revision, 0)))
                        }
                        _ => {
                            let id = header.map(|h| h.message_id());
                            if owes == Some(plug) && *rx_id != id {
                                // Its turn comes after this exchange.
                                cable.late = (bytes.len() <= CHUNK_FRAME).then(|| {
                                    let mut frame = [0; CHUNK_FRAME];
                                    frame[..bytes.len()].copy_from_slice(bytes);
                                    (received, frame)
                                });
                            } else if id.is_some() {
                                // A late reply still got GoodCRC. Remember its ID
                                // so a retry cannot answer a later query on this
                                // plug.
                                *rx_id = id;
                            }
                            continue;
                        }
                    }
                }
            };
            let malformed = if cable.is_some() {
                Fault::CableProtocol
            } else {
                Fault::Protocol
            };
            // A response predating its request or from a future clock cannot
            // establish a contract. Do not let it move a deadline.
            if !(*last..=Instant::now()).contains(&received.acknowledged_at) {
                return Err(Fault::HardRequired);
            }
            // Even an acknowledged malformed frame can race a power timeout.
            *last = received.acknowledged_at;
            let Some(header) = header else {
                return Err(malformed);
            };
            // §§7.32.1.2, 9.1.2.3: store the acknowledged ID before
            // interpreting the payload, even for ignored chunks (Table 6.57).
            let kind = header.message_type();
            let id = header.message_id();
            if received.sop == Sop::Sop
                && kind == MessageType::Control(C::PsRdy)
                && self.swapped_by == Some(id)
            {
                continue;
            }
            if received.sop == Sop::Sop {
                self.swapped_by = None;
            }
            if kind != MessageType::Control(C::SoftReset) && rx_id.replace(id) == Some(id) {
                continue;
            }
            // Only now: a retried Accept of a DR_Swap still has the old role.
            if received.sop == Sop::Sop && header.data_role() == self.roles.data {
                return Err(Fault::DataRoleConflict);
            }
            let msg = match Message::parse(bytes) {
                Ok(msg) => msg,
                Err(ParseError::ReservedChunk) => continue,
                Err(_) => return Err(malformed),
            };
            if let Some((revision, expected_chunk)) = cable {
                if revision.is_some_and(|r| Some(r) != header.revision()) {
                    return Err(Fault::CableProtocol);
                }
                let packet = match (kind, msg.body) {
                    (MessageType::Control(c), Body::Control) if expected_chunk == 0 => {
                        Packet::Control(c)
                    }
                    (MessageType::Data(d), Body::Data(words)) if expected_chunk == 0 => {
                        self.words = words;
                        Packet::Data(d)
                    }
                    (MessageType::Extended(x), Body::Extended { header, .. })
                        if header.chunked() && header.request_chunk() =>
                    {
                        return Ok(Frame::CableChunkRequest(x, header.chunk_number()));
                    }
                    (MessageType::Extended(x), Body::Extended { header, payload })
                        if header.chunked()
                            && header.chunk_number() == expected_chunk
                            && revision == Some(SpecRevision::Rev3) =>
                    {
                        // A single AMS owns the assembler. An intervening SOP
                        // frame abandons this exchange, never its own payload.
                        match self
                            .assembler
                            .push(x.bits(), header, payload)
                            .map_err(|_| Fault::CableProtocol)?
                        {
                            ChunkProgress::Complete => Packet::Extended(x),
                            ChunkProgress::NeedChunk { next } => {
                                return Ok(Frame::CableMore(x, next));
                            }
                        }
                    }
                    _ => return Err(Fault::CableProtocol),
                };
                return Ok(Frame::Cable(msg.header, packet));
            }
            if kind == MessageType::Control(C::SoftReset) {
                // Before the first capabilities, reply at the sender's
                // revision without fixing the revision of the Request (§6.1.3.1).
                let revision = self
                    .revision
                    .or(msg.header.revision())
                    .ok_or(Fault::Protocol)?;
                return Err(Fault::SoftReceived(revision));
            }
            let decisive = match self.roles.power {
                PowerRole::Sink => D::SourceCapabilities,
                PowerRole::Source => D::Request,
            };
            if kind == MessageType::Data(decisive) && self.revision.is_none() {
                let revision = msg.header.revision().ok_or(Fault::Protocol)?;
                self.revision = Some(revision);
                // PD 2.0 only knows structured VDMs of version 1.0.
                if revision == SpecRevision::Rev2 {
                    self.discovery.version = SvdmVersion::V1_0;
                }
            }
            if self.revision() == SpecRevision::Rev2
                && kind == MessageType::Control(C::Reserved(PD2_PING))
            {
                continue;
            }
            // §§8.1, 8.3: ignore SOP VDMs until the first PS_RDY, after
            // storing MessageID but before requesting any VDEM chunks.
            if matches!(self.contract, Contract::Default)
                && matches!(
                    kind,
                    MessageType::Data(D::VendorDefined)
                        | MessageType::Extended(X::VendorDefinedExtended)
                )
            {
                continue;
            }
            if let Contract::Epr { epr_object } = self.contract {
                // §7.30.7.3 exempts only a solicited SPR capability response.
                let wrong_mode = match kind {
                    MessageType::Data(D::SourceCapabilities) => {
                        self.roles.power == PowerRole::Sink
                            && !matches!(expected, Receive::SprOffer(until) if self.last_sop < until)
                    }
                    MessageType::Data(D::Request) => self.roles.power == PowerRole::Source,
                    _ => false,
                };
                if wrong_mode
                    || (epr_object
                        && kind == MessageType::Data(D::EprMode)
                        && matches!(msg.objects(), [word] if EprModeObject(*word).action() == EprModeAction::Exit))
                {
                    return Err(Fault::HardRequired);
                }
            } else if kind == MessageType::Data(D::EprRequest)
                && self.roles.power == PowerRole::Source
                && self.epr
            {
                return Err(Fault::HardRequired);
            }
            let expected_chunk = match expected {
                Receive::Chunk(n) => n,
                _ => 0,
            };
            let frame = match (kind, msg.body) {
                (MessageType::Control(c), Body::Control) => Frame::Complete(Packet::Control(c)),
                (MessageType::Data(d), Body::Data(objects)) => {
                    self.words = objects;
                    Frame::Complete(Packet::Data(d))
                }
                // A legacy partner has no chunk layer. Report the unsupported
                // type without trying to solicit more data using a Rev 2 header.
                (MessageType::Extended(x), _) if self.revision() == SpecRevision::Rev2 => {
                    Frame::Complete(Packet::Extended(x))
                }
                (MessageType::Extended(x), Body::Extended { header, payload }) => {
                    if header.chunked() != self.chunked() {
                        return Err(Fault::Protocol);
                    }
                    let number = header.chunk_number();
                    if header.request_chunk() {
                        return Ok(Frame::ChunkRequest(x, number));
                    }
                    // Table 6.70: an unknown SKEDB version is ignored after
                    // GoodCRC and duplicate filtering. Keep the original wait
                    // deadline and do not request chunks of an unknown format.
                    if number == 0
                        && x == X::SinkCapabilitiesExtended
                        && PartnerSinkCaps::unsupported_version(payload)
                    {
                        continue;
                    }
                    if number != expected_chunk && number != 0 {
                        return Err(Fault::Protocol);
                    }
                    match self
                        .assembler
                        .push(x.bits(), header, payload)
                        .map_err(|_| Fault::Protocol)?
                    {
                        ChunkProgress::Complete => {
                            if matches!(self.contract, Contract::Epr { .. })
                                && x == X::EprSourceCapabilities
                                && self
                                    .block()
                                    .as_chunks::<OBJECT_LEN>()
                                    .0
                                    .iter()
                                    .take(MAX_DATA_OBJECTS)
                                    .any(|b| is_epr_supply(u32::from_le_bytes(*b)))
                            {
                                return Err(Fault::HardRequired);
                            }
                            Frame::Complete(Packet::Extended(x))
                        }
                        ChunkProgress::NeedChunk { next } => Frame::More(x, next),
                    }
                }
                _ => return Err(Fault::Protocol),
            };
            if expected_chunk != 0
                && !matches!(msg.body, Body::Extended { header, .. } if header.chunk_number() == expected_chunk)
            {
                return Err(Fault::Intervening(self.keep(frame)));
            }
            return Ok(frame);
        }
    }
}
