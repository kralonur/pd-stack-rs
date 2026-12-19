//! Fuzz a dual-role port in SPR Mode: power and data role swaps, Fast Role
//! Swaps, VCONN swaps, Alternate Modes, USB modes, Data Reset, and payloads for
//! authentication, firmware update and vendors. The first byte selects the port
//! (see [`Setup`]). Then each step is a delay index (top 3 bits) and an action
//! (low 5 bits):
//!
//! - 0 only advances time.
//! - 1..=26 is the length of a raw SOP frame that follows.
//! - 27 is a Fast Role Swap signal, if the port watches for one, or is a source
//!   that may send one by itself. Otherwise VCONN fails.
//! - 28 lets the partner act correctly: it answers the last message, or else
//!   starts something. The next byte makes its choice (see [`Port::partner`]).
//! - 29 is a raw frame with its length in the next byte, SOP′ if bit 7 is set.
//! - 30 is a local command from the next byte. Bit 7 loses the next GoodCRC.
//! - 31 is Hard Reset Signaling.
#![no_main]

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::future::poll_fn;
use std::task::{Context, Poll, Waker};

use critical_section as _;
use embassy_time::{Duration, Instant, MockDriver, Timer};
use libfuzzer_sys::fuzz_target;
use pd_drp::{Config, Error, PowerEvent, PowerRole, SwapDecision, run};
use pd_message::enter_usb::{EnterUsb, UsbMode};
use pd_message::extended::ExtendedHeader;
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::message::Body;
use pd_message::pdo::{FrsCurrent, SinkFixed, SinkPdo};
use pd_message::rdo::ObjectPosition;
use pd_message::status::{LocalSourceCaps, SinkCapsExtended};
use pd_message::units::{Milliamps as Ma, Millivolts as Mv, Milliwatts as Mw};
use pd_message::vdm::{
    Command as Vdm, CommandType, ConnectorType, DfpProduct, ModeKinds, PortIdentity, SvdmVersion,
    SvidModes, UfpModes, UfpProduct, Usb4Speed, UsbData, VdmHeader,
};
use pd_message::{HEADER_LEN, Message, MessageType};
use pd_phy::{
    DualRolePhy, Phy, Received, Roles, Rp, RxError, SinkPhy, Sop, SourcePhy, TxError, TxMode,
};
use pd_source::{
    AltMode, CableConnection, CablePlug, DataReset, DataRole, DiscoveredSvid, DiscoveryTarget,
    ModeCommand, ModeDecision, ModeEvent, ModeTarget, Offer, PayloadAnswer, PayloadKind, Query,
    Rating, Reply, SvidCommand, UsbDecision, VendorMessage,
};

// Around tSinkTx, tSrcTransition, tSenderResponse, the limits of a swap and
// tNoResponse.
const DELAYS: [u64; 8] = [0, 1, 16, 26, 41, 200, 800, 5_000];
/// Raw frames of at most one chunk.
const MAX_FRAME: usize = 30;
/// The one SVID of the partner and of the plug.
const SVID: u16 = 0x1234;
const OFFERED: &[SvidModes] = &[SvidModes {
    svid: SVID,
    vdos: &[1, 2],
}];
/// Every payload of either side is the beginning of this one.
static PATTERN: [u8; 260] = {
    let mut pattern = [0; 260];
    let mut i = 0;
    while i < pattern.len() {
        pattern[i] = (i % 251) as u8 + 1;
        i += 1;
    }
    pattern
};
const CHUNK: usize = 26;

/// First input byte.
struct Setup(u8);

impl Setup {
    fn attached_as(&self) -> PowerRole {
        if self.0 & 1 != 0 {
            PowerRole::Source
        } else {
            PowerRole::Sink
        }
    }
    fn fast_swap(&self) -> bool {
        self.0 & 2 != 0
    }
    fn marked(&self) -> bool {
        self.0 & 4 != 0
    }
    fn supply_ms(&self) -> u64 {
        if self.0 & 8 != 0 { 10 } else { 0 }
    }
    fn power_swap(&self) -> SwapDecision {
        match self.0 >> 4 & 3 {
            0 | 1 => SwapDecision::Accept,
            2 => SwapDecision::Wait,
            _ => SwapDecision::Reject,
        }
    }
    /// The application changes a payload while the engine sends it, against the
    /// rules.
    fn fickle(&self) -> bool {
        self.0 >> 4 & 3 == 1
    }
    fn data_swap(&self) -> bool {
        self.0 & 0x40 == 0
    }
    fn modes(&self) -> bool {
        self.0 & 0x80 == 0
    }
}

/// What the partner says next, if it behaves.
#[derive(Clone, Copy)]
enum Next {
    /// With the first object or the extended header.
    Answer(Sop, MessageType, u32),
    /// PS_RDY, after exchanging Rp and Rd if this is a power role swap.
    Ready { swaps: bool },
}

struct Port {
    setup: Setup,
    offer: Offer,
    rx: RefCell<VecDeque<(Sop, Vec<u8>)>>,
    signal: Cell<bool>,
    /// When it came, and how many frames were there before.
    old: Cell<(Instant, usize)>,
    command: Cell<Option<u8>>,
    lose_goodcrc: Cell<bool>,
    tx_id: Cell<u8>,
    /// MessageIDs of the well-behaved partner and plug.
    rx_id: [Cell<u8>; 2],
    next: Cell<Option<Next>>,
    /// What the partner has asked for last.
    wants: Cell<Option<C>>,
    partner: Cell<PowerRole>,
    /// What this port's PHY presents and puts into its GoodCRC.
    roles: Cell<Roles>,
    /// The role that the application was told, until a swap begins.
    role: Cell<Option<PowerRole>>,
    before: Cell<Option<PowerRole>>,
    fast: Cell<bool>,
    ready: Cell<bool>,
    watch: Cell<bool>,
    vbus: Cell<bool>,
    vconn: Cell<bool>,
    /// VCONN will not come up the next time.
    vconn_fails: Cell<bool>,
    active: RefCell<Vec<AltMode>>,
    known: Cell<Option<DiscoveredSvid>>,
    resetting: Cell<bool>,
    /// The chunk that was sent last: where to, its type, its number and the
    /// size of the block.
    chunk: Cell<Option<(Sop, X, usize, usize)>>,
    /// The near or far plug has got a payload and has not answered.
    owes: Cell<Option<ModeTarget>>,
    calls: Cell<usize>,
}

fn message_type(kind: PayloadKind) -> X {
    match kind {
        PayloadKind::SecurityRequest => X::SecurityRequest,
        PayloadKind::SecurityResponse => X::SecurityResponse,
        PayloadKind::FirmwareUpdateRequest => X::FirmwareUpdateRequest,
        PayloadKind::FirmwareUpdateResponse => X::FirmwareUpdateResponse,
        PayloadKind::Vendor => X::VendorDefinedExtended,
    }
}

/// One, two or three chunks, or all ten.
fn payload_len(kind: X) -> usize {
    match kind {
        X::SecurityRequest => 60,
        X::SecurityResponse => 260,
        X::FirmwareUpdateRequest => 4,
        X::FirmwareUpdateResponse => 27,
        _ => 52,
    }
}

fn payload_command(code: u8) -> (ModeTarget, PayloadKind) {
    let response = code & 0x40 != 0;
    let target = match (code & 0x20 != 0, response) {
        (false, _) => ModeTarget::Partner,
        (true, false) => ModeTarget::Cable(CablePlug::Near),
        (true, true) => ModeTarget::Cable(CablePlug::Far),
    };
    let response = response && target == ModeTarget::Partner;
    let kind = match (code & 0xf, response) {
        (13, false) => PayloadKind::SecurityRequest,
        (13, true) => PayloadKind::SecurityResponse,
        (14, false) => PayloadKind::FirmwareUpdateRequest,
        (14, true) => PayloadKind::FirmwareUpdateResponse,
        _ => PayloadKind::Vendor,
    };
    (target, kind)
}

fn other(role: PowerRole) -> PowerRole {
    match role {
        PowerRole::Source => PowerRole::Sink,
        PowerRole::Sink => PowerRole::Source,
    }
}

impl Port {
    fn reset(&self) {
        self.rx.borrow_mut().clear();
        self.old.set((Instant::MIN, 0));
        self.signal.set(false);
        self.tx_id.set(0);
        for id in &self.rx_id {
            id.set(0);
        }
        self.next.set(None);
        self.wants.set(None);
    }

    /// The PHY reports a signal once, stops watching and keeps what came before.
    fn signaled(&self) -> bool {
        let signaled = self.signal.take();
        if signaled {
            self.watch.set(false);
            self.old.set((Instant::now(), self.rx.borrow().len()));
        }
        signaled
    }

    /// A frame from the partner, or from the plug on SOP′.
    fn frame(&self, sop: Sop, kind: MessageType, words: &[u32]) -> Option<(Sop, Vec<u8>)> {
        let (kind, extended) = match kind {
            MessageType::Control(kind) => (kind.bits(), false),
            MessageType::Data(kind) => (kind.bits(), false),
            MessageType::Extended(kind) => (kind.bits(), true),
        };
        let id = &self.rx_id[usize::from(sop != Sop::Sop)];
        let (power, dfp) = if sop == Sop::Sop {
            let dfp = self.roles.get().data == DataRole::Ufp;
            (self.partner.get() == PowerRole::Source, dfp)
        } else {
            (true, false) // Cable Plug
        };
        let header = u16::from(kind)
            | u16::from(dfp) << 5
            | 2 << 6
            | u16::from(power) << 8
            | u16::from(id.get()) << 9
            | (words.len() as u16) << 12
            | u16::from(extended) << 15;
        id.set((id.get() + 1) % 8);
        let mut bytes = header.to_le_bytes().to_vec();
        bytes.extend(words.iter().flat_map(|word| word.to_le_bytes()));
        Some((sop, bytes))
    }

    fn extended(
        &self,
        sop: Sop,
        kind: X,
        head: ExtendedHeader,
        data: &[u8],
    ) -> Option<(Sop, Vec<u8>)> {
        let mut body = head.0.to_le_bytes().to_vec();
        body.extend(data);
        body.resize(body.len().next_multiple_of(4), 0);
        let (words, _) = body.as_chunks::<4>();
        let words: Vec<u32> = words.iter().map(|w| u32::from_le_bytes(*w)).collect();
        self.frame(sop, MessageType::Extended(kind), &words)
    }

    fn give_chunk(&self, sop: Sop, kind: X, number: u8) -> Option<(Sop, Vec<u8>)> {
        let data = PATTERN[..payload_len(kind)]
            .chunks(CHUNK)
            .nth(usize::from(number))?;
        let head = ExtendedHeader::chunk(number, payload_len(kind) as u16);
        self.extended(sop, kind, head, data)
    }

    /// Ask for the next chunk, give the next one, or answer.
    fn extended_answer(&self, sop: Sop, kind: X, head: ExtendedHeader) -> Option<(Sop, Vec<u8>)> {
        let number = head.chunk_number();
        if head.request_chunk() {
            return self.give_chunk(sop, kind, number);
        }
        if (usize::from(number) + 1) * CHUNK < head.data_size() {
            return self.extended(sop, kind, ExtendedHeader::chunk_request(number + 1), &[]);
        }
        let reply = match kind {
            X::SecurityRequest => X::SecurityResponse,
            X::FirmwareUpdateRequest => X::FirmwareUpdateResponse,
            X::VendorDefinedExtended => X::VendorDefinedExtended,
            X::SecurityResponse | X::FirmwareUpdateResponse => return None,
            _ => return self.frame(sop, MessageType::Control(C::NotSupported), &[]),
        };
        self.give_chunk(sop, reply, 0)
    }

    fn payload(&self, kind: PayloadKind) -> &[u8] {
        let len = payload_len(message_type(kind));
        self.calls.set(self.calls.get() + 1);
        let len = if self.setup.fickle() {
            len * self.calls.get() % 262
        } else {
            len
        };
        PATTERN.get(..len).unwrap_or_default()
    }

    fn received(&self, from: ModeTarget, kind: PayloadKind, data: &[u8]) -> PayloadAnswer {
        assert!(data.len() <= PATTERN.len());
        if from != ModeTarget::Partner {
            assert!(self.vconn.get());
            assert_eq!(self.owes.take(), Some(from), "nobody asked the plug");
        }
        match (data.len() + kind as usize) % 3 {
            0 => PayloadAnswer::NotSupported,
            1 => PayloadAnswer::Received,
            _ => PayloadAnswer::Reply,
        }
    }

    fn payload_sent(&self, target: ModeTarget, kind: PayloadKind) {
        let sop = match target {
            ModeTarget::Partner => Sop::Sop,
            ModeTarget::Cable(CablePlug::Near) => Sop::SopPrime,
            ModeTarget::Cable(CablePlug::Far) => Sop::SopDoublePrime,
        };
        let (to, message, number, size) = self.chunk.get().expect("nothing was sent");
        assert_eq!((to, message), (sop, message_type(kind)));
        assert!(
            (number + 1) * CHUNK >= size,
            "chunk {number} of {size} bytes"
        );
        if target != ModeTarget::Partner {
            self.owes.set(Some(target));
        }
    }

    fn control(&self, kind: C) -> Option<(Sop, Vec<u8>)> {
        self.frame(Sop::Sop, MessageType::Control(kind), &[])
    }

    fn data(&self, kind: D, words: &[u32]) -> Option<(Sop, Vec<u8>)> {
        self.frame(Sop::Sop, MessageType::Data(kind), words)
    }

    /// A correct answer to the last message, or else a correct first message.
    fn partner(&self, choice: u8) -> Option<(Sop, Vec<u8>)> {
        // 5 V and 9 V at 3 A with Dual-Role Power, USB and Dual-Role Data.
        const OFFER: [u32; 2] = [0x2601_912c, 0x0002_d12c];
        const FIRST: u32 = 0x2601_912c;
        let request = || self.data(D::Request, &[1 << 28 | 100 << 10 | 100]);
        let soft_reset = |sop: Sop| {
            self.rx_id[usize::from(sop != Sop::Sop)].set(0);
            self.frame(sop, MessageType::Control(C::Accept), &[])
        };
        match self.next.take() {
            Some(Next::Ready { swaps }) => {
                if swaps {
                    self.partner.set(other(self.partner.get()));
                }
                self.control(C::PsRdy)
            }
            Some(Next::Answer(sop, MessageType::Data(D::VendorDefined), word)) => {
                let vdm = VdmHeader(word);
                if !vdm.is_structured() || vdm.command_type() != CommandType::Req {
                    return None;
                }
                let kind = MessageType::Data(D::VendorDefined);
                let answer = if choice & 0xc0 == 0xc0 {
                    CommandType::Nak
                } else {
                    CommandType::Ack
                };
                let ack = vdm.answer(vdm.version(), answer).0;
                match vdm.command() {
                    _ if answer == CommandType::Nak => self.frame(sop, kind, &[ack]),
                    Vdm::DiscoverIdentity if sop == Sop::Sop => {
                        // Modal peripheral and host, with USB4.
                        let ufp = 0b011 << 29 | 1 << 27 | 0b100 << 3 | 3;
                        let dfp = 0b011 << 29 | 0b111 << 24;
                        let id = 0xd500_1234;
                        self.frame(sop, kind, &[ack, id, 0, 1, ufp, 0, dfp])
                    }
                    // A modal active cable with SOP″ and USB4.
                    Vdm::DiscoverIdentity => {
                        let words = [ack, 0x2400_1234, 0, 1, 0x3208_2643, 0x0000_0300];
                        self.frame(sop, kind, &words)
                    }
                    Vdm::DiscoverSvids => self.frame(sop, kind, &[ack, u32::from(SVID) << 16]),
                    Vdm::DiscoverModes => self.frame(sop, kind, &[ack, 1, 2]),
                    Vdm::Attention => None,
                    _ => self.frame(sop, kind, &[ack]),
                }
            }
            Some(Next::Answer(sop, MessageType::Control(C::SoftReset), _)) => soft_reset(sop),
            Some(Next::Answer(sop, MessageType::Data(D::EnterUsb), _)) => {
                self.frame(sop, MessageType::Control(C::Accept), &[])
            }
            Some(Next::Answer(Sop::Sop, MessageType::Data(D::SourceCapabilities), _)) => request(),
            Some(Next::Answer(Sop::Sop, MessageType::Data(D::Request), _)) => {
                self.next.set(Some(Next::Ready { swaps: false }));
                self.control(C::Accept)
            }
            Some(Next::Answer(Sop::Sop, MessageType::Control(kind), _)) => match kind {
                C::GetSourceCap => self.data(D::SourceCapabilities, &OFFER),
                C::GetSinkCap => {
                    let current = u32::from(choice & 3) << 23;
                    self.data(D::SinkCapabilities, &[FIRST | current])
                }
                C::PrSwap | C::FrSwap => {
                    if self.partner.get() == PowerRole::Source {
                        self.next.set(Some(Next::Ready { swaps: true }));
                    }
                    self.control(C::Accept)
                }
                C::VconnSwap => {
                    if self.vconn.get() {
                        self.next.set(Some(Next::Ready { swaps: false }));
                    }
                    self.control(C::Accept)
                }
                C::DataReset => {
                    self.wants.set(Some(C::DataReset));
                    self.data_reset_goes_on();
                    self.control(C::Accept)
                }
                C::DrSwap => self.control(C::Accept),
                C::Accept => match self.wants.take()? {
                    // This port says PS_RDY first if it is the old source.
                    C::PrSwap | C::FrSwap if self.partner.get() == PowerRole::Source => {
                        self.partner.set(PowerRole::Sink);
                        self.control(C::PsRdy)
                    }
                    C::VconnSwap if self.vconn.get() => self.control(C::PsRdy),
                    C::DataReset => {
                        self.data_reset_goes_on();
                        None
                    }
                    _ => None,
                },
                C::PsRdy if self.partner.get() == self.roles.get().power => {
                    self.partner.set(other(self.partner.get()));
                    self.control(C::PsRdy)
                }
                _ => self.control(C::NotSupported),
            },
            Some(Next::Answer(sop, MessageType::Extended(kind), head)) if choice & 0xc0 != 0xc0 => {
                self.extended_answer(sop, kind, ExtendedHeader(head as u16))
            }
            Some(Next::Answer(Sop::Sop, ..)) => self.control(C::NotSupported),
            Some(Next::Answer(..)) => None,
            None => self.start(choice, &OFFER),
        }
    }

    /// Whoever does not have to act waits for the other side.
    fn data_reset_goes_on(&self) {
        let ufp = self.roles.get().data == DataRole::Ufp;
        // PS_RDY from the UFP that gave up VCONN, or the end from the DFP.
        let done = MessageType::Control(C::DataResetComplete);
        self.next.set(match (ufp, self.vconn.get()) {
            (false, false) => Some(Next::Ready { swaps: false }),
            (true, _) => Some(Next::Answer(Sop::Sop, done, 0)),
            _ => None,
        });
    }

    fn start(&self, choice: u8, offer: &[u32]) -> Option<(Sop, Vec<u8>)> {
        let ask = |kind: C| {
            self.wants.set(Some(kind));
            self.control(kind)
        };
        let vdm = |command: Vdm, position: u8, more: &[u32]| {
            let sid = match command {
                Vdm::DiscoverIdentity | Vdm::DiscoverSvids => 0xff00,
                _ => SVID,
            };
            let header = VdmHeader::structured(sid, SvdmVersion::V2_1, CommandType::Req, command);
            let words = [&[header.at_position(position).0], more].concat();
            self.data(D::VendorDefined, &words)
        };
        let position = 1 + (choice >> 4 & 1);
        match choice & 0xf {
            0 if self.partner.get() == PowerRole::Source => self.data(D::SourceCapabilities, offer),
            0 => self.data(D::Request, &[1 << 28 | 100 << 10 | 100]),
            1 => ask(C::PrSwap),
            2 => ask(C::DrSwap),
            3 => ask(C::VconnSwap),
            4 => ask(C::DataReset),
            5 => {
                self.rx_id[0].set(0);
                self.control(C::SoftReset)
            }
            6 => ask(C::FrSwap),
            7 => vdm(Vdm::DiscoverIdentity, 0, &[]),
            8 => vdm(Vdm::DiscoverModes, 0, &[]),
            9 => vdm(Vdm::EnterMode, position, &[]),
            10 => vdm(Vdm::ExitMode, position, &[]),
            11 => vdm(Vdm::Attention, position, &[7]),
            12 => vdm(Vdm::SvidSpecific(16), position, &[8]),
            13 => {
                let mode = [UsbMode::Usb2, UsbMode::Usb3, UsbMode::Usb4];
                let mode = mode[usize::from(choice >> 4) % mode.len()];
                self.data(D::EnterUsb, &[EnterUsb::host(mode).raw()])
            }
            14 if choice & 0x20 != 0 => {
                let kinds = [
                    X::SecurityRequest,
                    X::SecurityResponse,
                    X::FirmwareUpdateRequest,
                    X::VendorDefinedExtended,
                ];
                self.give_chunk(Sop::Sop, kinds[usize::from(choice >> 6)], 0)
            }
            14 => self.control(C::GetSourceCap),
            _ => self.control(C::GetSinkCap),
        }
    }

    fn told(&self, half: PowerRole) {
        assert_eq!(self.role.get(), Some(half), "event of the other role");
    }

    /// During a swap, commands of the old role are refused, and it may hear what the
    /// swap has cut short.
    fn told_late(&self, half: PowerRole) {
        let role = self.role.get().or(self.before.get());
        assert_eq!(role, Some(half), "event of the other role");
    }

    fn mode_event(&self, event: ModeEvent) {
        let mut active = self.active.borrow_mut();
        match event {
            ModeEvent::Entered(mode) => {
                assert!(!active.contains(&mode), "entered twice");
                active.push(mode);
            }
            // Also after a failed entry: the partner may have entered.
            ModeEvent::Exited(mode) => active.retain(|m| *m != mode),
            ModeEvent::Failed(mode, _) => assert!(!active.contains(&mode)),
            ModeEvent::Attention(mode, _)
            | ModeEvent::AttentionSent(mode)
            | ModeEvent::Answer(mode, ..) => assert!(active.contains(&mode)),
            ModeEvent::VendorMessage(target, message) => {
                let known = |m: &AltMode| m.target == target && m.svid == message.svid();
                assert!(active.iter().any(known));
            }
            ModeEvent::VendorMessageSent(_) => {}
        }
    }

    fn data_reset(&self, step: DataReset) {
        let done = step == DataReset::Done;
        assert_eq!(self.resetting.replace(!done), done);
        assert!(
            self.active.borrow().is_empty(),
            "a Data Reset ends all modes"
        );
    }

    fn enter(&self) -> ModeDecision {
        if self.setup.modes() {
            ModeDecision::Entered
        } else {
            ModeDecision::Busy
        }
    }

    fn usb(&self) -> UsbDecision {
        if self.setup.modes() {
            UsbDecision::Accept
        } else {
            UsbDecision::Wait
        }
    }

    fn identity(&self) -> PortIdentity {
        let kinds = ModeKinds {
            other: true,
            ..ModeKinds::NONE
        };
        let usb = UsbData::Usb4 {
            speed: Usb4Speed::Gen3,
            usb3: None,
        };
        PortIdentity {
            ufp: Some(UfpProduct::Hub(usb)),
            ufp_modes: UfpModes {
                kinds,
                no_vbus: false,
                vconn: None,
            },
            dfp_modes: kinds,
            ..PortIdentity::dfp(DfpProduct::Hub(usb), ConnectorType::Receptacle, 0x0100)
        }
    }

    fn mode_command(&self, code: u8) -> Option<ModeCommand> {
        let partner = AltMode {
            target: ModeTarget::Partner,
            svid: SVID,
            position: 1 + (code >> 5 & 1),
        };
        let mode = self.active.borrow().first().copied().unwrap_or(partner);
        Some(match code & 0xf {
            0 => ModeCommand::Enter(self.known.get()?.enter(partner.position)),
            1 => ModeCommand::Exit(mode),
            2 => ModeCommand::ExitAll(mode.target),
            3 => ModeCommand::Attention(mode, Some(5)),
            4 => ModeCommand::Svid(SvidCommand::new(mode, 16, &[6]).unwrap()),
            _ => {
                let message = VendorMessage::new(mode.svid, 7, &[8]).unwrap();
                ModeCommand::Vendor(mode.target, message)
            }
        })
    }

    /// The next command of this half. It is only asked while it has the role.
    async fn next_command<T>(&self, half: PowerRole, decode: impl Fn(u8) -> Option<T>) -> T {
        poll_fn(|_| {
            let role = self.role.get().or(self.before.get());
            assert_eq!(role, Some(half), "command of the other role");
            let command = self.command.take().and_then(&decode);
            command.map_or(Poll::Pending, Poll::Ready)
        })
        .await
    }
}

/// Bits 0 to 3 of a command. The others are about modes: see
/// [`Port::mode_command`].
fn usb_command(code: u8) -> (ModeTarget, EnterUsb) {
    let target = if code & 0x20 != 0 {
        ModeTarget::Cable(CablePlug::Near)
    } else {
        ModeTarget::Partner
    };
    (target, EnterUsb::host(UsbMode::Usb4))
}

fn whom(code: u8) -> DiscoveryTarget {
    if code & 0x20 != 0 {
        DiscoveryTarget::Cable
    } else {
        DiscoveryTarget::Partner
    }
}

impl Phy for &Port {
    type Error = ();
    const VCONN_SWAP: bool = true;
    const SOP_DOUBLE_PRIME: bool = true;
    const DATA_ROLE_SWAP: bool = true;

    async fn set_roles(&mut self, roles: Roles) -> Result<(), ()> {
        assert_eq!(roles.power, self.roles.get().power, "not a power role swap");
        self.roles.set(roles);
        Ok(())
    }

    async fn transmit_cable_reset(&mut self) -> Result<(), TxError<()>> {
        assert!(self.vconn.get(), "SOP′ without VCONN");
        self.rx_id[1].set(0);
        Ok(())
    }

    async fn set_vconn(&mut self, on: bool) -> Result<(), TxError<()>> {
        if self.signaled() {
            return Err(TxError::FastRoleSwap);
        }
        if on && self.vconn_fails.take() {
            return Err(TxError::Discarded);
        }
        self.vconn.set(on);
        Ok(())
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        let (sop, frame) = poll_fn(|_| {
            if self.signaled() {
                return Poll::Ready(Err(RxError::FastRoleSwap));
            }
            let next = self.rx.borrow_mut().pop_front();
            next.map_or(Poll::Pending, |frame| Poll::Ready(Ok(frame)))
        })
        .await?;
        if frame.is_empty() {
            self.reset();
            return Err(RxError::HardReset);
        }
        // Soft_Reset restarts the count for its Accept (§7.32.1.2).
        if let Ok(message) = Message::parse(&frame)
            && sop == Sop::Sop
            && message.message_type() == MessageType::Control(C::SoftReset)
        {
            self.wants.set(None);
        }
        buf[..frame.len()].copy_from_slice(&frame);
        let (signal, old) = self.old.get();
        self.old.set((signal, old.saturating_sub(1)));
        Ok(Received {
            sop,
            len: frame.len(),
            acknowledged_at: if old > 0 { signal } else { Instant::now() },
        })
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        _: TxMode,
    ) -> Result<Instant, TxError<()>> {
        let message = Message::parse(frame).unwrap();
        let kind = message.message_type();
        let id = message.header.message_id();
        let before = self.tx_id.get();
        if sop == Sop::Sop {
            let roles = self.roles.get();
            assert_eq!(message.header.power_role(), roles.power);
            assert_eq!(message.header.data_role(), roles.data);
            // Only a Fast Role Swap separates Rp from VBUS.
            let source = roles.power == PowerRole::Source;
            assert!(self.fast.get() || self.vbus.get() == source, "Rp and VBUS");
            // Both Soft_Reset and the Accept that answers one restart the count.
            if kind == MessageType::Control(C::SoftReset)
                || (kind == MessageType::Control(C::Accept) && id == 0)
            {
                self.tx_id.set(0);
            }
            assert_eq!(id, self.tx_id.get());
            self.tx_id.set((id + 1) % 8);
        } else {
            assert!(self.vconn.get(), "SOP′ without VCONN");
        }
        if self.signaled() {
            // The partner may have got it or not. The next message must be new to it.
            if sop == Sop::Sop && kind == MessageType::Control(C::SoftReset) {
                self.tx_id.set(before.max(1));
            }
            return Err(TxError::FastRoleSwap);
        }
        let mut word = 0;
        if let Body::Extended { header, payload } = message.body
            && let MessageType::Extended(message) = kind
        {
            assert!(header.chunked());
            word = u32::from(header.0);
            let number = usize::from(header.chunk_number());
            if !header.request_chunk() {
                let size = header.data_size();
                self.chunk.set(Some((sop, message, number, size)));
                let security = matches!(message, X::SecurityRequest | X::SecurityResponse);
                assert!(!security || sop != Sop::SopDoublePrime, "Table 7.5");
                if security {
                    let data = PATTERN[..size].chunks(CHUNK).nth(number).unwrap();
                    assert_eq!(&payload[..data.len()], data);
                }
            }
        }
        if self.lose_goodcrc.take() {
            return Err(TxError::NoGoodCrc);
        }
        if let MessageType::Data(_) = kind {
            word = message.objects()[0];
        }
        self.next.set(Some(Next::Answer(sop, kind, word)));
        Ok(Instant::now())
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        if self.signaled() {
            return Err(TxError::FastRoleSwap);
        }
        self.reset();
        Ok(())
    }
}

impl SinkPhy for &Port {
    const FAST_ROLE_SWAP: bool = true;

    async fn sink_tx_ok(&mut self) -> Result<bool, ()> {
        Ok(true)
    }

    async fn wait_for_vbus(&mut self, _: bool) -> Result<(), ()> {
        Ok(())
    }

    async fn watch_fast_role_swap(&mut self, on: bool) -> Result<(), ()> {
        assert!(!on || self.roles.get().power == PowerRole::Sink);
        self.watch.set(on);
        self.signal.set(false);
        Ok(())
    }
}

impl SourcePhy for &Port {
    async fn set_rp(&mut self, rp: Rp) -> Result<(), ()> {
        assert_eq!(self.roles.get().power, PowerRole::Source);
        if rp == Rp::TypeC {
            self.signal.set(false);
        }
        Ok(())
    }
}

impl DualRolePhy for &Port {
    const FAST_ROLE_SWAP_SIGNAL: bool = true;

    async fn set_power_role(&mut self, roles: Roles) -> Result<(), ()> {
        // Before the first event it is the role at attach.
        assert!(self.role.get().is_none(), "roles change outside of a swap");
        self.roles.set(roles);
        Ok(())
    }

    async fn signal_fast_role_swap(&mut self) -> Result<Instant, ()> {
        assert!(self.setup.fast_swap() && self.fast.get());
        assert_eq!(self.roles.get().power, PowerRole::Source);
        self.signal.set(false);
        Ok(Instant::now())
    }
}

impl pd_source::Supply for &Port {
    type Error = ();

    async fn vbus_on(&mut self) -> Result<(), ()> {
        assert!(!self.vbus.replace(true));
        let source = self.roles.get().power == PowerRole::Source;
        assert!(source || self.fast.get(), "VBUS from a sink");
        Timer::after_millis(self.setup.supply_ms()).await;
        Ok(())
    }

    async fn vbus_off(&mut self) -> Result<(), ()> {
        // A Hard Reset can interrupt a swap that has switched it off already.
        self.vbus.set(false);
        Timer::after_millis(self.setup.supply_ms()).await;
        Ok(())
    }

    async fn transition(&mut self, _: &pd_source::Request) -> Result<(), ()> {
        assert!(self.vbus.get());
        Timer::after_millis(self.setup.supply_ms()).await;
        Ok(())
    }
}

impl pd_drp::Supply for &Port {
    async fn release(&mut self) -> Result<(), ()> {
        assert!(self.fast.get());
        self.vbus.set(false);
        Timer::after_millis(self.setup.supply_ms()).await;
        Ok(())
    }
}

/// What both halves answer in the same way.
macro_rules! common {
    () => {
        fn identity(&self) -> Option<PortIdentity> {
            Some(Port::identity(self))
        }

        fn modes(&self) -> &[SvidModes<'_>] {
            OFFERED
        }

        async fn enter_mode(&mut self, _: AltMode, _: Option<u32>) -> ModeDecision {
            self.enter()
        }

        fn enter_usb(&mut self, _: EnterUsb) -> UsbDecision {
            self.usb()
        }

        fn supports_data_reset(&self) -> bool {
            true
        }

        fn payload(&self, _: ModeTarget, kind: PayloadKind) -> &[u8] {
            Port::payload(self, kind)
        }

        fn payload_received(
            &mut self,
            from: ModeTarget,
            kind: PayloadKind,
            data: &[u8],
        ) -> PayloadAnswer {
            Port::received(self, from, kind, data)
        }

        fn accept_data_role_swap(&mut self, _: DataRole) -> bool {
            // Then it is an error (§7.12.1). A mode of the cable comes later.
            let partner = |mode: &AltMode| mode.target == ModeTarget::Partner;
            assert!(!self.active.borrow().iter().any(partner));
            self.setup.data_swap()
        }
    };
}

impl pd_source::Policy for &Port {
    common!();

    fn offer(&mut self) -> Offer {
        self.offer
    }

    fn event(&mut self, event: pd_source::Event) {
        use pd_source::Event as E;
        if let E::InvalidCommand | E::VconnSource(false) | E::DataRole(_) = event {
            return self.told_late(PowerRole::Source);
        }
        self.told(PowerRole::Source);
        match event {
            E::Mode(event) => self.mode_event(event),
            E::DataReset(step) => self.data_reset(step),
            E::PayloadSent(target, kind) => self.payload_sent(target, kind),
            E::Reply(Reply::Svids(page)) => self.known.set(page.iter().next()),
            E::HardReset => {
                self.reset();
                self.resetting.set(false);
            }
            _ => {}
        }
    }

    async fn command(&mut self) -> pd_source::Command {
        use pd_source::Command as Cmd;
        self.next_command(PowerRole::Source, |code| {
            if code & 0x10 != 0 {
                return self.mode_command(code).map(Cmd::Mode);
            }
            Some(match code & 0xf {
                0 => Cmd::SwapPowerRole,
                1 => Cmd::FastRoleSwap,
                2 => Cmd::SwapDataRole,
                3 => Cmd::SwapVconn,
                4 => Cmd::ResetData,
                5 => Cmd::Query(match whom(code) {
                    DiscoveryTarget::Partner => Query::Identity,
                    DiscoveryTarget::Cable => Query::CableIdentity,
                }),
                6 => Cmd::Query(Query::Svids(whom(code))),
                7 => Cmd::Query(Query::Modes(self.known.get()?)),
                8 => {
                    let (target, usb) = usb_command(code);
                    Cmd::EnterUsb(target, usb)
                }
                9 => Cmd::UpdateOffer,
                10 => Cmd::Query(Query::SourceCapabilities),
                11 => Cmd::Query(Query::SinkCapabilities),
                13.. => {
                    let (target, kind) = payload_command(code);
                    Cmd::SendPayload(target, kind)
                }
                _ => Cmd::HardReset,
            })
        })
        .await
    }
}

impl pd_sink::Policy for &Port {
    common!();

    fn select(&mut self, source: &pd_sink::Capabilities) -> Option<pd_sink::Request> {
        let (position, _) = source.offers().last()?;
        source
            .request_up_to(position, Mv(20_000), Ma(1_000), false)
            .or_else(|| {
                source.request_up_to(ObjectPosition::from_index(0)?, Mv(5_000), Ma(1_000), false)
            })
    }

    fn accept_vconn_swap(&mut self) -> bool {
        true
    }

    fn event(&mut self, event: pd_sink::Event) {
        use pd_sink::Event as E;
        if let E::InvalidCommand | E::VconnSource(false) | E::DataRole(_) = event {
            return self.told_late(PowerRole::Sink);
        }
        self.told(PowerRole::Sink);
        match event {
            E::Mode(event) => self.mode_event(event),
            E::DataReset(step) => self.data_reset(step),
            E::PayloadSent(target, kind) => self.payload_sent(target, kind),
            E::Svids(page) => self.known.set(page.iter().next()),
            E::HardReset => {
                self.reset();
                self.resetting.set(false);
            }
            _ => {}
        }
    }

    async fn command(&mut self) -> pd_sink::Command {
        use pd_sink::Command as Cmd;
        self.next_command(PowerRole::Sink, |code| {
            if code & 0x10 != 0 {
                return self.mode_command(code).map(Cmd::Mode);
            }
            Some(match code & 0xf {
                0 | 1 => Cmd::SwapPowerRole,
                2 => Cmd::SwapDataRole,
                3 => Cmd::SwapVconn,
                4 => Cmd::ResetData,
                5 => match whom(code) {
                    DiscoveryTarget::Partner => Cmd::DiscoverIdentity,
                    DiscoveryTarget::Cable => Cmd::DiscoverCable,
                },
                6 => Cmd::DiscoverSvids(whom(code)),
                7 => Cmd::DiscoverModes(self.known.get()?),
                8 => {
                    let (target, usb) = usb_command(code);
                    Cmd::EnterUsb(target, usb)
                }
                9 => Cmd::GetSourceCapabilities,
                10 => Cmd::GetSinkCapabilities,
                11 => Cmd::GetEprSinkCapabilities,
                13.. => {
                    let (target, kind) = payload_command(code);
                    Cmd::SendPayload(target, kind)
                }
                _ => Cmd::HardReset,
            })
        })
        .await
    }
}

impl pd_drp::Policy for &Port {
    fn power_event(&mut self, event: PowerEvent) {
        let power = self.roles.get().power;
        match event {
            PowerEvent::Role(role) | PowerEvent::SwapAborted(role) => {
                assert_eq!(role, power, "not the role on CC");
                assert_eq!(self.role.replace(Some(role)), None);
                if let Some(before) = self.before.take()
                    && event == PowerEvent::Role(role)
                {
                    assert_ne!(role, before, "a swap without effect");
                    assert_eq!(self.vbus.get(), role == PowerRole::Source);
                }
                self.fast.set(false);
                self.partner.set(other(role));
            }
            PowerEvent::Swapping | PowerEvent::FastSwapping => {
                assert_eq!(self.role.take(), Some(power));
                self.before.set(Some(power));
                let fast = event == PowerEvent::FastSwapping;
                // A sink only takes over if it was ready, which this uses up.
                let ready = self.ready.replace(false);
                assert_eq!(ready, fast && power == PowerRole::Sink);
                self.fast.set(fast);
            }
            PowerEvent::FastSwapReady(ready) => {
                self.told(PowerRole::Sink);
                assert_ne!(self.ready.replace(ready), ready, "told twice");
                assert_eq!(self.watch.get(), ready);
            }
        }
    }

    fn accept_power_role_swap(&mut self, role: PowerRole) -> SwapDecision {
        self.told(other(role));
        self.setup.power_swap()
    }

    fn accept_fast_role_swap(&mut self, current: FrsCurrent) -> bool {
        assert_ne!(current, FrsCurrent::NotSupported);
        self.told(PowerRole::Sink);
        self.setup.fast_swap()
    }
}

fuzz_target!(|input: &[u8]| {
    let Some((&setup, mut bytes)) = input.split_first() else {
        return;
    };
    let setup = Setup(setup);
    let frs = if setup.fast_swap() {
        FrsCurrent::Current1A5
    } else {
        FrsCurrent::NotSupported
    };
    let first = SinkFixed::new(Mv(5_000), Ma(3_000))
        .with_dual_role_power(true)
        .with_dual_role_data(true)
        .with_usb_communications_capable(true)
        .with_frs_current(frs);
    let config = Config {
        sink: pd_sink::Config {
            spr: &[SinkPdo::Fixed(first)],
            epr: &[],
            extended: SinkCapsExtended {
                spr_pdp_w: [1, 15, 15],
                ..Default::default()
            },
            no_usb_suspend: false,
        },
        source: pd_source::Config {
            maximum_pdp: Mw(60_000),
            guaranteed_pdp: Mw(60_000),
            dynamic_power: false,
            epr: false,
            cable: if setup.marked() {
                CableConnection::Marked
            } else {
                CableConnection::Unmarked
            },
            usb_communications: true,
            dual_role_data: true,
            dual_role_power: true,
            usb_suspend: false,
            extended: LocalSourceCaps::default(),
        },
    };
    let rating = Rating {
        maximum: Mw(60_000),
        guaranteed: Mw(60_000),
        present: Mw(60_000),
        avs: false,
        pps: false,
        epr: false,
    };
    let clock = MockDriver::get();
    clock.reset();
    let attached_as = setup.attached_as();
    let port = Port {
        setup,
        offer: Offer::standard(rating).unwrap(),
        rx: RefCell::default(),
        signal: Cell::new(false),
        old: Cell::new((Instant::MIN, 0)),
        command: Cell::new(None),
        lose_goodcrc: Cell::new(false),
        tx_id: Cell::new(0),
        rx_id: Default::default(),
        next: Cell::new(None),
        wants: Cell::new(None),
        partner: Cell::new(other(attached_as)),
        roles: Cell::new(Roles::SINK),
        role: Cell::new(None),
        before: Cell::new(None),
        fast: Cell::new(false),
        ready: Cell::new(false),
        watch: Cell::new(false),
        vbus: Cell::new(false),
        vconn: Cell::new(false),
        vconn_fails: Cell::new(false),
        active: RefCell::default(),
        known: Cell::new(None),
        resetting: Cell::new(false),
        chunk: Cell::new(None),
        owes: Cell::new(None),
        calls: Cell::new(0),
    };
    let (mut phy, mut supply, mut policy) = (&port, &port, &port);
    let mut engine = std::pin::pin!(run(&mut phy, &mut supply, &mut policy, config, attached_as));
    let mut cx = Context::from_waker(Waker::noop());
    let mut poll = || {
        // Embassy timers yield once even when they are overdue. Follow the
        // engine through a chain of them.
        for _ in 0..8 {
            match engine.as_mut().poll(&mut cx) {
                Poll::Pending => {}
                Poll::Ready(Err(
                    Error::SwapFailed
                    | Error::SupplyTimeout
                    | Error::Sink(
                        pd_sink::Error::DataRoleConflict
                        | pd_sink::Error::DataResetFailed
                        | pd_sink::Error::NoResponse,
                    )
                    | Error::Source(
                        pd_source::Error::DataRoleConflict
                        | pd_source::Error::DataResetFailed
                        | pd_source::Error::NoResponse
                        | pd_source::Error::SupplyTimeout,
                    ),
                )) => return false,
                Poll::Ready(result) => panic!("unexpected engine exit: {result:?}"),
            }
        }
        true
    };
    assert!(poll());

    while let Some((&step, rest)) = bytes.split_first() {
        bytes = rest;
        clock.advance(Duration::from_millis(DELAYS[usize::from(step >> 5)]));
        let mut take = |count: usize| {
            let (head, tail) = bytes.split_at_checked(count)?;
            bytes = tail;
            Some(head)
        };
        let received = match usize::from(step & 31) {
            0 => None,
            27 => {
                let source = port.role.get() == Some(PowerRole::Source);
                let by_itself = source && port.setup.fast_swap() && step & 0x20 != 0;
                let signal = port.watch.get() || by_itself;
                port.signal.set(signal);
                port.vconn_fails.set(!signal);
                None
            }
            31 => Some((Sop::Sop, Vec::new())),
            28 => {
                let Some(&[choice]) = take(1) else { break };
                port.partner(choice)
            }
            30 => {
                let Some(&[code]) = take(1) else { break };
                port.command.set(Some(code));
                port.lose_goodcrc.set(code & 0x80 != 0);
                None
            }
            29 => {
                let Some(&[len]) = take(1) else { break };
                let sop = if len & 0x80 != 0 {
                    Sop::SopPrime
                } else {
                    Sop::Sop
                };
                let len = usize::from(len & 0x7f).clamp(HEADER_LEN, MAX_FRAME);
                let Some(frame) = take(len) else { break };
                Some((sop, frame.to_vec()))
            }
            len => {
                let Some(frame) = take(len) else { break };
                Some((Sop::Sop, frame.to_vec()))
            }
        };
        port.rx.borrow_mut().extend(received);
        if !poll() {
            break;
        }
    }
});
