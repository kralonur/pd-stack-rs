//! Fuzz a source: SOP and SOP′ traffic, lost GoodCRCs, local commands, timeout
//! races and recovery. The first byte selects the port (see [`Setup`]). Then
//! each step is a delay index (top 3 bits) and an action (low 5 bits):
//!
//! - 0 only advances time.
//! - 1..=27 is the length of a raw SOP frame that follows.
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
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::pdo::SourcePdo;
use pd_message::status::{LocalSourceCaps, SourceAlert};
use pd_message::units::{Milliamps as Ma, Milliwatts as Mw};
use pd_message::{Body, HEADER_LEN, Message, MessageType};
use pd_phy::{Phy, Received, Rp, RxError, Sop, SourcePhy, TxError, TxMode};
use pd_source::{
    CableConnection, Command, Config, Decision, Error, Event, Mode, Offer, Policy, Query, Rating,
    Request, Supply, run,
};

// Around the deadlines of the engine: tVDMSenderResponse and tSrcTransition,
// tSenderResponse, VCONN and SOP′ intervals, PS_RDY, watchdogs, tNoResponse.
const DELAYS: [u64; 8] = [0, 1, 18, 27, 41, 330, 900, 5_000];
/// Largest time from Accept to PS_RDY in Table 4.7 (tSrcTransReq in EPR Mode).
const LONGEST_TRANSITION_MS: u64 = 760;
/// Raw frames of at most one chunk.
const MAX_FRAME: usize = 30;

/// First input byte.
struct Setup(u8);

impl Setup {
    fn epr(&self) -> bool {
        self.0 & 1 != 0
    }
    fn marked(&self) -> bool {
        self.0 & 2 != 0
    }
    fn transition_ms(&self) -> u64 {
        if self.0 & 4 != 0 { 10 } else { 0 }
    }
    fn decision(&self) -> Decision {
        match self.0 >> 3 & 3 {
            0 | 1 => Decision::Accept,
            2 => Decision::Wait,
            _ => Decision::Reject,
        }
    }
}

struct Port {
    setup: Setup,
    offer: Offer,
    rx: RefCell<VecDeque<(Sop, Vec<u8>)>>,
    command: Cell<Option<Command>>,
    lose_goodcrc: Cell<bool>,
    vconn: Cell<bool>,
    /// VCONN will not come up the next time.
    vconn_fails: Cell<bool>,
    tx_id: [Cell<u8>; 3],
    /// MessageIDs of the well-behaved partner and plug.
    rx_id: [Cell<u8>; 3],
    /// What the partner has not answered yet.
    asked: Cell<Option<(Sop, MessageType)>>,
    /// Objects of the advertisement being sent, and of the last complete one.
    sending: RefCell<Vec<u8>>,
    size: Cell<usize>,
    offered: RefCell<Vec<u32>>,
    vbus: Cell<bool>,
    accepted: Cell<Option<Instant>>,
    moving: Cell<Option<Request>>,
    settled: Cell<bool>,
}

fn index(sop: Sop) -> usize {
    match sop {
        Sop::Sop => 0,
        Sop::SopPrime => 1,
        Sop::SopDoublePrime => 2,
    }
}

impl Port {
    fn reset(&self) {
        self.rx.borrow_mut().clear();
        for id in self.tx_id.iter().chain(&self.rx_id) {
            id.set(0);
        }
        self.asked.set(None);
        self.accepted.set(None);
        self.moving.set(None);
        self.settled.set(false);
    }

    /// A correct answer to the last message, or else a correct first message.
    /// `choice` selects the supply, its current and what to start.
    fn partner(&self, choice: u8) -> Option<(Sop, Vec<u8>)> {
        const VDM: MessageType = MessageType::Data(D::VendorDefined);
        const EPR_SINK: u32 = 1 << 22;
        const EPR_CABLE_ACK: [u32; 5] = [0xff00_a841, 0x1800_1234, 0, 0x5678_0001, 0x000a_2640];
        let frame = |sop: Sop, kind: MessageType, words: &[u32]| {
            let (kind, extended) = match kind {
                MessageType::Control(kind) => (kind.bits(), false),
                MessageType::Data(kind) => (kind.bits(), false),
                MessageType::Extended(kind) => (kind.bits(), true),
            };
            let id = &self.rx_id[index(sop)];
            let plug = u16::from(sop != Sop::Sop) << 8;
            let header = u16::from(kind)
                | 2 << 6
                | plug
                | u16::from(id.get()) << 9
                | (words.len() as u16) << 12
                | u16::from(extended) << 15;
            id.set((id.get() + 1) % 8);
            let mut bytes = header.to_le_bytes().to_vec();
            bytes.extend(words.iter().flat_map(|word| word.to_le_bytes()));
            Some((sop, bytes))
        };
        let control = |kind: C| frame(Sop::Sop, MessageType::Control(kind), &[]);
        let request = |epr: bool| {
            let offered = self.offered.borrow();
            let supplies: Vec<_> = (1..).zip(&*offered).filter(|(_, pdo)| **pdo != 0).collect();
            let &(position, &pdo) = supplies.get(usize::from(choice) % supplies.len().max(1))?;
            let low = choice & 0x80 != 0;
            let detail = match SourcePdo::from_raw(pdo) {
                SourcePdo::Pps(p) => {
                    let voltage = if low {
                        p.min_voltage()
                    } else {
                        p.max_voltage()
                    };
                    ((voltage.0 / 20) << 9) | (p.max_current().0 / 50)
                }
                SourcePdo::SprAvs(_) => ((9_000 / 25) << 9) | (1_000 / 50),
                SourcePdo::EprAvs(_) => ((15_000 / 25) << 9) | (1_000 / 50),
                _ => {
                    let current = if low { 0 } else { pdo & 0x3ff };
                    current << 10 | current
                }
            };
            let rdo = position << 28 | EPR_SINK | detail;
            if epr {
                frame(Sop::Sop, MessageType::Data(D::EprRequest), &[rdo, pdo])
            } else {
                frame(Sop::Sop, MessageType::Data(D::Request), &[rdo])
            }
        };
        let epr_mode = |action: u32, data: u32| {
            let word = action << 24 | data << 16;
            frame(Sop::Sop, MessageType::Data(D::EprMode), &[word])
        };
        match self.asked.take() {
            Some((Sop::Sop, MessageType::Data(D::SourceCapabilities))) => request(false),
            Some((Sop::Sop, MessageType::Extended(X::EprSourceCapabilities))) => {
                let (received, size) = (self.sending.borrow().len(), self.size.get());
                if received < size {
                    let next = (received / 26) as u32;
                    let header = 1 << 15 | next << 11 | 1 << 10;
                    frame(
                        Sop::Sop,
                        MessageType::Extended(X::EprSourceCapabilities),
                        &[header],
                    )
                } else {
                    request(true)
                }
            }
            Some((Sop::Sop, MessageType::Control(kind))) => match kind {
                C::SoftReset => {
                    self.rx_id[0].set(0);
                    control(C::Accept)
                }
                C::VconnSwap => control(C::Accept),
                C::GetSinkCap => {
                    let five = 300 | 100 << 10;
                    frame(Sop::Sop, MessageType::Data(D::SinkCapabilities), &[five])
                }
                C::GetSinkCapExtended => {
                    // 24 bytes. Sink Modes at byte 17 selects PPS and AVS.
                    let modes = u32::from(choice) << 24;
                    let words = [24 | 1 << 15, 0, 0, 1, modes, 0x0064_6464, 0];
                    frame(
                        Sop::Sop,
                        MessageType::Extended(X::SinkCapabilitiesExtended),
                        &words,
                    )
                }
                C::Accept => control(C::PsRdy),
                _ => None,
            },
            Some((sop @ Sop::SopPrime, MessageType::Data(D::VendorDefined))) => {
                frame(sop, VDM, &EPR_CABLE_ACK)
            }
            Some((sop, MessageType::Control(C::SoftReset))) => {
                self.rx_id[index(sop)].set(0);
                frame(sop, MessageType::Control(C::Accept), &[])
            }
            _ => match choice & 7 {
                0 => control(C::GetSourceCap),
                1 => control(C::VconnSwap),
                2 => epr_mode(1, 140),
                3 => request(false),
                4 => {
                    self.rx_id[0].set(0);
                    control(C::SoftReset)
                }
                // EPR_KeepAlive in an Extended_Control message.
                5 => frame(
                    Sop::Sop,
                    MessageType::Extended(X::ExtendedControl),
                    &[1 << 15 | 2 | 3 << 16],
                ),
                6 => epr_mode(5, 0),
                _ => control(C::PsRdy),
            },
        }
    }

    /// Track what the sink was offered, independently of the engine.
    fn note_offer(&self, message: &Message) {
        match (message.message_type(), message.body) {
            (MessageType::Data(D::SourceCapabilities), Body::Data(words)) => {
                *self.offered.borrow_mut() = words.as_slice().to_vec();
            }
            (
                MessageType::Extended(X::EprSourceCapabilities),
                Body::Extended { header, payload },
            ) if !header.request_chunk() => {
                let mut sending = self.sending.borrow_mut();
                self.size.set(header.data_size());
                if header.chunk_number() == 0 {
                    sending.clear();
                }
                // Chunks of 26 bytes split a PDO: collect bytes first.
                sending.extend(payload);
                if sending.len() >= header.data_size() {
                    *self.offered.borrow_mut() = sending
                        .as_chunks::<4>()
                        .0
                        .iter()
                        .map(|word| u32::from_le_bytes(*word))
                        .collect();
                }
            }
            _ => {}
        }
    }
}

impl Phy for &Port {
    type Error = ();
    const VCONN_SWAP: bool = true;
    const SOP_DOUBLE_PRIME: bool = true;

    async fn transmit_cable_reset(&mut self) -> Result<(), TxError<()>> {
        self.tx_id[1].set(0);
        self.tx_id[2].set(0);
        Ok(())
    }

    async fn set_vconn(&mut self, on: bool) -> Result<(), TxError<()>> {
        if on && self.vconn_fails.take() {
            return Err(TxError::Discarded);
        }
        self.vconn.set(on);
        Ok(())
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        let next = |_: &mut Context| match self.rx.borrow_mut().pop_front() {
            Some(frame) => Poll::Ready(frame),
            None => Poll::Pending,
        };
        let (sop, frame) = poll_fn(next).await;
        if frame.is_empty() {
            self.reset();
            return Err(RxError::HardReset);
        }
        buf[..frame.len()].copy_from_slice(&frame);
        Ok(Received {
            sop,
            len: frame.len(),
            acknowledged_at: Instant::now(),
        })
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        mode: TxMode,
    ) -> Result<Instant, TxError<()>> {
        assert_eq!(mode, TxMode::Normal);
        assert!(self.vbus.get(), "message without VBUS");
        let message = Message::parse(frame).unwrap();
        let kind = message.message_type();
        let id = &self.tx_id[index(sop)];
        // Both Soft_Reset and the Accept that answers one restart the count.
        if kind == MessageType::Control(C::SoftReset)
            || (kind == MessageType::Control(C::Accept) && message.header.message_id() == 0)
        {
            id.set(0);
        }
        assert_eq!(message.header.message_id(), id.get());
        id.set((id.get() + 1) % 8);
        if self.lose_goodcrc.take() {
            return Err(TxError::NoGoodCrc);
        }
        self.asked.set(Some((sop, kind)));
        if sop != Sop::Sop {
            assert!(self.vconn.get(), "SOP′ without VCONN");
            return Ok(Instant::now());
        }
        self.note_offer(&message);
        match kind {
            MessageType::Control(C::Accept) => self.accepted.set(Some(Instant::now())),
            // Otherwise it ends a VCONN swap.
            MessageType::Control(C::PsRdy) if self.moving.get().is_some() => {
                let at = self.accepted.take().expect("PS_RDY without Accept");
                let limit = Duration::from_millis(LONGEST_TRANSITION_MS);
                assert!(Instant::now() < at + limit, "late PS_RDY");
                assert!(self.settled.take(), "PS_RDY before the supply settled");
            }
            _ => {}
        }
        Ok(Instant::now())
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        self.reset();
        Ok(())
    }
}

impl SourcePhy for &Port {
    async fn set_rp(&mut self, _: Rp) -> Result<(), ()> {
        Ok(())
    }
}

/// Does the accepted operating point lie within the advertised object?
fn assert_within(request: &Request, offered: &[u32]) {
    let position = request.rdo().0 >> 28;
    assert!(request.mode() == Mode::Epr || position <= 7);
    let word = offered[position as usize - 1];
    assert_eq!(word, request.pdo().raw());
    let (v, i) = (request.voltage(), request.current());
    match SourcePdo::from_raw(word) {
        SourcePdo::Fixed(p) => assert!(v == p.voltage() && i <= p.max_current()),
        SourcePdo::Pps(p) => assert!(
            (p.min_voltage()..=p.max_voltage()).contains(&v)
                && (Ma(1_000)..=p.max_current()).contains(&i)
        ),
        SourcePdo::SprAvs(p) => {
            let limit = p.max_current_15v().max(p.max_current_20v());
            assert!((9_000..=20_000).contains(&v.0) && i <= limit);
        }
        SourcePdo::EprAvs(p) => assert!(
            v <= p.max_voltage()
                && i <= Ma(5_000)
                && u64::from(v.0) * u64::from(i.0) <= u64::from(p.power().0) * 1_000
        ),
        other => panic!("accepted {other:?}"),
    }
}

impl Supply for &Port {
    type Error = ();

    async fn vbus_on(&mut self) -> Result<(), ()> {
        assert!(!self.vbus.replace(true));
        Ok(())
    }

    async fn vbus_off(&mut self) -> Result<(), ()> {
        assert!(self.vbus.replace(false));
        Ok(())
    }

    async fn transition(&mut self, request: &Request) -> Result<(), ()> {
        assert!(self.vbus.get());
        assert_eq!(self.moving.get(), Some(*request));
        Timer::after_millis(self.setup.transition_ms()).await;
        self.settled.set(true);
        Ok(())
    }
}

impl Policy for &Port {
    fn offer(&mut self) -> Offer {
        self.offer
    }

    fn evaluate(&mut self, request: &Request) -> Decision {
        assert_within(request, &self.offered.borrow());
        self.setup.decision()
    }

    fn event(&mut self, event: Event) {
        match event {
            Event::Transition(request) => {
                assert!(self.accepted.get().is_some());
                assert_within(&request, &self.offered.borrow());
                self.moving.set(Some(request));
                self.settled.set(false);
            }
            Event::Contract(request) => {
                assert_eq!(self.moving.take(), Some(request));
            }
            Event::HardReset => self.reset(),
            _ => {}
        }
    }

    async fn command(&mut self) -> Command {
        poll_fn(|_| self.command.take().map_or(Poll::Pending, Poll::Ready)).await
    }
}

fn command(code: u8) -> Command {
    match code & 0xf {
        0 => Command::UpdateOffer,
        1 => Command::SwapVconn,
        2 => Command::ExitEpr,
        3 => Command::HardReset,
        4 => Command::SendAlert(SourceAlert::REDUCING_CAPABILITIES),
        5 => Command::Query(Query::SinkCapabilities),
        6 => Command::Query(Query::EprSinkCapabilities),
        7 => Command::Query(Query::SinkCapabilitiesExtended),
        8 => Command::Query(Query::Status),
        9 => Command::Query(Query::Revision),
        10 => Command::Query(Query::Identity),
        11 => Command::Query(Query::CableIdentity),
        12 => Command::Query(Query::CableRevision),
        13 => Command::Query(Query::CableManufacturerInfo),
        14 => Command::Query(Query::ManufacturerInfo),
        _ => Command::Query(Query::CountryCodes),
    }
}

fuzz_target!(|input: &[u8]| {
    let Some((&setup, mut bytes)) = input.split_first() else {
        return;
    };
    let setup = Setup(setup);
    let watts = if setup.epr() { 140_000 } else { 100_000 };
    let config = Config {
        maximum_pdp: Mw(watts),
        guaranteed_pdp: Mw(watts),
        dynamic_power: false,
        epr: setup.epr(),
        cable: match (setup.marked(), setup.epr()) {
            (true, _) => CableConnection::Marked,
            (false, true) => CableConnection::Captive {
                max_current: Ma(5_000),
                epr: true,
            },
            (false, false) => CableConnection::Unmarked,
        },
        usb_communications: false,
        dual_role_data: false,
        dual_role_power: false,
        usb_suspend: false,
        extended: LocalSourceCaps::default(),
    };
    let rating = Rating {
        maximum: Mw(watts),
        guaranteed: Mw(watts),
        present: Mw(watts),
        avs: true,
        pps: true,
        epr: setup.epr(),
    };
    let clock = MockDriver::get();
    clock.reset();
    let port = Port {
        setup,
        offer: Offer::standard(rating).unwrap(),
        rx: RefCell::default(),
        command: Cell::new(None),
        lose_goodcrc: Cell::new(false),
        vconn: Cell::new(false),
        vconn_fails: Cell::new(false),
        tx_id: Default::default(),
        rx_id: Default::default(),
        asked: Cell::new(None),
        sending: RefCell::default(),
        size: Cell::new(0),
        offered: RefCell::default(),
        vbus: Cell::new(false),
        accepted: Cell::new(None),
        moving: Cell::new(None),
        settled: Cell::new(false),
    };
    let (mut phy, mut supply, mut policy) = (&port, &port, &port);
    let mut engine = std::pin::pin!(run(&mut phy, &mut supply, &mut policy, config));
    let mut cx = Context::from_waker(Waker::noop());
    let mut poll = || {
        // Embassy timers yield once even when they are overdue. Follow the
        // engine through a chain of them.
        for _ in 0..8 {
            match engine.as_mut().poll(&mut cx) {
                Poll::Pending => {}
                Poll::Ready(Err(Error::DataRoleConflict | Error::NoResponse)) => return false,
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
        let action = usize::from(step & 31);
        let received = match action {
            0 => {
                port.vconn_fails.set(step == 0);
                None
            }
            31 => Some((Sop::Sop, Vec::new())),
            28 => {
                let Some(&[choice]) = take(1) else { break };
                port.partner(choice)
            }
            30 => {
                let Some(&[code]) = take(1) else { break };
                port.command.set(Some(command(code)));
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
