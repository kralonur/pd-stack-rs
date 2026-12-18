//! One dual-role port against a scripted partner on a virtual clock. The frames
//! and time limits come from USB PD R3.3 V1.0, not from the engines.
use critical_section as _;

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::convert::Infallible;
use std::future::poll_fn;
use std::ops::RangeInclusive;
use std::pin::Pin;
use std::sync::{Mutex, MutexGuard};
use std::task::{Context, Poll, Waker};

use embassy_time::{Duration, Instant, MockDriver, Timer};
use pd_drp::{Config, Error, PowerEvent, PowerRole, SwapDecision, run};
use pd_message::pdo::{FrsCurrent, SinkFixed, SinkPdo, SourcePdo};
use pd_message::status::{LocalSourceCaps, SinkCapsExtended, sink_modes};
use pd_message::units::{Milliamps as Ma, Millivolts as Mv, Milliwatts as Mw};
use pd_message::vdm::{ConnectorType, DfpProduct, PortIdentity, UfpProduct, UsbData};
use pd_message::{DataRole, SpecRevision};
use pd_phy::{
    DualRolePhy, Phy, Received, Roles, Rp, RxError, SinkPhy, Sop, SourcePhy, TxError, TxMode,
};
use pd_source::{CableConnection, Decision, Offer};

static CLOCK: Mutex<()> = Mutex::new(());

const ACCEPT: u8 = 3;
const REJECT: u8 = 4;
const PS_RDY: u8 = 6;
const GET_SINK_CAP_EXTENDED: u8 = 22;
const PR_SWAP: u8 = 10;
const WAIT: u8 = 12;
const SOFT_RESET: u8 = 13;
const NOT_SUPPORTED: u8 = 16;
const FR_SWAP: u8 = 19;
const DR_SWAP: u8 = 9;
const GET_SOURCE_CAP: u8 = 7;
const GET_SINK_CAP: u8 = 8;
const VCONN_SWAP: u8 = 11;
const DATA_RESET: u8 = 14;
const GET_SOURCE_CAP_EXTENDED: u8 = 17;
const GET_SOURCE_INFO: u8 = 23;
const GET_REVISION: u8 = 24;
const SOURCE_INFO: u8 = 0x8b;
const REVISION: u8 = 0x8c;
const SOURCE_CAPS: u8 = 0x81;
const REQUEST: u8 = 0x82;
const SINK_CAPS: u8 = 0x84;

/// 5 V, 3 A with Dual-Role Power, USB Communications and Dual-Role Data.
const OFFER_5V: u32 = 0x2601_912c;
/// The first sink object of a partner that needs 1.5 A in a Fast Role Swap.
const NEEDS_1A5: u32 = 0x2701_912c;

#[derive(Debug, Clone, PartialEq)]
enum Op {
    /// Type (data messages with 0x80), power role and data role, MessageID.
    Tx(u8, Roles, u8),
    HardReset,
    /// Rp or Rd.
    Role(Roles),
    VbusOn,
    VbusOff,
    Release,
    Signal,
    Watch(bool),
    Vconn(bool),
    /// The application got one.
    Payload,
    Power(PowerEvent),
    Source(pd_source::Event),
    Sink(pd_sink::Event),
}

struct Port {
    rx: RefCell<VecDeque<Result<Vec<u8>, RxError<()>>>>,
    log: RefCell<Vec<(u64, Op)>>,
    /// The objects of the last message that was sent.
    words: RefCell<Vec<u32>>,
    /// MessageID of the partner.
    id: Cell<u8>,
    /// Header bits of the partner: power role in bit 8, data role in bit 5.
    partner: Cell<Roles>,
    revision: Cell<SpecRevision>,
    /// Message types without GoodCRC.
    unheard: RefCell<Vec<u8>>,
    /// The next frames were acknowledged this long ago, the others just now.
    rx_ages_ms: RefCell<VecDeque<u64>>,
    /// The Fast Role Swap signal cuts the next message of this type off.
    signal_at: Cell<Option<u8>>,
    /// The next frame comes from the plug.
    from_plug: Cell<bool>,
    /// The next FR_Swap finds an incoming message in the PHY.
    displaced: Cell<bool>,
    /// The hardware has signaled by itself, this long ago.
    signal_age_ms: Cell<u64>,
    vbus_ms: Cell<u64>,
    supply_fails: Cell<bool>,
    answer: Cell<SwapDecision>,
    fast_swap: Cell<bool>,
    /// The Fast Role Swap signal comes just before a Hard Reset or Cable Reset.
    signal_at_reset: Cell<bool>,
    vconn_fails: Cell<bool>,
    /// How long VCONN takes, once.
    vconn_ms: Cell<u64>,
    /// The Fast Role Swap signal comes while VCONN is switched.
    signal_at_vconn: Cell<bool>,
    supplies: Cell<bool>,
    data_reset: Cell<bool>,
    /// The cable claims to have a plug, but nobody answers.
    marked: Cell<bool>,
    offer: Cell<Offer>,
    pdp: Cell<Mw>,
    identities: [Cell<Option<PortIdentity>>; 2],
    source_command: Cell<Option<pd_source::Command>>,
    sink_command: Cell<Option<pd_sink::Command>>,
}

impl Default for Port {
    fn default() -> Self {
        Self {
            rx: RefCell::default(),
            log: RefCell::default(),
            words: RefCell::default(),
            id: Cell::new(0),
            partner: Cell::new(Roles::SINK),
            revision: Cell::new(SpecRevision::Rev3),
            unheard: RefCell::default(),
            rx_ages_ms: RefCell::default(),
            signal_at: Cell::new(None),
            from_plug: Cell::new(false),
            displaced: Cell::new(false),
            signal_age_ms: Cell::new(0),
            vbus_ms: Cell::new(5),
            supply_fails: Cell::new(false),
            answer: Cell::new(SwapDecision::Accept),
            fast_swap: Cell::new(false),
            signal_at_reset: Cell::new(false),
            vconn_fails: Cell::new(false),
            vconn_ms: Cell::new(0),
            signal_at_vconn: Cell::new(false),
            supplies: Cell::new(true),
            data_reset: Cell::new(false),
            marked: Cell::new(false),
            pdp: Cell::new(Mw(15_000)),
            offer: Cell::new(offer(&[OFFER_5V & 0xf_ffff])),
            identities: [Cell::new(None), Cell::new(None)],
            source_command: Cell::new(None),
            sink_command: Cell::new(None),
        }
    }
}

fn offer(words: &[u32]) -> Offer {
    let pdos: Vec<_> = words.iter().map(|w| SourcePdo::from_raw(*w)).collect();
    Offer::new(&pdos, &[]).unwrap()
}

fn now() -> u64 {
    Instant::now().as_millis()
}

impl Port {
    fn log(&self, op: Op) {
        self.log.borrow_mut().push((now(), op));
    }

    fn frame(&self, kind: u8, objects: &[u32]) {
        let (id, roles) = (self.id.get(), self.partner.get());
        self.id.set((id + 1) % 8);
        let revision = match self.revision.get() {
            SpecRevision::Rev3 => 0b10,
            _ => 0b01,
        };
        let low = kind & 0x1f | u8::from(roles.data == DataRole::Dfp) << 5 | revision << 6;
        let high =
            u8::from(roles.power == PowerRole::Source) | id << 1 | (objects.len() as u8) << 4;
        let mut frame = vec![low, high];
        frame.extend(objects.iter().flat_map(|word| word.to_le_bytes()));
        self.rx.borrow_mut().push_back(Ok(frame));
    }

    fn control(&self, kind: u8) {
        self.frame(kind, &[]);
    }

    /// Two bytes in an Extended Message.
    fn security_response(&self) {
        self.frame(9, &[0x0101_8002]);
        let mut rx = self.rx.borrow_mut();
        rx.back_mut().unwrap().as_mut().unwrap()[1] |= 0x80;
    }

    /// The partner exchanges Rp and Rd.
    fn partner_swaps(&self) {
        let roles = self.partner.get();
        let power = match roles.power {
            PowerRole::Source => PowerRole::Sink,
            PowerRole::Sink => PowerRole::Source,
        };
        self.partner.set(Roles { power, ..roles });
    }

    fn supply(&self) -> Result<(), ()> {
        if self.supply_fails.get() {
            Err(())
        } else {
            Ok(())
        }
    }
}

/// The PHY, which may be able to supply VCONN and to signal a Fast Role Swap.
struct Cc<'a, const VCONN: bool, const SIGNAL: bool>(&'a Port);

impl<const VCONN: bool, const SIGNAL: bool> std::ops::Deref for Cc<'_, VCONN, SIGNAL> {
    type Target = Port;

    fn deref(&self) -> &Port {
        self.0
    }
}

impl<const VCONN: bool, const SIGNAL: bool> Phy for Cc<'_, VCONN, SIGNAL> {
    type Error = ();
    const VCONN_SWAP: bool = VCONN;
    const DATA_ROLE_SWAP: bool = true;

    async fn set_roles(&mut self, _roles: Roles) -> Result<(), ()> {
        Ok(())
    }

    async fn transmit_cable_reset(&mut self) -> Result<(), TxError<()>> {
        assert!(self.signal_at_reset.take(), "no cable plug");
        Err(TxError::FastRoleSwap)
    }

    async fn set_vconn(&mut self, on: bool) -> Result<(), TxError<()>> {
        assert!(!on || VCONN, "nothing needs VCONN");
        let took = self.vconn_ms.take();
        if took > 0 {
            Timer::after(Duration::from_millis(took)).await;
        }
        if self.signal_at_vconn.take() {
            return Err(TxError::FastRoleSwap);
        }
        if on && self.vconn_fails.take() {
            return Err(TxError::Discarded);
        }
        self.log(Op::Vconn(on));
        Ok(())
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        let next = poll_fn(|_| match self.rx.borrow_mut().pop_front() {
            Some(next) => Poll::Ready(next),
            None => Poll::Pending,
        });
        let frame = next.await?;
        buf[..frame.len()].copy_from_slice(&frame);
        let age = self.rx_ages_ms.borrow_mut().pop_front().unwrap_or(0);
        Ok(Received {
            sop: if self.from_plug.take() {
                Sop::SopPrime
            } else {
                Sop::Sop
            },
            len: frame.len(),
            acknowledged_at: Instant::now() - Duration::from_millis(age),
        })
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        _mode: TxMode,
    ) -> Result<Instant, TxError<()>> {
        if sop != Sop::Sop {
            assert!(self.marked.get(), "no cable plug");
            return Err(TxError::NoGoodCrc);
        }
        let interrupt = |error: &RxError<()>| match error {
            RxError::HardReset => Some(TxError::HardReset),
            RxError::FastRoleSwap => Some(TxError::FastRoleSwap),
            RxError::Phy(()) => None,
        };
        let front =
            (self.rx.borrow().front()).and_then(|next| next.as_ref().err().and_then(interrupt));
        if let Some(error) = front {
            self.rx.borrow_mut().pop_front();
            return Err(error);
        }
        let count = frame[1] >> 4 & 7;
        let kind = frame[0] & 0x1f | if count > 0 { 0x80 } else { 0 };
        if self.signal_at.get() == Some(kind) {
            self.signal_at.set(None);
            return Err(TxError::FastRoleSwap);
        }
        if kind == FR_SWAP && self.displaced.take() {
            return Err(TxError::Discarded);
        }
        let roles = Roles {
            power: if frame[1] & 1 == 1 {
                PowerRole::Source
            } else {
                PowerRole::Sink
            },
            data: if frame[0] & 0x20 != 0 {
                DataRole::Dfp
            } else {
                DataRole::Ufp
            },
        };
        self.log(Op::Tx(kind, roles, frame[1] >> 1 & 7));
        let (words, _) = frame[2..].as_chunks::<4>();
        let words = words.iter().map(|word| u32::from_le_bytes(*word));
        self.words.replace(words.collect());
        Timer::after(Duration::from_millis(1)).await;
        if self.unheard.borrow().contains(&kind) {
            return Err(TxError::NoGoodCrc);
        }
        Ok(Instant::now())
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        if self.signal_at_reset.take() {
            return Err(TxError::FastRoleSwap);
        }
        self.log(Op::HardReset);
        self.rx.borrow_mut().clear();
        Ok(())
    }
}

impl<const VCONN: bool, const SIGNAL: bool> SinkPhy for Cc<'_, VCONN, SIGNAL> {
    const FAST_ROLE_SWAP: bool = true;

    async fn sink_tx_ok(&mut self) -> Result<bool, ()> {
        Ok(true)
    }

    async fn wait_for_vbus(&mut self, _present: bool) -> Result<(), ()> {
        Ok(())
    }

    async fn watch_fast_role_swap(&mut self, on: bool) -> Result<(), ()> {
        self.log(Op::Watch(on));
        Ok(())
    }
}

impl<const VCONN: bool, const SIGNAL: bool> SourcePhy for Cc<'_, VCONN, SIGNAL> {
    async fn set_rp(&mut self, _rp: Rp) -> Result<(), ()> {
        Ok(())
    }
}

impl<const VCONN: bool, const SIGNAL: bool> DualRolePhy for Cc<'_, VCONN, SIGNAL> {
    const FAST_ROLE_SWAP_SIGNAL: bool = SIGNAL;

    async fn set_power_role(&mut self, roles: Roles) -> Result<(), ()> {
        self.log(Op::Role(roles));
        Ok(())
    }

    async fn signal_fast_role_swap(&mut self) -> Result<Instant, ()> {
        self.log(Op::Signal);
        Ok(Instant::now() - Duration::from_millis(self.signal_age_ms.take()))
    }
}

impl pd_source::Supply for &Port {
    type Error = ();

    async fn vbus_on(&mut self) -> Result<(), ()> {
        self.log(Op::VbusOn);
        Timer::after(Duration::from_millis(self.vbus_ms.get())).await;
        self.supply()
    }

    async fn vbus_off(&mut self) -> Result<(), ()> {
        self.log(Op::VbusOff);
        Timer::after(Duration::from_millis(self.vbus_ms.get())).await;
        self.supply()
    }

    async fn transition(&mut self, _request: &pd_source::Request) -> Result<(), ()> {
        Ok(())
    }
}

impl pd_drp::Supply for &Port {
    async fn release(&mut self) -> Result<(), ()> {
        self.log(Op::Release);
        Timer::after(Duration::from_millis(self.vbus_ms.get())).await;
        self.supply()
    }
}

impl pd_source::Policy for &Port {
    fn offer(&mut self) -> Offer {
        self.offer.get()
    }

    fn supports_data_reset(&self) -> bool {
        self.data_reset.get()
    }

    fn payload_received(
        &mut self,
        _from: pd_source::ModeTarget,
        _kind: pd_source::PayloadKind,
        _data: &[u8],
    ) -> pd_source::PayloadAnswer {
        self.log(Op::Payload);
        pd_source::PayloadAnswer::NotSupported
    }

    fn evaluate(&mut self, _request: &pd_source::Request) -> Decision {
        Decision::Accept
    }

    fn event(&mut self, event: pd_source::Event) {
        self.log(Op::Source(event));
    }

    fn identity(&self) -> Option<PortIdentity> {
        self.identities[0].get()
    }

    async fn command(&mut self) -> pd_source::Command {
        poll_fn(|_| match self.source_command.take() {
            Some(command) => Poll::Ready(command),
            None => Poll::Pending,
        })
        .await
    }
}

impl pd_sink::Policy for &Port {
    fn supports_data_reset(&self) -> bool {
        self.data_reset.get()
    }

    fn payload_received(
        &mut self,
        _from: pd_sink::ModeTarget,
        _kind: pd_sink::PayloadKind,
        _data: &[u8],
    ) -> pd_sink::PayloadAnswer {
        self.log(Op::Payload);
        pd_sink::PayloadAnswer::NotSupported
    }

    fn accept_data_role_swap(&mut self, _role: DataRole) -> bool {
        true
    }

    fn select(&mut self, source: &pd_sink::Capabilities) -> Option<pd_sink::Request> {
        let (position, _) = source.offers().next()?;
        source.request_up_to(position, Mv(5_000), Ma(1_000), false)
    }

    fn event(&mut self, event: pd_sink::Event) {
        self.log(Op::Sink(event));
    }

    fn identity(&self) -> Option<PortIdentity> {
        self.identities[1].get()
    }

    async fn command(&mut self) -> pd_sink::Command {
        poll_fn(|_| match self.sink_command.take() {
            Some(command) => Poll::Ready(command),
            None => Poll::Pending,
        })
        .await
    }
}

impl pd_drp::Policy for &Port {
    fn power_event(&mut self, event: PowerEvent) {
        self.log(Op::Power(event));
    }

    fn accept_power_role_swap(&mut self, _role: PowerRole) -> SwapDecision {
        self.answer.get()
    }

    fn accept_fast_role_swap(&mut self, current: FrsCurrent) -> bool {
        assert_eq!(current, FrsCurrent::Current1A5);
        self.fast_swap.get()
    }
}

/// 5 V in both roles, no cable plug.
fn config(spr: &[SinkPdo]) -> Config<'_> {
    Config {
        sink: pd_sink::Config {
            spr,
            epr: &[],
            extended: SinkCapsExtended {
                sink_modes: sink_modes::VBUS_POWERED,
                spr_pdp_w: [5, 15, 15],
                ..Default::default()
            },
            no_usb_suspend: false,
        },
        source: pd_source::Config {
            maximum_pdp: Mw(15_000),
            guaranteed_pdp: Mw(15_000),
            dynamic_power: false,
            epr: false,
            cable: CableConnection::Unmarked,
            usb_communications: true,
            dual_role_data: true,
            dual_role_power: true,
            usb_suspend: false,
            extended: LocalSourceCaps::default(),
        },
    }
}

fn first() -> SinkFixed {
    SinkFixed::new(Mv(5_000), Ma(3_000))
        .with_dual_role_power(true)
        .with_dual_role_data(true)
        .with_usb_communications_capable(true)
}

type Exit = Result<Infallible, Error<(), ()>>;

struct Session {
    port: &'static Port,
    engine: Pin<Box<dyn Future<Output = Exit>>>,
    exit: Option<Exit>,
    _clock: MutexGuard<'static, ()>,
}

impl std::ops::Deref for Session {
    type Target = Port;

    fn deref(&self) -> &Port {
        self.port
    }
}

impl Session {
    fn new(port: Port, frs: FrsCurrent, attached_as: PowerRole) -> Self {
        Self::on::<false>(port, frs, attached_as)
    }

    fn on<const VCONN: bool>(port: Port, frs: FrsCurrent, attached_as: PowerRole) -> Self {
        let clock = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
        MockDriver::get().reset();
        port.partner.set(match attached_as {
            PowerRole::Source => Roles::SINK,
            PowerRole::Sink => Roles::SOURCE,
        });
        let port: &'static Port = Box::leak(Box::new(port));
        let engine = Box::pin(async move {
            let (mut phy, mut supply, mut policy) = (Cc::<VCONN, true>(port), port, port);
            let spr = [SinkPdo::Fixed(first().with_frs_current(frs))];
            let mut config = config(&spr);
            config.source.maximum_pdp = port.pdp.get();
            config.source.guaranteed_pdp = port.pdp.get();
            config.source.epr = port.pdp.get() >= Mw(140_000);
            if port.marked.get() {
                config.source.cable = CableConnection::Marked;
            }
            run(&mut phy, &mut supply, &mut policy, config, attached_as).await
        });
        let mut session = Self {
            port,
            engine,
            exit: None,
            _clock: clock,
        };
        session.poll();
        session
    }

    fn poll(&mut self) {
        let mut context = Context::from_waker(Waker::noop());
        if self.exit.is_none()
            && let Poll::Ready(exit) = self.engine.as_mut().poll(&mut context)
        {
            self.exit = Some(exit);
        }
    }

    fn advance(&mut self, ms: u64) {
        for _ in 0..ms {
            MockDriver::get().advance(Duration::from_millis(1));
            self.poll();
        }
    }

    /// How long until a new entry like this appears.
    #[track_caller]
    fn after(&mut self, limit: u64, wanted: impl Fn(&Op) -> bool) -> u64 {
        let start = now();
        self.poll();
        loop {
            let mut log = self.port.log.borrow_mut();
            if let Some(i) = log.iter().position(|(_, op)| wanted(op)) {
                let (at, _) = log.drain(..=i).next_back().unwrap();
                return at.saturating_sub(start);
            }
            assert!(now() < start + limit, "not within {limit} ms: {log:#?}");
            drop(log);
            self.advance(1);
        }
    }

    /// The next message, and how long it took. Everything before it stays out
    /// of the log.
    #[track_caller]
    fn tx(&mut self, limit: u64, kind: u8) -> u64 {
        let seen = Cell::new(None);
        let took = self.after(limit, |op| match op {
            Op::Tx(sent, ..) => {
                seen.set(Some(*sent));
                true
            }
            _ => false,
        });
        assert_eq!(seen.get(), Some(kind));
        self.advance(1); // until its GoodCRC
        took
    }

    /// The next message with these roles in its header.
    #[track_caller]
    fn tx_as(&mut self, limit: u64, kind: u8, power: PowerRole) -> u64 {
        let roles = RefCell::new(None);
        let took = self.after(limit, |op| match op {
            Op::Tx(sent, as_roles, _) => {
                *roles.borrow_mut() = Some((*sent, as_roles.power));
                true
            }
            _ => false,
        });
        assert_eq!(*roles.borrow(), Some((kind, power)));
        self.advance(1);
        took
    }

    /// A source that is the UFP asks for VCONN tVconnSwapDelayUFP (500 ms) after the
    /// partner has taken it.
    #[track_caller]
    fn wants_vconn_after(&mut self, taken: u64) {
        let asked = Cell::new(false);
        while !asked.get() {
            assert!(now() < taken + 520, "it doesn't ask any more");
            self.source_command.set(Some(pd_source::Command::SwapVconn));
            self.advance(5);
            let log = self.port.log.borrow();
            asked.set(
                log.iter()
                    .any(|(_, op)| matches!(op, Op::Tx(VCONN_SWAP, ..))),
            );
        }
        assert!(now() >= taken + 500, "after {} ms", now() - taken);
    }

    fn quiet(&mut self, ms: u64) {
        self.advance(ms);
        let log = self.port.log.borrow();
        let loud = |op: &Op| matches!(op, Op::Tx(..) | Op::HardReset | Op::VbusOff | Op::VbusOn);
        assert!(!log.iter().any(|(_, op)| loud(op)), "{log:#?}");
    }

    /// The error, and how long it took.
    #[track_caller]
    fn error(&mut self, limit: u64) -> (u64, &Error<(), ()>) {
        let start = now();
        self.poll();
        while self.exit.is_none() {
            assert!(now() < start + limit, "{:#?}", self.port.log.borrow());
            self.advance(1);
        }
        let Some(Err(error)) = &self.exit else {
            unreachable!()
        };
        (now() - start, error)
    }

    #[track_caller]
    fn swap_failed(&mut self, within: RangeInclusive<u64>) {
        let (took, error) = self.error(2_000);
        assert!(matches!(error, Error::SwapFailed), "{error:?}");
        assert!(within.contains(&took), "after {took} ms");
    }
}

/// A source in a contract with a dual-role sink, past its first questions.
fn source(port: Port, frs: FrsCurrent) -> Session {
    let mut s = Session::new(port, frs, PowerRole::Source);
    s.after(20, |op| *op == Op::VbusOn);
    s.tx(300, SOURCE_CAPS);
    s.negotiate_as_source();
    s
}

/// A sink in a contract with a dual-role source.
fn sink(port: Port) -> Session {
    let mut s = Session::new(port, FrsCurrent::NotSupported, PowerRole::Sink);
    s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
    s.negotiate_as_sink();
    s
}

impl Session {
    /// From the offer to a quiet line.
    fn negotiate_as_source(&mut self) {
        self.frame(REQUEST, &[1 << 28 | 100 << 10 | 100]);
        self.tx(15, ACCEPT);
        self.tx(330, PS_RDY);
        self.advance(150);
        self.log.borrow_mut().clear();
    }

    fn negotiate_as_sink(&mut self) {
        self.frame(SOURCE_CAPS, &[OFFER_5V]);
        self.tx(15, REQUEST);
        self.control(ACCEPT);
        self.advance(30);
        self.control(PS_RDY);
        self.poll();
        if self.revision.get() == SpecRevision::Rev3 {
            // Get_Sink_Cap, for Fast Role Swap
            self.tx(15, 8);
            self.frame(SINK_CAPS, &[NEEDS_1A5]);
        }
        self.advance(20);
        self.log.borrow_mut().clear();
    }
}

const NONE: FrsCurrent = FrsCurrent::NotSupported;

// ---- Power Role Swap, from sink to source (§9.2.20.4) ----

#[test]
fn a_sink_becomes_the_source() {
    for asked in [false, true] {
        for revision in [SpecRevision::Rev3, SpecRevision::Rev2] {
            let port = Port {
                revision: Cell::new(revision),
                ..Port::default()
            };
            let mut s = sink(port);
            if asked {
                s.sink_command.set(Some(pd_sink::Command::SwapPowerRole));
                s.tx(15, PR_SWAP);
                s.control(ACCEPT);
            } else {
                s.control(PR_SWAP);
                assert!(s.tx(15, ACCEPT) <= 15);
            }
            s.after(1, |op| *op == Op::Power(PowerEvent::Swapping));
            // The old source takes its time.
            s.quiet(600);
            s.partner_swaps();
            s.control(PS_RDY);
            let source = Roles {
                power: PowerRole::Source,
                data: DataRole::Ufp,
            };
            s.after(5, |op| *op == Op::Role(source));
            s.after(5, |op| *op == Op::VbusOn);
            // The PS_RDY of the new source, as a source that is still the UFP.
            let ready = |op: &Op| matches!(op, Op::Tx(PS_RDY, roles, _) if *roles == source);
            s.after(20, ready);
            s.advance(1);
            s.after(1, |op| {
                *op == Op::Power(PowerEvent::Role(PowerRole::Source))
            });
            // tSwapSourceStart, then tFirstSourceCap.
            let took = s.tx_as(250, SOURCE_CAPS, PowerRole::Source);
            assert!((20..=250).contains(&took), "{took}");
            s.negotiate_as_source();
            assert!(s.exit.is_none());
        }
    }
}

/// tPSSourceOff, 750 to 920 ms from the GoodCRC of Accept.
#[test]
fn a_new_source_does_not_wait_for_ever() {
    let mut s = sink(Port::default());
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s.swap_failed(750..=920);
}

/// tNewSrc is 275 ms.
#[test]
fn a_new_source_has_to_come_on_in_time() {
    for (vbus_ms, works) in [(270, true), (300, false)] {
        let mut s = sink(Port::default());
        s.control(PR_SWAP);
        s.tx(15, ACCEPT);
        s.advance(100);
        s.vbus_ms.set(vbus_ms);
        s.partner_swaps();
        s.control(PS_RDY);
        if works {
            s.tx(300, PS_RDY);
        } else {
            let (took, error) = s.error(300);
            assert!(matches!(error, Error::SupplyTimeout) && took <= 275);
        }
    }
}

/// The partner used PD a moment ago, so a lost offer is an error, not an
/// absent sink (§9.2.5.1.1).
#[test]
fn an_unanswered_first_offer_after_a_swap_leads_to_a_soft_reset() {
    let mut s = sink(Port::default());
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s.advance(100);
    s.partner_swaps();
    s.control(PS_RDY);
    s.tx(20, PS_RDY);
    s.unheard.borrow_mut().push(SOURCE_CAPS);
    s.tx(250, SOURCE_CAPS);
    s.tx(15, SOFT_RESET);
}

// ---- Power Role Swap, from source to sink (§9.2.20.3) ----

#[test]
fn a_source_becomes_the_sink() {
    for asked in [false, true] {
        for revision in [SpecRevision::Rev3, SpecRevision::Rev2] {
            let port = Port {
                revision: Cell::new(revision),
                ..Port::default()
            };
            let mut s = source(port, NONE);
            if asked {
                s.source_command
                    .set(Some(pd_source::Command::SwapPowerRole));
                s.tx(50, PR_SWAP);
                s.control(ACCEPT);
                s.poll();
            } else {
                s.control(PR_SWAP);
                assert!(s.tx(15, ACCEPT) <= 15);
            }
            s.after(1, |op| *op == Op::Power(PowerEvent::Swapping));
            // tSrcTransition
            let took = s.after(40, |op| *op == Op::VbusOff);
            assert!((25..=35).contains(&took), "{took}");
            // Rd comes before PS_RDY, and PS_RDY says so.
            let sink = Roles {
                power: PowerRole::Sink,
                data: DataRole::Dfp,
            };
            let took = s.after(20, |op| *op == Op::Role(sink));
            assert_eq!(took, 5, "once VBUS is at vSafe0V");
            s.after(
                1,
                |op| matches!(op, Op::Tx(PS_RDY, roles, _) if *roles == sink),
            );
            s.quiet(200);
            s.partner_swaps();
            s.control(PS_RDY);
            s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
            s.advance(30);
            s.negotiate_as_sink();
            assert!(s.exit.is_none());
        }
    }
}

/// tPSSourceOn, 390 to 480 ms from the GoodCRC of PS_RDY.
#[test]
fn a_new_sink_does_not_wait_for_ever() {
    let mut s = source(Port::default(), NONE);
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s.tx(50, PS_RDY);
    s.swap_failed(390..=480);
}

/// tSrcSwapStdby is 650 ms.
#[test]
fn an_old_source_has_to_go_off_in_time() {
    for (vbus_ms, works) in [(640, true), (700, false)] {
        let mut s = source(Port::default(), NONE);
        s.vbus_ms.set(vbus_ms);
        s.control(PR_SWAP);
        s.tx(15, ACCEPT);
        if works {
            s.tx(700, PS_RDY);
        } else {
            let (took, error) = s.error(700);
            assert!(matches!(error, Error::SupplyTimeout), "{error:?}");
            assert!((650..=690).contains(&took), "{took}");
        }
    }
}

/// tTypeCSinkWaitCap runs from the PS_RDY of the new source. It answered a
/// moment ago, so waiting is not up to the policy.
#[test]
fn a_new_sink_expects_an_offer() {
    let mut s = source(Port::default(), NONE);
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s.tx(50, PS_RDY);
    s.partner_swaps();
    s.control(PS_RDY);
    let took = s.after(700, |op| *op == Op::HardReset);
    assert!((310..=620).contains(&took), "{took}");
}

// ---- What goes wrong in between ----

fn swapping(attached_as: PowerRole) -> Session {
    let mut s = match attached_as {
        PowerRole::Source => source(Port::default(), NONE),
        PowerRole::Sink => sink(Port::default()),
    };
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s
}

const ROLES: [PowerRole; 2] = [PowerRole::Source, PowerRole::Sink];

/// A Soft Reset cannot repair a swap: it needs Type-C error recovery at once.
#[test]
fn any_other_message_ends_a_swap() {
    for role in ROLES {
        for kind in [SOFT_RESET, NOT_SUPPORTED, ACCEPT, PR_SWAP] {
            let mut s = swapping(role);
            s.advance(10);
            s.control(kind);
            s.swap_failed(0..=1);
        }
    }
    // The same once the old source waits for the new one.
    let mut s = swapping(PowerRole::Source);
    s.tx(50, PS_RDY);
    s.control(SOFT_RESET);
    s.swap_failed(0..=1);
}

#[test]
fn a_ps_rdy_without_goodcrc_ends_a_swap() {
    for role in ROLES {
        let mut s = swapping(role);
        s.unheard.borrow_mut().push(PS_RDY);
        if role == PowerRole::Sink {
            s.advance(50);
            s.partner_swaps();
            s.control(PS_RDY);
        }
        s.tx(60, PS_RDY);
        s.swap_failed(0..=1);
    }
}

#[test]
fn a_supply_failure_ends_a_swap() {
    for role in ROLES {
        let mut s = swapping(role);
        s.supply_fails.set(true);
        if role == PowerRole::Sink {
            s.partner_swaps();
            s.control(PS_RDY);
        }
        assert!(matches!(s.error(60).1, Error::Supply(())));
    }
}

/// Rp and Rd stay as they are, and the engine of that role takes over.
#[test]
fn a_hard_reset_ends_a_swap() {
    // Too early for the old source to have changed anything.
    let mut s = swapping(PowerRole::Source);
    s.advance(10);
    s.rx.borrow_mut().push_back(Err(RxError::HardReset));
    s.after(1, |op| {
        *op == Op::Power(PowerEvent::SwapAborted(PowerRole::Source))
    });
    // Nobody answers a Hard Reset with another one.
    let off = |op: &Op| {
        assert_ne!(*op, Op::HardReset);
        *op == Op::VbusOff
    };
    let took = s.after(50, off);
    assert!((25..=35).contains(&took), "tPSHardReset: {took}");
    drop(s);
    // It has Rd now.
    let mut s = swapping(PowerRole::Source);
    s.tx(50, PS_RDY);
    s.rx.borrow_mut().push_back(Err(RxError::HardReset));
    s.after(1, |op| {
        *op == Op::Power(PowerEvent::SwapAborted(PowerRole::Sink))
    });
    s.after(1, |op| *op == Op::Sink(pd_sink::Event::HardReset));
    drop(s);
    // The new source has Rp from the partner's PS_RDY on.
    let mut s = swapping(PowerRole::Sink);
    s.partner_swaps();
    s.control(PS_RDY);
    s.after(5, |op| *op == Op::VbusOn);
    s.rx.borrow_mut().push_back(Err(RxError::HardReset));
    s.after(1, |op| {
        *op == Op::Power(PowerEvent::SwapAborted(PowerRole::Source))
    });
    s.after(50, off);
}

/// The application can ask for one as well, with a command of its old role.
#[test]
fn only_a_hard_reset_can_be_commanded_during_a_swap() {
    let mut s = swapping(PowerRole::Source);
    s.source_command.set(Some(pd_source::Command::UpdateOffer));
    s.after(2, |op| *op == Op::Source(pd_source::Event::InvalidCommand));
    s.source_command.set(Some(pd_source::Command::HardReset));
    s.after(2, |op| *op == Op::HardReset);
    drop(s);
    let mut s = swapping(PowerRole::Sink);
    s.sink_command.set(Some(pd_sink::Command::SwapVconn));
    s.after(2, |op| *op == Op::Sink(pd_sink::Event::InvalidCommand));
    s.sink_command.set(Some(pd_sink::Command::HardReset));
    s.after(2, |op| *op == Op::HardReset);
}

/// A command that waited for the end of a question belongs to the old role.
#[test]
fn a_waiting_command_does_not_outlive_its_role() {
    let mut s = source(Port::default(), NONE);
    (s.source_command).set(Some(pd_source::Command::SwapPowerRole));
    s.tx(60, PR_SWAP);
    (s.source_command).set(Some(pd_source::Command::Query(pd_source::Query::Revision)));
    s.quiet(5);
    s.control(ACCEPT);
    s.after(5, |op| *op == Op::Source(pd_source::Event::InvalidCommand));
    s.after(5, |op| *op == Op::Power(PowerEvent::Swapping));
    drop(s);
    let mut s = sink(Port::default());
    (s.sink_command).set(Some(pd_sink::Command::SwapPowerRole));
    s.tx(60, PR_SWAP);
    (s.sink_command).set(Some(pd_sink::Command::GetRevision));
    s.quiet(5);
    s.control(ACCEPT);
    s.after(5, |op| *op == Op::Sink(pd_sink::Event::InvalidCommand));
    s.after(5, |op| *op == Op::Power(PowerEvent::Swapping));
}

#[test]
fn a_refused_swap_changes_nothing() {
    for (answer, kind) in [(SwapDecision::Reject, REJECT), (SwapDecision::Wait, WAIT)] {
        for role in ROLES {
            let mut s = match role {
                PowerRole::Source => source(Port::default(), NONE),
                PowerRole::Sink => sink(Port::default()),
            };
            s.answer.set(answer);
            s.control(PR_SWAP);
            s.tx(15, kind);
            s.quiet(100);
        }
    }
}

/// The receiver forgets the last MessageID, the sender goes on counting
/// (§7.32.1.2).
#[test]
fn a_swap_resets_only_the_received_message_id() {
    let mut s = swapping(PowerRole::Source);
    let sent = Cell::new(0);
    s.after(50, |op| match op {
        Op::Tx(PS_RDY, _, id) => {
            sent.set(*id);
            true
        }
        _ => false,
    });
    s.advance(1);
    s.partner_swaps();
    s.control(PS_RDY);
    s.advance(30);
    // The partner may count from anywhere.
    s.id.set((s.id.get() + 7) % 8);
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.after(
        5,
        |op| matches!(op, Op::Tx(REQUEST, _, id) if *id == (sent.get() + 1) % 8),
    );
}

/// The partner repeats the PS_RDY that ended the swap if it missed the GoodCRC,
/// after the receiver has forgotten its MessageID (§7.32.1.3).
#[test]
fn a_repeated_ps_rdy_is_not_a_new_message() {
    let mut s = swapping(PowerRole::Source);
    s.tx(50, PS_RDY);
    s.partner_swaps();
    s.control(PS_RDY);
    s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
    s.id.set((s.id.get() + 7) % 8);
    s.control(PS_RDY);
    s.quiet(30);
    s.negotiate_as_sink();
}

// ---- As a sink, for the role of a source (Table 7.4) ----

#[test]
fn a_sink_tells_what_it_could_supply() {
    let mut s = sink(Port {
        pdp: Cell::new(Mw(27_000)),
        ..Port::default()
    });
    let five = OFFER_5V & 0xf_ffff;
    // 9 V, 3 A, and 5 V to 11 V, 3 A
    let (nine, pps) = (0x2_d12c, 0xc0dc_323c);
    let mut ask = |offered: &[u32], kind: u8, answer: u8| {
        s.offer.set(offer(offered));
        s.control(kind);
        s.tx(15, answer);
        s.advance(100);
        s.words.take()
    };
    let caps = ask(&[five, nine, pps], GET_SOURCE_CAP, SOURCE_CAPS);
    assert_eq!(caps, [OFFER_5V, nine, pps]);
    // A source must not offer nothing (§7.9.1.5), so the last offer stays.
    let caps = ask(&[five & !0x3ff], GET_SOURCE_CAP, SOURCE_CAPS);
    assert_eq!(caps, [OFFER_5V, nine, pps]);
    let caps = ask(&[five, nine], GET_SOURCE_CAP, SOURCE_CAPS);
    assert_eq!(caps, [OFFER_5V, nine]);
    // 27 W Maximum, Present and Reported PDP; a Guaranteed Capability Port.
    let info = ask(&[five, nine, pps], GET_SOURCE_INFO, SOURCE_INFO);
    // The second object has Maximum and Guaranteed PDP in steps of 0.5 W.
    assert_eq!(info, [1 << 31 | 0x1b_1b1b, 1 << 31 | 54 << 9 | 54]);
    drop(s);
    // Nobody knows yet whether the partner could use AVS, so it is shown too:
    // 9 V to 15 V with 3 A.
    let mut s = sink(Port {
        pdp: Cell::new(Mw(45_000)),
        ..Port::default()
    });
    let fifteen = 300 << 10 | 300;
    let avs = 3 << 30 | 2 << 28 | 300 << 10;
    s.offer.set(offer(&[five, nine, fifteen, avs]));
    s.control(GET_SOURCE_CAP);
    s.tx(15, SOURCE_CAPS);
    assert_eq!(s.words.take(), [OFFER_5V, nine, fifteen, avs]);
    drop(s);
    // The extended capabilities do not exist in PD 2.0.
    let mut s = sink(Port {
        revision: Cell::new(SpecRevision::Rev2),
        ..Port::default()
    });
    for kind in [GET_SOURCE_CAP_EXTENDED, GET_SOURCE_INFO] {
        s.control(kind);
        s.tx(15, REJECT);
    }
}

// ---- Data Reset without VCONN_Swap (§§7.1.2, 4.6) ----

/// The DFP ends up as the VCONN Source, so it has to be able to become that, and
/// to hand VCONN over at other times (Table 7.4).
#[test]
fn a_data_reset_needs_a_port_that_can_swap_vconn() {
    let port = || Port {
        data_reset: Cell::new(true),
        ..Port::default()
    };
    for role in ROLES {
        let mut s = Session::new(port(), NONE, role);
        s.poll();
        assert!(matches!(s.exit, Some(Err(Error::InvalidConfig))));
        drop(s);
        let mut s = Session::on::<true>(port(), NONE, role);
        match role {
            PowerRole::Source => {
                s.after(20, |op| *op == Op::VbusOn);
                s.tx(300, SOURCE_CAPS);
                s.negotiate_as_source();
            }
            PowerRole::Sink => {
                s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
                s.negotiate_as_sink();
            }
        }
        s.control(DATA_RESET);
        s.tx(15, ACCEPT);
    }
}

// ---- VCONN and the cable after a swap ----

impl Session {
    /// The partner starts and completes a PR_Swap that makes this port the
    /// source. Its first offer is out.
    fn become_source(&mut self) {
        self.control(PR_SWAP);
        self.tx(15, ACCEPT);
        self.advance(40);
        self.partner_swaps();
        self.control(PS_RDY);
        self.tx(20, PS_RDY);
        self.tx(260, SOURCE_CAPS);
    }
}

/// tAMSRepeat (§7.4.5): what the engine asks to prepare a Fast Role Swap and what
/// the application asks is the same.
#[test]
fn a_refused_vconn_swap_is_not_repeated_by_command() {
    for answer in [WAIT, REJECT] {
        let mut s = asked::<true>(&[NEEDS_1A5]);
        s.tx(15, VCONN_SWAP);
        s.control(answer);
        s.poll();
        s.sink_command.set(Some(pd_sink::Command::SwapVconn));
        let again = s.tx(300, VCONN_SWAP);
        assert!(again >= 100, "{answer}: {again} ms");
    }
}

/// §7.4.5: PR_Swap is the same AMS in both power roles. Only the message counts.
#[test]
fn the_wait_after_a_refusal_survives_a_power_role_swap() {
    let mut s = source(Port::default(), NONE);
    (s.source_command).set(Some(pd_source::Command::SwapPowerRole));
    s.tx(50, PR_SWAP);
    s.control(REJECT);
    s.poll();
    let refused = now();
    // The partner has a different opinion, and it is quick.
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s.tx(50, PS_RDY);
    s.partner_swaps();
    s.control(PS_RDY);
    s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.control(ACCEPT);
    s.advance(1);
    s.control(PS_RDY);
    s.poll();
    assert!(now() - refused < 60, "{} ms", now() - refused);
    (s.sink_command).set(Some(pd_sink::Command::SwapPowerRole));
    s.tx(120, GET_SINK_CAP);
    s.frame(SINK_CAPS, &[NEEDS_1A5]);
    s.tx(120, PR_SWAP);
    assert!(now() - refused >= 100, "{} ms", now() - refused);
}

/// The same if the application of the sink was refused, and then the engine of the
/// source wants to know the same: which supplies the partner can use.
#[test]
fn a_new_source_does_not_repeat_a_refused_question() {
    for fast in [false, true] {
        let rating = pd_source::Rating {
            maximum: Mw(27_000),
            guaranteed: Mw(27_000),
            present: Mw(27_000),
            avs: false,
            pps: true,
            epr: false,
        };
        let mut s = sink(Port {
            pdp: Cell::new(Mw(27_000)),
            offer: Cell::new(Offer::standard(rating).unwrap()),
            fast_swap: Cell::new(true),
            ..Port::default()
        });
        s.advance(100);
        let ask = pd_sink::Command::GetSinkCapabilitiesExtended;
        s.sink_command.set(Some(ask));
        s.tx(15, GET_SINK_CAP_EXTENDED);
        s.control(NOT_SUPPORTED);
        s.poll();
        let refused = now();
        if fast {
            s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
            s.tx(15, FR_SWAP);
            s.control(ACCEPT);
        } else {
            s.control(PR_SWAP);
            s.tx(15, ACCEPT);
        }
        s.advance(2);
        s.partner_swaps();
        s.control(PS_RDY);
        s.tx(20, PS_RDY);
        s.tx(260, SOURCE_CAPS);
        s.frame(REQUEST, &[1 << 28 | 100 << 10 | 100]);
        s.tx(15, ACCEPT);
        s.tx(330, PS_RDY);
        assert!(now() - refused < 90, "{} ms", now() - refused);
        s.tx(120, GET_SINK_CAP_EXTENDED);
        assert!(now() - refused >= 100, "{} ms", now() - refused);
    }
}

/// §7.31.4.4: the UFP waits 500 ms, no matter what its power role is.
#[test]
fn the_wait_for_vconn_survives_a_power_role_swap() {
    let mut s = Session::on::<true>(Port::default(), NONE, PowerRole::Sink);
    s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
    s.negotiate_as_sink();
    s.sink_command.set(Some(pd_sink::Command::SwapVconn));
    s.tx(15, VCONN_SWAP);
    s.control(ACCEPT);
    s.after(50, |op| *op == Op::Vconn(true));
    s.tx(5, PS_RDY);
    s.advance(5);
    s.control(VCONN_SWAP);
    s.tx(15, ACCEPT);
    s.control(PS_RDY);
    s.after(5, |op| *op == Op::Vconn(false));
    let lost = now();
    s.become_source();
    s.frame(REQUEST, &[1 << 28 | 100 << 10 | 100]);
    s.tx(15, ACCEPT);
    s.tx(330, PS_RDY);
    let refused = Op::Source(pd_source::Event::InvalidCommand);
    s.source_command.set(Some(pd_source::Command::SwapVconn));
    s.after(5, |op| *op == refused);
    s.advance(lost + 490 - now());
    s.source_command.set(Some(pd_source::Command::SwapVconn));
    s.after(5, |op| *op == refused);
    s.advance(lost + 501 - now());
    s.source_command.set(Some(pd_source::Command::SwapVconn));
    s.tx(60, VCONN_SWAP);
}

fn epr_port() -> Port {
    let raw = SourcePdo::from_raw;
    let spr = [OFFER_5V & 0xf_ffff, 0x0002_d12c, 0x0004_b12c, 0x0006_41f4].map(raw);
    let epr = [0x0008_c1f4, 0xd230_968c].map(raw);
    Port {
        pdp: Cell::new(Mw(140_000)),
        marked: Cell::new(true),
        offer: Cell::new(Offer::new(&spr, &epr).unwrap()),
        ..Port::default()
    }
}

/// §7.31.18.4: within two seconds of the first contract, "the time needed for
/// the VCONN Swap" included.
#[test]
fn a_new_epr_source_takes_vconn_to_discover_the_cable() {
    let mut s = Session::on::<true>(epr_port(), NONE, PowerRole::Sink);
    s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
    s.negotiate_as_sink();
    s.become_source();
    s.frame(REQUEST, &[1 << 28 | 1 << 22 | 100 << 10 | 100]);
    s.tx(15, ACCEPT);
    s.tx(330, PS_RDY);
    let swap = |op: &Op| matches!(op, Op::Tx(VCONN_SWAP, ..));
    // The sink wants to wait: ask again, but not before tAMSRepeat.
    s.after(100, swap);
    s.control(WAIT);
    let again = s.after(300, swap);
    assert!(again >= 100, "{again} ms");
    s.control(ACCEPT);
    s.after(50, |op| *op == Op::Vconn(true));
    s.after(5, |op| matches!(op, Op::Tx(PS_RDY, ..)));
}

// ---- Fast Role Swap (§§9.2.20.5, 9.2.20.6, chapter 10) ----

/// §7.31.3.3: tFirstSourceCap starts when VBUS reaches vSafe5V, and in a Fast
/// Role Swap that is before the messages. A silent plug must not use it up.
#[test]
fn the_first_offer_after_a_fast_swap_counts_from_vbus() {
    let port = epr_port();
    port.fast_swap.set(true);
    let mut s = Session::on::<true>(port, NONE, PowerRole::Sink);
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.control(ACCEPT);
    s.advance(30);
    s.control(PS_RDY);
    s.tx(15, GET_SINK_CAP);
    s.frame(SINK_CAPS, &[NEEDS_1A5]);
    // The new source will need VCONN.
    s.tx(15, VCONN_SWAP);
    s.control(ACCEPT);
    s.after(50, |op| *op == Op::Vconn(true));
    s.tx(5, PS_RDY);
    s.after(5, |op| *op == Op::Watch(true));
    s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
    s.after(1, |op| *op == Op::VbusOn);
    let on = now() + s.vbus_ms.get();
    s.tx(15, FR_SWAP);
    s.advance(14);
    s.control(ACCEPT);
    s.advance(14);
    s.partner_swaps();
    s.control(PS_RDY);
    s.tx(15, PS_RDY);
    s.tx(250, SOURCE_CAPS);
    assert!(now() - on <= 250, "{} ms", now() - on);
}

/// §10.4.2: "If any Unexpected Message is received by either the Source or the
/// Sink, the recipient Shall go to ErrorRecovery", until there is a contract.
#[test]
fn a_fast_swap_is_not_over_before_the_first_contract() {
    let taken_over = || {
        let mut s = signaled();
        s.tx(15, FR_SWAP);
        s.control(ACCEPT);
        s.advance(5);
        s.partner_swaps();
        s.control(PS_RDY);
        s.tx(15, PS_RDY);
        s
    };
    let handed_over = || {
        let mut s = powerless(Port::default());
        s.control(FR_SWAP);
        s.tx(15, ACCEPT);
        s.tx(15, PS_RDY);
        s.partner_swaps();
        s.control(PS_RDY);
        s.advance(1);
        s
    };
    let mut s = taken_over();
    s.control(GET_REVISION);
    s.swap_failed(0..=1);
    drop(s);
    let mut s = taken_over();
    s.tx(250, SOURCE_CAPS);
    s.control(GET_REVISION);
    s.swap_failed(0..=1);
    drop(s);
    let mut s = handed_over();
    s.control(GET_REVISION);
    s.swap_failed(0..=1);
    drop(s);
    // Soft_Reset fits into any state (§§9.2.5.1.2, 9.2.5.2.2).
    let mut s = taken_over();
    s.tx(250, SOURCE_CAPS);
    s.id.set(0);
    s.control(SOFT_RESET);
    s.tx(15, ACCEPT);
    s.tx(250, SOURCE_CAPS);
    s.frame(REQUEST, &[1 << 28 | 100 << 10 | 100]);
    s.tx(15, ACCEPT);
    s.tx(330, PS_RDY);
    // Now it is over, and the port knows its manners again.
    s.advance(150);
    s.log.borrow_mut().clear();
    s.control(GET_REVISION);
    s.tx(15, REVISION);
    drop(s);
    let mut s = handed_over();
    s.negotiate_as_sink();
    s.control(GET_REVISION);
    s.tx(15, REVISION);
}

/// That includes answers that may come at any time in a contract.
#[test]
fn a_late_answer_ends_a_fast_swap_as_well() {
    let mut s = signaled();
    s.tx(15, FR_SWAP);
    s.control(ACCEPT);
    s.advance(5);
    s.partner_swaps();
    s.control(PS_RDY);
    s.tx(15, PS_RDY);
    s.tx(250, SOURCE_CAPS);
    s.security_response();
    s.swap_failed(0..=1);
    drop(s);
    let mut s = powerless(Port::default());
    s.control(FR_SWAP);
    s.tx(15, ACCEPT);
    s.tx(15, PS_RDY);
    s.partner_swaps();
    s.control(PS_RDY);
    s.advance(1);
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.security_response();
    s.swap_failed(0..=1);
}

/// After a Hard Reset both ports start again, and so do the usual rules.
#[test]
fn a_hard_reset_ends_the_rules_of_a_fast_swap() {
    let mut s = powerless(Port::default());
    s.control(FR_SWAP);
    s.tx(15, ACCEPT);
    s.tx(15, PS_RDY);
    s.partner_swaps();
    s.control(PS_RDY);
    s.advance(1);
    s.rx.borrow_mut().push_back(Err(RxError::HardReset));
    s.after(1, |op| *op == Op::Sink(pd_sink::Event::HardReset));
    s.id.set(0);
    s.advance(100);
    // The source is the DFP again (§7.1.3).
    s.partner.set(Roles::SOURCE);
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.control(GET_REVISION);
    s.tx(15, SOFT_RESET);
}

fn ready_sink() -> Session {
    let mut s = Session::new(
        Port {
            fast_swap: Cell::new(true),
            ..Port::default()
        },
        NONE,
        PowerRole::Sink,
    );
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.control(ACCEPT);
    s.advance(30);
    s.control(PS_RDY);
    s.tx(15, 8);
    s.frame(SINK_CAPS, &[NEEDS_1A5]);
    s.after(5, |op| *op == Op::Watch(true));
    s.after(1, |op| *op == Op::Power(PowerEvent::FastSwapReady(true)));
    s
}

/// The sink has asked for the partner's needs and got `answer`.
fn asked<const VCONN: bool>(answer: &[u32]) -> Session {
    let port = Port {
        fast_swap: Cell::new(true),
        ..Port::default()
    };
    let mut s = Session::on::<VCONN>(port, NONE, PowerRole::Sink);
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.control(ACCEPT);
    s.advance(30);
    s.control(PS_RDY);
    s.tx(15, GET_SINK_CAP);
    if !answer.is_empty() {
        s.frame(SINK_CAPS, answer);
    }
    s
}

/// Play a source for 20 s. Offers follow a Hard Reset, PS_RDY follows an Accept.
/// `react` answers all the rest. Returns the number of Hard Resets.
fn resets_in_20_s(s: &mut Session, react: impl Fn(&Session, &Op)) -> usize {
    let mut resets = 0;
    let (mut offer, mut ready) = (Some(50), None);
    for now in 0..20_000 {
        s.advance(1);
        let log: Vec<_> = s.log.borrow_mut().drain(..).collect();
        for (_, op) in log {
            react(s, &op);
            match op {
                Op::Tx(REQUEST, ..) => ready = Some(now + 30),
                Op::HardReset => {
                    resets += 1;
                    s.id.set(0);
                    s.partner.set(Roles::SOURCE);
                    (offer, ready) = (Some(now + 100), None);
                }
                _ => {}
            }
        }
        if offer.take_if(|at| *at == now).is_some() {
            s.frame(SOURCE_CAPS, &[OFFER_5V]);
        }
        if ready.take_if(|at| *at == now).is_some() && s.supplies.get() {
            s.control(PS_RDY);
        }
    }
    assert!(s.exit.is_none(), "{:?}", s.exit);
    resets
}

/// The source does not know VCONN_Swap, so VCONN is up to this port (§7.13), which
/// fails every time.
#[test]
fn a_sink_that_cannot_supply_vconn_does_not_go_round_in_circles() {
    let port = Port {
        fast_swap: Cell::new(true),
        ..Port::default()
    };
    let mut s = Session::on::<true>(port, NONE, PowerRole::Sink);
    let resets = resets_in_20_s(&mut s, |s, op| {
        s.vconn_fails.set(true);
        match op {
            Op::Tx(REQUEST, ..) => s.control(ACCEPT),
            Op::Tx(GET_SINK_CAP, ..) => s.frame(SINK_CAPS, &[NEEDS_1A5]),
            Op::Tx(VCONN_SWAP, ..) => s.control(NOT_SUPPORTED),
            _ => {}
        }
    });
    assert_eq!(resets, 1);
}

/// A source without power to spare may refuse the first Request and wait for
/// better times (§9.2.3.13). It is not silent, and a Hard Reset does not help.
#[test]
fn a_source_that_refuses_everything_is_left_in_peace() {
    for refusal in [REJECT, WAIT] {
        let mut s = Session::new(Port::default(), NONE, PowerRole::Sink);
        s.supplies.set(false);
        let refuse = |s: &Session, op: &Op| {
            if matches!(op, Op::Tx(REQUEST, ..)) {
                s.control(refusal);
            }
        };
        assert_eq!(resets_in_20_s(&mut s, refuse), 3);
        // Better times.
        s.negotiate_as_sink();
        // From here on it counts anew.
        s.sink_command.set(Some(pd_sink::Command::HardReset));
        assert_eq!(resets_in_20_s(&mut s, refuse), 4);
    }
}

/// Without VCONN it is ready all the same. The attempt costs a Hard Reset, so
/// there is only one.
#[test]
fn a_sink_whose_vconn_fails_is_ready_without() {
    let mut s = asked::<true>(&[NEEDS_1A5]);
    s.tx(15, VCONN_SWAP);
    s.vconn_fails.set(true);
    s.control(ACCEPT);
    s.after(5, |op| *op == Op::HardReset);
    s.id.set(0);
    s.advance(100);
    s.partner.set(Roles::SOURCE);
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.control(ACCEPT);
    s.advance(30);
    s.control(PS_RDY);
    s.tx(15, GET_SINK_CAP);
    s.frame(SINK_CAPS, &[NEEDS_1A5]);
    s.after(1, |op| *op == Op::Watch(true));
    s.quiet(1_000);
}

/// The application was faster than the engine.
#[test]
fn a_sink_that_has_vconn_by_now_is_ready() {
    let mut s = asked::<true>(&[NEEDS_1A5]);
    s.tx(15, VCONN_SWAP);
    s.control(WAIT);
    s.quiet(150);
    s.sink_command.set(Some(pd_sink::Command::SwapVconn));
    s.tx(15, VCONN_SWAP);
    s.control(ACCEPT);
    s.after(50, |op| *op == Op::Vconn(true));
    s.tx(5, PS_RDY);
    s.after(500, |op| *op == Op::Watch(true));
    s.quiet(1_000);
}

/// There is no time for a VCONN_Swap during the Fast Role Swap (§10.3).
#[test]
fn a_sink_takes_vconn_before_it_is_ready() {
    let armed = |op: &Op| *op == Op::Watch(true);
    let mut s = asked::<true>(&[NEEDS_1A5]);
    s.tx(15, VCONN_SWAP);
    // "Wait", silence, and another message after the time for the answer put
    // it off.
    for answer in [Some(WAIT), None, Some(GET_REVISION)] {
        if answer == Some(GET_REVISION) {
            MockDriver::get().advance(Duration::from_millis(40));
        }
        answer.iter().for_each(|kind| s.control(*kind));
        if answer == Some(GET_REVISION) {
            s.tx(15, REVISION);
        }
        s.quiet(450);
        assert!(!s.log.borrow().iter().any(|(_, op)| armed(op)));
        s.tx(100, VCONN_SWAP);
    }
    s.control(ACCEPT);
    s.after(50, |op| *op == Op::Vconn(true));
    s.tx(5, PS_RDY);
    s.after(1, armed);
    // As the new source it leaves an unmarked cable alone, VCONN or not.
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s.partner_swaps();
    s.control(PS_RDY);
    s.tx(20, PS_RDY);
    s.tx(250, SOURCE_CAPS);
    s.negotiate_as_source();
    s.quiet(300);
    drop(s);
    // The present VCONN Source keeps it. That is no obstacle.
    for answer in [REJECT, NOT_SUPPORTED] {
        let mut s = asked::<true>(&[NEEDS_1A5]);
        s.tx(15, VCONN_SWAP);
        s.control(answer);
        s.after(30, armed);
    }
}

/// Without a usable answer there is no Fast Role Swap, and no second question.
#[test]
fn a_partner_is_asked_only_once_what_it_needs() {
    // The first object of a sink is a fixed supply, this one is a battery.
    for answer in [[].as_slice(), &[1 << 30 | 100 << 20 | 100 << 10 | 20]] {
        let mut s = asked::<false>(answer);
        s.quiet(2_000);
        let log = s.log.borrow();
        assert!(!log.iter().any(|(_, op)| *op == Op::Watch(true)));
    }
}

fn signaled() -> Session {
    let mut s = ready_sink();
    s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
    s.after(1, |op| *op == Op::Power(PowerEvent::FastSwapping));
    s
}

/// A sink that is ready for the signal and supplies VCONN. It could reset the data
/// connection, too.
fn vconn_source() -> Session {
    let port = Port {
        data_reset: Cell::new(true),
        fast_swap: Cell::new(true),
        ..Port::default()
    };
    let mut s = Session::on::<true>(port, NONE, PowerRole::Sink);
    s.frame(SOURCE_CAPS, &[OFFER_5V]);
    s.tx(15, REQUEST);
    s.control(ACCEPT);
    s.advance(30);
    s.control(PS_RDY);
    s.tx(15, GET_SINK_CAP);
    s.frame(SINK_CAPS, &[NEEDS_1A5]);
    s.tx(15, VCONN_SWAP);
    s.control(ACCEPT);
    s.tx(60, PS_RDY);
    s.after(1, |op| *op == Op::Watch(true));
    s
}

#[test]
fn a_ready_sink_takes_over() {
    let mut s = signaled();
    // The supply starts at once, FR_Swap follows within tFRSwapInit.
    assert_eq!(s.after(0, |op| *op == Op::VbusOn), 0);
    assert!(s.tx_as(15, FR_SWAP, PowerRole::Sink) <= 15);
    s.control(ACCEPT);
    s.quiet(300);
    s.partner_swaps();
    s.control(PS_RDY);
    let source = Roles {
        power: PowerRole::Source,
        data: DataRole::Ufp,
    };
    s.after(1, |op| *op == Op::Role(source));
    // tFRSwapComplete
    assert!(s.tx_as(15, PS_RDY, PowerRole::Source) <= 15);
    s.after(1, |op| {
        *op == Op::Power(PowerEvent::Role(PowerRole::Source))
    });
    let took = s.tx(250, SOURCE_CAPS);
    assert!(took >= 20, "{took}");
}

/// The PHY reports the signal only once, from whichever call comes first. That can
/// also be one that sends a reset.
#[test]
fn a_signal_just_before_a_reset_is_not_lost() {
    let mut s = ready_sink();
    s.signal_at_reset.set(true);
    s.sink_command.set(Some(pd_sink::Command::HardReset));
    s.tx(15, FR_SWAP);
    s.control(ACCEPT);
    s.quiet(5);
    drop(s);

    // The sink becomes DFP and VCONN Source. Its plug does not answer.
    let mut s = asked::<true>(&[NEEDS_1A5]);
    s.marked.set(true);
    s.tx(15, VCONN_SWAP);
    s.control(ACCEPT);
    s.tx(60, PS_RDY);
    s.after(1, |op| *op == Op::Watch(true));
    s.control(DR_SWAP);
    s.tx(15, ACCEPT);
    s.partner.set(Roles {
        data: DataRole::Ufp,
        ..Roles::SOURCE
    });
    s.signal_at_reset.set(true);
    s.sink_command.set(Some(pd_sink::Command::DiscoverCable));
    s.tx(80, FR_SWAP);
    assert!(!s.signal_at_reset.get());
    s.control(ACCEPT);
    s.quiet(5);
}

/// A Fast Role Swap is no way out of a Data Reset, not even if the application asks
/// for a Hard Reset and the signal is faster.
#[test]
fn a_signal_during_a_data_reset_ends_in_error_recovery() {
    for (request, by_command) in [
        ("sent", true),
        ("sent", false),
        ("accepted", true),
        ("accepted", false),
        ("received", true),
        ("received", false),
    ] {
        let port = Port {
            data_reset: Cell::new(true),
            fast_swap: Cell::new(true),
            ..Port::default()
        };
        let mut s = Session::on::<true>(port, NONE, PowerRole::Sink);
        s.frame(SOURCE_CAPS, &[OFFER_5V]);
        s.tx(15, REQUEST);
        s.control(ACCEPT);
        s.advance(30);
        s.control(PS_RDY);
        s.tx(15, GET_SINK_CAP);
        s.frame(SINK_CAPS, &[NEEDS_1A5]);
        s.tx(15, VCONN_SWAP);
        s.control(ACCEPT);
        s.tx(60, PS_RDY);
        s.after(1, |op| *op == Op::Watch(true));
        if request == "received" {
            s.control(DATA_RESET);
            s.tx(15, ACCEPT);
        } else {
            s.sink_command.set(Some(pd_sink::Command::ResetData));
            s.tx(15, DATA_RESET);
        }
        if request == "accepted" {
            s.control(ACCEPT);
            s.advance(3);
        }
        if by_command {
            s.signal_at_reset.set(true);
            s.sink_command.set(Some(pd_sink::Command::HardReset));
        } else {
            s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
        }
        let (_, error) = s.error(5);
        let failed = matches!(error, Error::Sink(pd_sink::Error::DataResetFailed));
        assert!(failed, "{request} {by_command}: {error:?}");
    }
}

/// The same for a source whose hardware signals by itself.
#[test]
fn an_own_signal_during_a_data_reset_ends_in_error_recovery() {
    for (accepted, by_command) in [(false, false), (false, true), (true, false), (true, true)] {
        let port = Port {
            data_reset: Cell::new(true),
            ..Port::default()
        };
        let mut s = Session::on::<true>(port, FrsCurrent::Current1A5, PowerRole::Source);
        s.after(20, |op| *op == Op::VbusOn);
        s.tx(300, SOURCE_CAPS);
        s.negotiate_as_source();
        s.source_command.set(Some(pd_source::Command::ResetData));
        s.tx(30, DATA_RESET);
        if accepted {
            s.control(ACCEPT);
            s.advance(3);
        }
        if by_command {
            s.signal_at_reset.set(true);
            s.source_command.set(Some(pd_source::Command::HardReset));
        } else {
            s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
        }
        let (_, error) = s.error(5);
        let failed = matches!(error, Error::Source(pd_source::Error::DataResetFailed));
        assert!(failed, "{accepted} {by_command}: {error:?}");
    }
}

/// Afterwards the signal counts again.
#[test]
fn a_fast_role_swap_works_after_a_data_reset() {
    const DATA_RESET_COMPLETE: u8 = 15;
    for end in ["refused", "complete", "Hard Reset"] {
        let port = Port {
            data_reset: Cell::new(true),
            fast_swap: Cell::new(true),
            ..Port::default()
        };
        let mut s = Session::on::<true>(port, NONE, PowerRole::Sink);
        let contract = |s: &mut Session| {
            s.frame(SOURCE_CAPS, &[OFFER_5V]);
            s.tx(15, REQUEST);
            s.control(ACCEPT);
            s.advance(30);
            s.control(PS_RDY);
            s.tx(15, GET_SINK_CAP);
            s.frame(SINK_CAPS, &[NEEDS_1A5]);
            s.tx(15, VCONN_SWAP);
            s.control(ACCEPT);
            s.tx(60, PS_RDY);
            s.after(1, |op| *op == Op::Watch(true));
        };
        contract(&mut s);
        if end == "refused" {
            s.sink_command.set(Some(pd_sink::Command::ResetData));
            s.tx(15, DATA_RESET);
            s.control(NOT_SUPPORTED);
        } else {
            s.control(DATA_RESET);
            s.tx(15, ACCEPT);
            s.tx(15, PS_RDY);
            if end == "complete" {
                s.control(DATA_RESET_COMPLETE);
            } else {
                s.rx.borrow_mut().push_back(Err(RxError::HardReset));
                s.id.set(0);
                s.partner.set(Roles::SOURCE);
                s.advance(1_000);
                contract(&mut s);
            }
        }
        s.advance(5);
        s.signal_at_reset.set(true);
        s.sink_command.set(Some(pd_sink::Command::HardReset));
        s.tx(15, FR_SWAP);
    }
}

/// The cable was pulled while the sink watched for the signal. Rd then pulls CC low,
/// which looks like it. That is none of the next attachment's business.
#[test]
fn the_watch_ends_with_the_attachment() {
    for role in ROLES {
        let s = Session::new(Port::default(), NONE, role);
        let log = s.log.borrow();
        assert_eq!(log.first().map(|(_, op)| op), Some(&Op::Watch(false)));
    }
}

/// The signal comes while VCONN changes hands, or just before the Hard Reset because
/// that has failed. Nobody knows whether this port supplies VCONN, so it switches it
/// off, and leaves the plug alone.
#[test]
fn a_signal_during_a_vconn_swap_leaves_no_doubt() {
    let vconn = |on| move |op: &Op| *op == Op::Vconn(on);
    let told = |on| move |op: &Op| *op == Op::Sink(pd_sink::Event::VconnSource(on));
    for case in [
        "fails",
        "late",
        "signal",
        "signal before PS_RDY",
        "signal when off",
    ] {
        let port = Port {
            fast_swap: Cell::new(true),
            marked: Cell::new(true),
            ..Port::default()
        };
        let mut s = Session::on::<true>(port, NONE, PowerRole::Sink);
        // From here on, nobody may talk to the plug.
        s.marked.set(false);
        s.frame(SOURCE_CAPS, &[OFFER_5V]);
        s.tx(15, REQUEST);
        s.control(ACCEPT);
        s.advance(30);
        s.control(PS_RDY);
        s.tx(15, GET_SINK_CAP);
        s.frame(SINK_CAPS, &[NEEDS_1A5]);
        s.tx(15, VCONN_SWAP);
        match case {
            "fails" => s.vconn_fails.set(true),
            "late" => s.vconn_ms.set(60),
            "signal" => s.signal_at_vconn.set(true),
            "signal before PS_RDY" => s.vconn_ms.set(5),
            _ => {}
        }
        s.signal_at_reset.set(matches!(case, "fails" | "late"));
        let mut taken = None;
        s.control(ACCEPT);
        if case == "signal before PS_RDY" {
            s.advance(3);
            s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
        }
        if case == "signal when off" {
            s.tx(60, PS_RDY);
            s.after(1, told(true));
            s.control(VCONN_SWAP);
            s.tx(15, ACCEPT);
            s.signal_at_vconn.set(true);
            s.control(PS_RDY);
            taken = Some(now());
            s.after(5, told(false));
        }
        s.tx(80, FR_SWAP);
        // tVconnSourceOff is 25 ms, but PS_RDY has only 15 (tFRSwapComplete).
        s.vconn_ms.set(24);
        s.control(ACCEPT);
        s.advance(1);
        s.partner_swaps();
        s.control(PS_RDY);
        s.tx(15, PS_RDY);
        s.after(25, vconn(false));
        s.after(1, told(false));
        s.tx(250, SOURCE_CAPS);
        s.frame(REQUEST, &[1 << 28 | 100 << 10 | 100]);
        s.tx(15, ACCEPT);
        s.tx(330, PS_RDY);
        match taken {
            Some(taken) => s.wants_vconn_after(taken),
            None => s.advance(500),
        }
        assert!(s.exit.is_none(), "{case}");
    }
}

/// The same for a message that waits for the end of an exchange.
#[test]
fn a_message_that_was_set_aside_does_not_outlive_the_signal() {
    let mut s = ready_sink();
    s.sink_command.set(Some(pd_sink::Command::GetRevision));
    s.tx(15, GET_REVISION);
    s.security_response();
    s.poll();
    s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
    s.tx(15, FR_SWAP);
    s.control(ACCEPT);
    s.advance(5);
    s.partner_swaps();
    s.control(PS_RDY);
    s.tx(15, PS_RDY);
    s.tx(250, SOURCE_CAPS);
    s.frame(REQUEST, &[1 << 28 | 100 << 10 | 100]);
    s.tx(15, ACCEPT);
    s.tx(330, PS_RDY);
    s.advance(200);
    let used = |op: &Op| matches!(op, Op::Tx(NOT_SUPPORTED, ..) | Op::Payload);
    assert!(!s.log.borrow().iter().any(|(_, op)| used(op)));
}

/// §10.4: the signal voids what came before it, whatever it is. The GoodCRC may end
/// shortly after the signal.
#[test]
fn a_message_from_before_the_signal_is_ignored() {
    let send = |s: &Session, what| match what {
        "malformed" => s.rx.borrow_mut().push_back(Ok(vec![0x82])),
        "without objects" => s.control(REQUEST & 0x1f),
        "chunk" => s.security_response(),
        "Soft_Reset" => s.control(SOFT_RESET),
        _ => s.control(GET_REVISION),
    };
    for what in [
        "malformed",
        "without objects",
        "chunk",
        "Soft_Reset",
        "query",
    ] {
        for age in [0, 2] {
            // The new source reads it only after 1 ms, with FR_Swap on the way.
            let mut s = signaled();
            s.rx_ages_ms.borrow_mut().push_back(age + 1);
            send(&s, what);
            s.tx(15, FR_SWAP);
            s.control(ACCEPT);
            s.quiet(5);
            assert!(s.exit.is_none(), "{what}, {age} ms");
            drop(s);
            let mut s = powerless(Port::default());
            s.rx_ages_ms.borrow_mut().push_back(age);
            send(&s, what);
            s.poll();
            s.quiet(5);
            s.control(FR_SWAP);
            s.tx(15, ACCEPT);
        }
    }
}

/// The hardware may signal by itself, whatever the engine is doing. FR_Swap may be
/// there before the engine knows.
#[test]
fn the_hardware_may_signal_by_itself() {
    let states = ["idle", "waiting", "sending"];
    let cases = [(2, 1), (2, 2), (1, 2)].map(|times| states.map(|state| (times, state)));
    for ((signal, answer), state) in cases.into_iter().flatten() {
        let mut s = source(Port::default(), FrsCurrent::Current1A5);
        if state != "idle" {
            s.source_command.set(Some(pd_source::Command::SwapDataRole));
        }
        if state == "waiting" {
            s.tx(30, DR_SWAP);
            s.advance(5);
        }
        s.signal_age_ms.set(signal);
        s.rx_ages_ms.borrow_mut().push_back(answer);
        if state == "sending" {
            s.signal_at.set(Some(DR_SWAP));
        } else {
            s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
        }
        s.after(30, |op| *op == Op::Power(PowerEvent::FastSwapping));
        s.control(FR_SWAP);
        if answer <= signal {
            s.tx(1, ACCEPT);
        } else {
            // This one was no answer.
            s.swap_failed(45..=49);
        }
    }
}

/// The report comes from whichever call is under way, only once. If that sends a Hard
/// Reset or tries VCONN again, the swap still follows.
#[test]
fn the_hardware_may_signal_before_a_reset_or_while_vconn_comes_up() {
    let mut s = source(Port::default(), FrsCurrent::Current1A5);
    s.signal_at_reset.set(true);
    s.source_command.set(Some(pd_source::Command::HardReset));
    s.after(1, |op| *op == Op::Power(PowerEvent::FastSwapping));
    s.control(FR_SWAP);
    s.tx(1, ACCEPT);
    drop(s);

    // VCONN may have come on. That ends with the swap, or with a Hard Reset.
    for swaps in [true, false] {
        let mut s = vconn_failed();
        s.signal_at_vconn.set(true);
        s.after(1_500, |op| *op == Op::Power(PowerEvent::FastSwapping));
        assert!(!s.signal_at_vconn.get());
        s.control(FR_SWAP);
        s.tx(1, ACCEPT);
        if !swaps {
            s.rx.borrow_mut().push_back(Err(RxError::HardReset));
        }
        s.after(50, |op| *op == Op::Vconn(false));
        // The application knows that already.
        s.advance(1);
        let log = s.log.borrow();
        let vconn = |op: &Op| matches!(op, Op::Source(pd_source::Event::VconnSource(_)));
        assert!(!log.iter().rev().take(3).any(|(_, op)| vconn(op)));
    }
}

/// A source with a contract and a cable that got no VCONN.
fn vconn_failed() -> Session {
    let port = Port {
        marked: Cell::new(true),
        vconn_fails: Cell::new(true),
        ..Port::default()
    };
    let mut s = Session::on::<true>(port, FrsCurrent::Current1A5, PowerRole::Source);
    s.after(20, |op| *op == Op::VbusOn);
    s.tx(300, SOURCE_CAPS);
    s.negotiate_as_source();
    s
}

/// A Hard Reset ends the contract. The signal cannot save it any more, and must not
/// keep VCONN from being switched off.
#[test]
fn the_hardware_may_signal_during_a_hard_reset() {
    let mut s = vconn_failed();
    s.after(1_500, |op| *op == Op::Vconn(true));
    s.source_command.set(Some(pd_source::Command::HardReset));
    s.after(1, |op| *op == Op::HardReset);
    s.signal_at_vconn.set(true);
    s.after(50, |op| *op == Op::Vconn(false));
    assert!(!s.signal_at_vconn.get());
    s.after(1_200, |op| *op == Op::Vconn(true));
    s.tx(300, SOURCE_CAPS);
}

/// Without a contract nobody answers the signal, whether it comes with VCONN or later.
#[test]
fn an_own_signal_without_a_contract_ends_in_error_recovery() {
    for (with_vconn, after_reset) in [(false, false), (false, true), (true, false), (true, true)] {
        let port = Port {
            marked: Cell::new(true),
            signal_at_vconn: Cell::new(with_vconn && !after_reset),
            ..Port::default()
        };
        let mut s = Session::on::<true>(port, FrsCurrent::Current1A5, PowerRole::Source);
        if after_reset {
            s.tx(300, SOURCE_CAPS);
            s.negotiate_as_source();
            s.source_command.set(Some(pd_source::Command::HardReset));
            s.after(50, |op| *op == Op::Vconn(false));
            s.signal_at_vconn.set(with_vconn);
            s.after(1_200, |op| *op == Op::VbusOn);
        }
        if !with_vconn {
            s.after(20, |op| *op == Op::Vconn(true));
            s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
        }
        let (_, error) = s.error(100);
        let failed = matches!(error, Error::SwapFailed);
        assert!(failed, "{with_vconn} {after_reset}: {error:?}");
        assert!(!s.signal_at_vconn.get());
    }
}

/// The partner has accepted a VCONN_Swap, or this port has, and PS_RDY followed. All
/// that got its GoodCRC just before the signal, but nobody has read it yet: the partner
/// supplies VCONN now, and keeps it for a while.
#[test]
fn what_the_partner_did_before_the_signal_counts_for_vconn() {
    for by_command in [true, false] {
        let mut s = vconn_source();
        if by_command {
            s.sink_command.set(Some(pd_sink::Command::SwapVconn));
            s.tx(15, VCONN_SWAP);
            s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
            s.rx_ages_ms.borrow_mut().extend([3, 2]);
            s.control(ACCEPT);
        } else {
            s.signal_at.set(Some(ACCEPT));
            s.rx_ages_ms.borrow_mut().extend([0, 2]);
            s.control(VCONN_SWAP);
        }
        s.control(PS_RDY);
        let taken = now();
        s.tx(15, FR_SWAP);
        s.control(ACCEPT);
        s.advance(1);
        s.partner_swaps();
        s.control(PS_RDY);
        s.tx(15, PS_RDY);
        s.after(1, |op| *op == Op::Vconn(false));
        s.after(1, |op| *op == Op::Sink(pd_sink::Event::VconnSource(false)));
        s.tx(250, SOURCE_CAPS);
        s.frame(REQUEST, &[1 << 28 | 100 << 10 | 100]);
        s.tx(15, ACCEPT);
        s.tx(330, PS_RDY);
        s.wants_vconn_after(taken);
    }
}

/// The same for a DR_Swap. Everybody has to use the new data role at once.
#[test]
fn what_the_partner_did_before_the_signal_counts_for_the_data_role() {
    let swapped = |s: &Session| {
        let roles = s.partner.get();
        let data = match roles.data {
            DataRole::Dfp => DataRole::Ufp,
            DataRole::Ufp => DataRole::Dfp,
        };
        s.partner.set(Roles { data, ..roles });
    };
    let mut s = ready_sink();
    s.sink_command.set(Some(pd_sink::Command::SwapDataRole));
    s.tx(15, DR_SWAP);
    s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
    s.rx_ages_ms.borrow_mut().push_back(1);
    s.control(ACCEPT);
    swapped(&s);
    s.displaced.set(true);
    s.after(5, |op| {
        *op == Op::Sink(pd_sink::Event::DataRole(DataRole::Dfp))
    });
    let dfp = |kind| move |op: &Op| matches!(op, Op::Tx(sent, roles, _) if *sent == kind && roles.data == DataRole::Dfp);
    s.after(15, dfp(FR_SWAP));
    s.advance(1);
    s.control(ACCEPT);
    s.quiet(5);
    drop(s);

    let mut s = source(Port::default(), FrsCurrent::Current1A5);
    s.source_command.set(Some(pd_source::Command::SwapDataRole));
    s.tx(30, DR_SWAP);
    s.source_command.set(Some(pd_source::Command::FastRoleSwap));
    s.after(1, |op| *op == Op::Power(PowerEvent::FastSwapping));
    s.rx_ages_ms.borrow_mut().push_back(1);
    s.control(ACCEPT);
    swapped(&s);
    s.advance(2);
    s.control(FR_SWAP);
    s.after(1, |op| {
        *op == Op::Source(pd_source::Event::DataRole(DataRole::Ufp))
    });
    s.after(
        15,
        |op| matches!(op, Op::Tx(ACCEPT, roles, _) if roles.data == DataRole::Ufp),
    );
}

/// The same from a plug means nothing for the ports.
#[test]
fn an_old_accept_of_the_plug_does_not_change_the_data_role() {
    let mut s = ready_sink();
    s.sink_command.set(Some(pd_sink::Command::SwapDataRole));
    s.tx(15, DR_SWAP);
    s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
    s.from_plug.set(true);
    s.rx_ages_ms.borrow_mut().push_back(1);
    s.control(ACCEPT);
    s.displaced.set(true);
    s.after(
        15,
        |op| matches!(op, Op::Tx(FR_SWAP, roles, _) if roles.data == DataRole::Ufp),
    );
}

/// The signal has cut a Soft_Reset off. If the source did not get it, it still knows
/// the last MessageID, and if it did, it knows that of the Soft_Reset.
#[test]
fn a_soft_reset_that_the_signal_cuts_off_costs_no_message() {
    for queries in 1..=8 {
        let mut s = ready_sink();
        let last = Cell::new(None);
        for _ in 0..queries {
            s.sink_command.set(Some(pd_sink::Command::GetRevision));
            s.after(15, |op| match op {
                Op::Tx(GET_REVISION, _, id) => {
                    last.set(Some(*id));
                    true
                }
                _ => false,
            });
            s.advance(1);
            s.frame(REVISION, &[0x3310_0000]);
            s.advance(1);
        }
        s.signal_at.set(Some(SOFT_RESET));
        s.control(PS_RDY);
        s.after(15, |op| match op {
            Op::Tx(FR_SWAP, _, id) => {
                assert!(*id != 0 && Some(*id) != last.get(), "#{id}");
                true
            }
            _ => false,
        });
    }
}

/// A Data_Reset that the signal has cut off is none: the swap goes on.
#[test]
fn a_signal_instead_of_a_data_reset_is_a_fast_role_swap() {
    let mut s = vconn_source();
    s.signal_at.set(Some(DATA_RESET));
    s.sink_command.set(Some(pd_sink::Command::ResetData));
    s.tx(15, FR_SWAP);
    s.control(ACCEPT);
    s.quiet(5);
}

/// PS_RDY of the new source also waits for its own supply.
#[test]
fn a_slow_supply_holds_back_ps_rdy() {
    let mut s = ready_sink();
    s.vbus_ms.set(100);
    s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
    s.tx(15, FR_SWAP);
    s.control(ACCEPT);
    s.advance(20);
    s.partner_swaps();
    s.control(PS_RDY);
    s.quiet(60);
    s.tx(30, PS_RDY);
}

#[test]
fn an_unanswered_fr_swap_ends_in_error_recovery() {
    // tSenderResponse
    let mut s = signaled();
    s.tx(15, FR_SWAP);
    s.swap_failed(27..=50);
    drop(s);
    // tPSSourceOff after an SPR contract
    let mut s = signaled();
    s.tx(15, FR_SWAP);
    s.control(ACCEPT);
    s.swap_failed(750..=920);
    drop(s);
    // No GoodCRC, or a refusal.
    let mut s = ready_sink();
    s.unheard.borrow_mut().push(FR_SWAP);
    s.rx.borrow_mut().push_back(Err(RxError::FastRoleSwap));
    s.tx(15, FR_SWAP);
    s.swap_failed(0..=1);
    drop(s);
    for kind in [REJECT, NOT_SUPPORTED, SOFT_RESET] {
        let mut s = signaled();
        s.tx(15, FR_SWAP);
        s.control(kind);
        s.swap_failed(0..=1);
        drop(s);
    }
    // VBUS comes from this port already, so Rd cannot stay.
    let mut s = signaled();
    s.tx(15, FR_SWAP);
    s.rx.borrow_mut().push_back(Err(RxError::HardReset));
    s.swap_failed(0..=1);
}

#[test]
fn the_watch_ends_with_the_role() {
    let mut s = ready_sink();
    s.control(PR_SWAP);
    s.tx(15, ACCEPT);
    s.after(1, |op| *op == Op::Watch(false));
    s.after(1, |op| *op == Op::Power(PowerEvent::FastSwapReady(false)));
    s.after(1, |op| *op == Op::Power(PowerEvent::Swapping));
}

fn powerless(port: Port) -> Session {
    let mut s = source(port, FrsCurrent::Current1A5);
    s.source_command.set(Some(pd_source::Command::FastRoleSwap));
    s.after(1, |op| *op == Op::Power(PowerEvent::FastSwapping));
    s
}

#[test]
fn a_source_signals_that_it_has_lost_its_power() {
    let mut s = powerless(Port::default());
    assert_eq!(s.after(0, |op| *op == Op::Release), 0);
    assert_eq!(s.after(0, |op| *op == Op::Signal), 0);
    s.quiet(10);
    s.control(FR_SWAP);
    assert!(s.tx_as(15, ACCEPT, PowerRole::Source) <= 15);
    let sink = Roles {
        power: PowerRole::Sink,
        data: DataRole::Dfp,
    };
    // tFRSwap5V, from the GoodCRC and VBUS at vSafe5V
    s.after(15, |op| *op == Op::Role(sink));
    s.tx_as(15, PS_RDY, PowerRole::Sink);
    s.partner_swaps();
    s.control(PS_RDY);
    s.after(5, |op| *op == Op::Power(PowerEvent::Role(PowerRole::Sink)));
    s.advance(30);
    s.negotiate_as_sink();
}

/// PS_RDY waits for VBUS at vSafe5V, for tSafe5V (275 ms) at most.
#[test]
fn an_old_source_waits_until_vbus_is_low() {
    for (vbus_ms, works) in [(200, true), (290, false)] {
        let mut s = source(Port::default(), FrsCurrent::Current1A5);
        s.vbus_ms.set(vbus_ms);
        s.source_command.set(Some(pd_source::Command::FastRoleSwap));
        s.poll();
        s.control(FR_SWAP);
        s.tx(15, ACCEPT);
        if works {
            let took = s.tx(300, PS_RDY);
            assert!((190..=215).contains(&took), "{took}");
        } else {
            let (took, error) = s.error(300);
            assert!(
                matches!(error, Error::SupplyTimeout) && took <= 275,
                "{error:?}"
            );
        }
    }
}

/// tFRSResponse is 50 ms from the signal.
#[test]
fn a_signal_without_an_answer_ends_in_error_recovery() {
    let mut s = powerless(Port::default());
    s.swap_failed(45..=50);
    drop(s);
    let mut s = powerless(Port::default());
    s.advance(1);
    s.control(SOFT_RESET);
    s.swap_failed(0..=1);
    drop(s);
    // tPSSourceOn
    let mut s = powerless(Port::default());
    s.control(FR_SWAP);
    s.tx(15, ACCEPT);
    s.tx(15, PS_RDY);
    s.swap_failed(390..=480);
}

/// §9.2.20.5.3: the only step that leads to a Hard Reset.
#[test]
fn an_accept_without_goodcrc_leads_to_a_hard_reset() {
    let mut s = powerless(Port::default());
    s.unheard.borrow_mut().push(ACCEPT);
    s.control(FR_SWAP);
    s.tx(15, ACCEPT);
    s.after(15, |op| *op == Op::HardReset);
    assert!(s.exit.is_none());
}

/// FR_Swap out of the blue (§9.2.20.5.2), or to a port that never signals.
#[test]
fn an_unexpected_fr_swap_leads_to_a_hard_reset() {
    let mut s = source(Port::default(), FrsCurrent::Current1A5);
    s.control(FR_SWAP);
    s.after(15, |op| *op == Op::HardReset);
    drop(s);
    let mut s = source(Port::default(), NONE);
    s.control(FR_SWAP);
    s.tx(15, NOT_SUPPORTED);
}

// ---- Start ----

/// The two halves have to describe one device (Tables 6.8, 6.9 and 6.36).
#[test]
fn contradictions_are_refused_before_anything_happens() {
    type Change = fn(&mut SinkFixed, &mut pd_source::Config, &Port);
    let cases: [(&str, bool, Change); 10] = [
        ("nothing", true, |_, _, _| {}),
        ("fast role swap", true, |first, _, _| {
            *first = first.with_frs_current(FrsCurrent::Default)
        }),
        ("sink power role", false, |first, _, _| {
            *first = first.with_dual_role_power(false)
        }),
        ("source power role", false, |_, source, _| {
            source.dual_role_power = false
        }),
        ("sink data role", false, |first, _, _| {
            *first = first.with_dual_role_data(false)
        }),
        ("source data role", false, |_, source, _| {
            source.dual_role_data = false
        }),
        ("USB", false, |_, source, _| {
            source.usb_communications = false
        }),
        ("vendor", false, |_, source, _| source.extended.xid = 7),
        ("same identity", true, |_, _, port| {
            port.identities
                .iter()
                .for_each(|side| side.set(Some(identity(0))))
        }),
        ("identity", false, |_, _, port| {
            port.identities[0].set(Some(identity(0)));
            port.identities[1].set(Some(identity(1)));
        }),
    ];
    let _clock = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    MockDriver::get().reset();
    for (name, works, change) in cases {
        let port = Port::default();
        let mut first = first();
        let mut source = config(&[]).source;
        change(&mut first, &mut source, &port);
        let spr = [SinkPdo::Fixed(first)];
        let config = Config {
            source,
            ..config(&spr)
        };
        let (mut phy, mut supply, mut policy) = (Cc::<false, true>(&port), &port, &port);
        let role = PowerRole::Source;
        let mut engine = Box::pin(run(&mut phy, &mut supply, &mut policy, config, role));
        let polled = engine
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()));
        drop(engine);
        let refused = matches!(polled, Poll::Ready(Err(Error::InvalidConfig)));
        assert_eq!(refused, !works, "{name}: {polled:?}");
        assert_eq!(port.log.borrow().is_empty(), !works, "{name}");
    }
    // Only a port that can signal may ask the partner to be ready.
    let port = Port::default();
    let spr = [SinkPdo::Fixed(
        first().with_frs_current(FrsCurrent::Default),
    )];
    let (mut phy, mut supply, mut policy) = (Cc::<false, false>(&port), &port, &port);
    let run = run(
        &mut phy,
        &mut supply,
        &mut policy,
        config(&spr),
        PowerRole::Source,
    );
    let polled = Box::pin(run)
        .as_mut()
        .poll(&mut Context::from_waker(Waker::noop()));
    assert!(matches!(polled, Poll::Ready(Err(Error::InvalidConfig))));
}

fn identity(port_number: u8) -> PortIdentity {
    PortIdentity {
        port_number,
        ufp: Some(UfpProduct::Peripheral(UsbData::Usb2)),
        ..PortIdentity::dfp(
            DfpProduct::Host(UsbData::Usb2),
            ConnectorType::Receptacle,
            0x0100,
        )
    }
}
