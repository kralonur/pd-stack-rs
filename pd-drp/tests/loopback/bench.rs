//! Two ports, a cable and a clock. [`Bench`] polls both engines until neither
//! has anything to do, then moves the mock clock to the next event on the
//! wire, but never by more than one millisecond.
//!
//! The wire knows two ports, [`Node::Source`] and [`Node::Sink`], named after
//! their roles at attach. Everything else, from the applications to the referee,
//! is about roles: after a power role swap `Node::Source` there means the port
//! that presents Rp now.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::fmt::{Debug, Write};
use std::future::{Future, poll_fn};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::pin::Pin;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::task::{Context, Poll, Wake, Waker};

use embassy_time::{Duration, Instant, MockDriver, Timer};
use pd_message::enter_usb::EnterUsb;
use pd_message::message::Objects;
use pd_message::pdo::{FrsCurrent, SinkPdo, SourcePdo};
use pd_message::status::{LocalSourceCaps, SinkCapsExtended};
use pd_message::units::Milliwatts as Mw;
use pd_message::vdm::{
    ConnectorType, DfpProduct, PortIdentity, SvidModes, UfpProduct, UsbData, VdmHeader,
};
use pd_message::{Message, MessageType, PowerRole};
use pd_phy::{Phy, Received, Roles, Rp, RxError, SinkPhy, Sop, SourcePhy, TxError, TxMode};
use pd_protocol::Promise;
use pd_sink::Capabilities;
use pd_source::{
    AltMode, CableConnection, Decision, DiscoveryTarget as To, ModeDecision, ModeTarget, Offer,
    PayloadAnswer, PayloadKind, Query, Reply, UsbDecision, VdmAnswer, VendorAnswer, VendorMessage,
};

use crate::dual::DualApp;
use crate::ledger::{Ledger, of_mode};
use crate::modes::{KINDS, ModeApp, OFFERED, Step};
use crate::payloads::Payloads;
use crate::plug::Marker;
use crate::power::{Load, Pace, Vbus};
use crate::referee::{Point, Referee, TYPE_C_MA, time_limits};
use crate::scripted;
use crate::setup::{Power, limited};
use crate::wire::{Incoming, Node, Notice, PORTS, Rng, Slot, What, Wire};

// The mock driver is global. Serialize sessions, not operations within one.
static CLOCK: Mutex<()> = Mutex::new(());

const TRACE_LEN: usize = 120;

pub const fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

/// What the sink application asks for when it sees an offer. A demand the
/// offer cannot meet is reduced and marked as a mismatch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Want {
    /// The fixed supply with the most power, up to this current. The higher
    /// voltage wins a tie.
    Most(u32),
    Fixed(u32, u32),
    Pps(u32, u32),
    Avs(u32, u32),
}

/// Everything that describes one attachment.
pub struct Setup {
    pub power: Power,
    pub marker: Option<Marker>,
    pub sink_spr: Vec<SinkPdo>,
    pub sink_epr: Vec<SinkPdo>,
    /// Extra Sink Modes (Table 6.70).
    pub sink_modes: u8,
    pub want: Want,
    pub pace: Pace,
    /// Time from an event on the wire until the engine can see it.
    pub latency: [Duration; 2],
    /// The sink's engine starts this long after VBUS appears.
    pub sink_boots_after: Duration,
    /// Terminal errors lead to USB Type-C error recovery instead of a panic.
    pub recovers: bool,
    /// The hardware of a source that loses its power signals without the engine, if the
    /// port announces Fast Role Swap.
    pub signals_by_itself: bool,
    /// The sink application enters EPR Mode whenever it can.
    pub enters_epr: bool,
    pub seed: u64,
    pub duplicates_displace: bool,
    pub rev2: bool,
    /// Use the scripted source instead of the engine.
    pub scripted: bool,
    /// Which ports can change their power role.
    pub dual: [bool; 2],
    /// What such a port announces that it needs in a Fast Role Swap.
    pub fast_swap: FrsCurrent,
}

#[derive(Debug, Clone, PartialEq)]
enum Entry {
    Wire(String),
    Port(String),
}

pub struct SourceApp {
    pub offer: Option<Offer>,
    /// Consumed one per request, then Accept.
    pub decisions: VecDeque<Decision>,
    pub epr_ready: bool,
    pub modes: ModeApp,
    commands: VecDeque<pd_source::Command>,
    pub events: Vec<pd_source::Event>,
}

pub struct SinkApp {
    pub want: Want,
    pub accept_vconn: bool,
    pub enters_epr: bool,
    pub source: Option<Capabilities>,
    /// Between a Hard Reset or a power role swap and the return of VBUS or a
    /// new contract, the loss of VBUS is no detach.
    pub resetting: bool,
    pub modes: ModeApp,
    commands: VecDeque<pd_sink::Command>,
    pub events: Vec<pd_sink::Event>,
}

pub struct Inner {
    pub wire: Wire,
    pub vbus: Vbus,
    pub load: Load,
    pub referee: Referee,
    pub source: SourceApp,
    pub sink: SinkApp,
    pub dual: DualApp,
    pub payloads: Payloads,
    /// The ports have exchanged Rp and Rd since they were attached.
    flipped: bool,
    /// Since when nobody presents Rp.
    open_since: Option<Instant>,
    /// A supply operation is under way. If the engine drops it, only
    /// `vbus_off` may follow, or `release`.
    supply_busy: [bool; 2],
    /// How often VCONN does not come up, in percent.
    pub vconn_faults: u64,
    vconn_dice: Rng,
    /// The hardware of this port has signaled, and the engine has not asked when.
    pub signaled: Option<(Node, Instant)>,
    pub ledger: Ledger,
    /// The application drops an engine on purpose, at any point.
    unplugging: bool,
    trace: VecDeque<(Instant, Entry)>,
    print: bool,
}

/// The application on this port. It stays there, whichever engine runs: after an
/// aborted swap that may be the sink's before the partner presents Rp.
macro_rules! app_of {
    ($w:ident, $node:expr) => {
        match $w.role($node) {
            Node::Source => &mut $w.source.modes,
            _ => &mut $w.sink.modes,
        }
    };
}

impl Inner {
    fn log(&mut self, at: Instant, entry: Entry) {
        if self.print {
            println!("{}", line(at, &entry));
        }
        if self.trace.len() == TRACE_LEN {
            self.trace.pop_front();
        }
        self.trace.push_back((at, entry));
    }

    pub fn log_port(&mut self, text: impl Into<String>) {
        self.log(Instant::now(), Entry::Port(text.into()));
    }

    /// VBUS falls until somebody else supplies it.
    fn lose_power(&mut self, now: Instant) {
        self.referee.power_lost(now);
        self.vbus.limit_ma = None;
        self.vbus.go(0, 650, now);
    }

    /// The role of a port, or the port that has a role.
    pub fn role(&self, node: Node) -> Node {
        if self.flipped && node != Node::Plug {
            node.partner()
        } else {
            node
        }
    }

    /// Whoever presents Rp is the source.
    pub fn follow_rp(&mut self) {
        let now = Instant::now();
        let source = self.wire.source();
        if source.is_some() {
            self.open_since = None;
        } else {
            self.open_since.get_or_insert(now);
        }
        if source.is_some_and(|node| self.role(node) != Node::Source) {
            self.log_port("--- the ports exchange their power roles ---");
            self.flipped = !self.flipped;
            std::mem::swap(&mut self.source.modes, &mut self.sink.modes);
            self.referee.flip();
        }
    }

    fn by_role(&self, notice: Notice) -> Notice {
        match notice {
            Notice::Start {
                from,
                sop,
                frame,
                attempt,
                mode,
            } => Notice::Start {
                from: self.role(from),
                sop,
                frame,
                attempt,
                mode,
            },
            Notice::Heard {
                by,
                from,
                sop,
                frame,
                fresh,
            } => Notice::Heard {
                by: self.role(by),
                from: self.role(from),
                sop,
                frame,
                fresh,
            },
            Notice::Sent {
                from,
                frame,
                outcome,
            } => Notice::Sent {
                from: self.role(from),
                frame,
                outcome,
            },
            Notice::HardReset { from, heard } => Notice::HardReset {
                from: self.role(from),
                heard,
            },
            Notice::FastSwap { from, heard } => Notice::FastSwap {
                from: self.role(from),
                heard,
            },
            Notice::Lost(_) | Notice::Collision | Notice::CableReset => notice,
        }
    }

    /// The referee only knows the present attachment.
    pub fn count_swaps(&mut self) {
        self.dual.swaps[0] += std::mem::take(&mut self.referee.power_swaps);
        self.dual.swaps[1] += std::mem::take(&mut self.referee.fast_swaps);
    }

    pub fn supply_moves(&self) -> bool {
        self.supply_busy.contains(&true)
    }

    /// Hand what happened on the wire to the trace and to the referee.
    fn account(&mut self) {
        for (at, notice) in std::mem::take(&mut self.wire.notices) {
            let notice = self.by_role(notice);
            if let Some(text) = describe(&notice) {
                self.log(at, Entry::Wire(text));
            }
            if let Notice::Start {
                from,
                frame,
                attempt: 0,
                ..
            } = &notice
                && self.referee.is_power_ready(*from, frame)
            {
                let (mv, moving) = (self.vbus.at(at), self.vbus.moving(at));
                self.referee.ready_sent(mv, moving, at);
            }
            if let Notice::FastSwap { heard: true, .. } = notice {
                // The power path of the new source does not wait for its engine.
                self.load.reset(at);
                self.vbus.limit_ma = Some(TYPE_C_MA);
                self.vbus.go(5_000, 275, at);
            }
            self.referee.see(at, &notice);
        }
        // The sink's controller may have dropped VCONN on its own.
        for node in PORTS {
            let role = self.role(node);
            self.referee
                .set_vconn(role, self.wire.vconn(node), Instant::now());
        }
    }
}

fn line(at: Instant, entry: &Entry) -> String {
    let at = at.as_micros();
    let at = format!("{:6}.{:03} ms", at / 1_000, at % 1_000);
    match entry {
        Entry::Wire(text) => format!("{at}  {text}"),
        Entry::Port(text) => format!("{at}      {text}"),
    }
}

fn describe(notice: &Notice) -> Option<String> {
    Some(match notice {
        Notice::Start {
            from,
            sop,
            frame,
            attempt,
            ..
        } => {
            let retry = if *attempt == 0 {
                String::new()
            } else {
                format!(" (retry {attempt})")
            };
            format!("{from:?} {sop:?}: {}{retry}", name(frame))
        }
        Notice::Heard { fresh: true, .. } => return None,
        Notice::Heard { by, .. } => format!("{by:?} hears a duplicate"),
        Notice::Sent { outcome: Ok(_), .. } => return None,
        Notice::Sent {
            from,
            frame,
            outcome: Err(error),
        } => format!("{from:?} {error}: {}", name(frame)),
        Notice::Lost(slot) => format!("LOST {slot:?}"),
        Notice::Collision => "COLLISION".into(),
        Notice::HardReset { from, .. } => format!("{from:?} HARD RESET"),
        Notice::CableReset => "Source CABLE RESET".into(),
        Notice::FastSwap { from, heard } => {
            format!(
                "{from:?} FAST ROLE SWAP{}",
                if *heard { "" } else { " (unnoticed)" }
            )
        }
    })
}

/// A short name, the MessageID and the bytes after the header.
fn name(frame: &[u8]) -> String {
    let header = crate::wire::header(frame);
    let kind = match header.message_type() {
        MessageType::Control(kind) => format!("{kind:?}"),
        MessageType::Data(kind) => format!("{kind:?}"),
        MessageType::Extended(kind) => format!("{kind:?}"),
    };
    let mut text = format!("{kind} #{}", header.message_id());
    if header.revision() == Some(pd_message::SpecRevision::Rev2) {
        text.push_str(" rev2");
    }
    match Message::parse(frame) {
        Ok(message) if !message.objects().is_empty() => {
            for object in message.objects() {
                write!(text, " {object:08x}").unwrap();
            }
        }
        _ if frame.len() > 2 => write!(text, " {:02x?}", &frame[2..]).unwrap(),
        _ => {}
    }
    text
}

/// One port's hardware: controller, and for the source its power supply.
#[derive(Clone)]
pub struct Port {
    inner: Rc<RefCell<Inner>>,
    pub node: Node,
}

impl Port {
    pub fn with<R>(&self, f: impl FnOnce(&mut Inner, Instant) -> R) -> R {
        let mut inner = self.inner.borrow_mut();
        let result = f(&mut inner, Instant::now());
        inner.account();
        result
    }

    async fn submit(&self, what: What, mode: TxMode) -> Result<Instant, TxError<()>> {
        /// Only `receive` is documented as cancel-safe.
        struct InFlight<'a>(&'a Port);
        impl Drop for InFlight<'_> {
            fn drop(&mut self) {
                let unplugged = self.0.inner.try_borrow().is_ok_and(|w| w.unplugging);
                assert!(
                    std::thread::panicking() || unplugged,
                    "{:?} engine dropped a transmission",
                    self.0.node
                );
            }
        }
        self.with(|w, now| w.wire.submit(self.node, what, mode, now));
        let in_flight = InFlight(self);
        let outcome = poll_fn(|_| ready(self.with(|w, now| w.wire.outcome(self.node, now)))).await;
        std::mem::forget(in_flight);
        outcome
    }

    pub async fn vbus_on(&self) {
        let done = self.with(|w, now| {
            assert!(
                !w.supply_busy[self.node as usize],
                "a dropped transition must be followed by vbus_off"
            );
            w.supply_busy[self.node as usize] = true;
            if w.referee.fast_swapping() || w.referee.false_alarm {
                // The power path has started by itself, or still waits.
                return None;
            }
            if w.referee.vbus_changes_hands() {
                w.referee.new_source_on();
            } else {
                w.referee.vbus_on(now);
                w.wire.start_over();
            }
            w.log_port("VBUS on");
            w.vbus.limit_ma = Some(TYPE_C_MA);
            Some(w.vbus.go(5_000, 275, now))
        });
        match done {
            Some(done) => self.settle(done).await,
            None => {
                let safe_5v = |mv| (4_750..=5_500).contains(&mv);
                while !self.with(|w, now| safe_5v(w.vbus.at(now))) {
                    Timer::after(ms(1)).await;
                }
                self.settle(Instant::now()).await;
            }
        }
        self.with(|w, _| w.referee.powered_up());
    }

    pub async fn vbus_off(&self) {
        let done = self.with(|w, now| {
            w.referee.vbus_off(now);
            w.log_port("VBUS off");
            w.supply_busy[self.node as usize] = true;
            w.vbus.limit_ma = None;
            w.vbus.go(0, 650, now)
        });
        self.settle(done).await;
    }

    /// The power is gone. VBUS falls until the other port takes over.
    pub async fn vbus_release(&self) {
        self.with(|w, now| {
            if w.signaled.is_none() {
                w.lose_power(now);
            }
            w.log_port("VBUS released");
            w.supply_busy[self.node as usize] = true;
        });
        while self.with(|w, now| w.vbus.at(now)) > 5_500 {
            Timer::after(ms(1)).await;
        }
        self.with(|w, _| w.supply_busy[self.node as usize] = false);
    }

    /// Move to the point that was just accepted.
    pub async fn vbus_move(&self) {
        let done = self.with(|w, now| {
            assert!(
                !w.supply_busy[self.node as usize],
                "a dropped transition must be followed by vbus_off"
            );
            let (old, new) = w.referee.supply_moves(now);
            w.log_port(format!("supply moves to {} mV, {} mA", new.max_mv, new.ma));
            w.supply_busy[self.node as usize] = true;
            w.vbus.limit_ma = Some(new.ma);
            let limit = time_limits(old, new, w.referee.epr).0;
            w.vbus.go(new.max_mv, limit, now)
        });
        self.settle(done).await;
    }

    /// For the scripted source, which looks for commands now and then.
    pub fn take_command(&self) -> Option<pd_source::Command> {
        self.with(|w, _| w.source.commands.pop_front())
    }

    fn modes<R>(&self, f: impl FnOnce(&mut ModeApp) -> R) -> R {
        self.with(|w, _| f(app_of!(w, self.node)))
    }

    async fn prepare_pins(&self) {
        let delay = self.modes(ModeApp::delay);
        if delay != 0 {
            Timer::after(ms(delay)).await;
        }
    }

    async fn enter(&self) -> ModeDecision {
        self.prepare_pins().await;
        self.modes(ModeApp::decide)
    }

    async fn settle(&self, done: Instant) {
        Timer::at(done).await;
        self.with(|w, _| w.supply_busy[self.node as usize] = false);
    }
}

pub fn ready<T>(value: Option<T>) -> Poll<T> {
    value.map_or(Poll::Pending, Poll::Ready)
}

impl Phy for Port {
    type Error = ();
    const VCONN_SWAP: bool = true;
    const DATA_ROLE_SWAP: bool = true;

    async fn set_roles(&mut self, roles: Roles) -> Result<(), ()> {
        self.with(|w, _| {
            let role = w.role(self.node);
            w.referee.set_roles(role, roles);
        });
        Ok(())
    }

    async fn transmit_cable_reset(&mut self) -> Result<(), TxError<()>> {
        self.submit(What::CableReset, TxMode::Normal)
            .await
            .map(|_| ())
    }

    async fn set_vconn(&mut self, enabled: bool) -> Result<(), TxError<()>> {
        Timer::after(ms(1)).await;
        self.with(|w, now| {
            if let Some(error) = w.wire.interrupted(self.node) {
                let role = w.role(self.node);
                w.log_port(format!("{role:?} VCONN interrupted: {error}"));
                let half_done = w.vconn_dice.below(2) == 0;
                if enabled && half_done {
                    w.wire.set_vconn(self.node, true, now);
                }
                return Err(error);
            }
            let fails = enabled && w.vconn_dice.below(100) < w.vconn_faults;
            w.log_port(format!(
                "{:?} VCONN {}",
                w.role(self.node),
                match (enabled, fails) {
                    (_, true) => "fails",
                    (true, _) => "on",
                    (false, _) => "off",
                }
            ));
            if fails {
                let role = w.role(self.node);
                w.referee.vconn_failed(role, now);
                return Err(TxError::Discarded);
            }
            w.wire.set_vconn(self.node, enabled, now);
            Ok(())
        })
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        match poll_fn(|_| ready(self.with(|w, now| w.wire.receive(self.node, now)))).await {
            Incoming::HardReset => Err(RxError::HardReset),
            Incoming::FastSwap => Err(RxError::FastRoleSwap),
            Incoming::Message {
                sop,
                frame,
                acknowledged_at,
            } => {
                buf[..frame.len()].copy_from_slice(&frame);
                Ok(Received {
                    sop,
                    len: frame.len(),
                    acknowledged_at,
                })
            }
        }
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        mode: TxMode,
    ) -> Result<Instant, TxError<()>> {
        self.submit(What::Message(sop, frame.into()), mode).await
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        self.submit(What::HardReset, TxMode::Normal)
            .await
            .map(|_| ())
    }
}

impl SourcePhy for Port {
    async fn set_rp(&mut self, rp: Rp) -> Result<(), ()> {
        self.with(|w, now| {
            if w.wire.rp(self.node) != Some(rp) {
                w.log_port(format!("Rp {rp:?}"));
            }
            assert_eq!(w.role(self.node), Node::Source, "Rp from a sink");
            w.wire.set_rp(self.node, Some(rp));
            if rp == Rp::TypeC {
                w.signaled = None;
                w.wire.forget_signal(self.node);
            }
            w.referee.set_rp(rp, now);
        });
        Ok(())
    }
}

impl SinkPhy for Port {
    const FAST_ROLE_SWAP: bool = true;

    async fn watch_fast_role_swap(&mut self, on: bool) -> Result<(), ()> {
        self.with(|w, now| {
            if w.wire.watch(self.node, on) {
                w.vbus.limit_ma = None;
                w.vbus.go(0, 650, now);
            }
        });
        Ok(())
    }

    async fn sink_tx_ok(&mut self) -> Result<bool, ()> {
        Ok(self.with(|w, _| w.wire.sink_tx_ok(self.node)))
    }

    async fn wait_for_vbus(&mut self, present: bool) -> Result<(), ()> {
        poll_fn(|_| {
            let mv = self.with(|w, now| w.vbus.at(now));
            let reached = if present {
                mv >= VSAFE5V
            } else {
                mv < DISCONNECT
            };
            ready(reached.then_some(Ok(())))
        })
        .await
    }
}

/// vSafe5V, and vSinkDisconnect of USB Type-C.
const VSAFE5V: u32 = 4_750;
const DISCONNECT: u32 = 3_670;

fn vbus_zone(mv: u32) -> u8 {
    u8::from(mv >= DISCONNECT) + u8::from(mv >= VSAFE5V)
}

impl pd_source::Supply for Port {
    type Error = ();

    async fn vbus_on(&mut self) -> Result<(), ()> {
        Port::vbus_on(self).await;
        Ok(())
    }

    async fn vbus_off(&mut self) -> Result<(), ()> {
        Port::vbus_off(self).await;
        Ok(())
    }

    async fn transition(&mut self, request: &pd_source::Request) -> Result<(), ()> {
        self.with(|w, _| assert_eq!(w.role(self.node), Node::Source, "supply of a sink"));
        self.with(|w, now| {
            let (_, point) = w.referee.supply_moves(now);
            assert_eq!(
                (request.voltage().0, request.current().0, request.rdo()),
                (point.max_mv, point.ma, point.rdo),
                "the engine sets the supply to something else than was agreed"
            );
        });
        self.vbus_move().await;
        Ok(())
    }
}

impl pd_source::Policy for Port {
    fn offer(&mut self) -> Offer {
        self.with(|w, _| w.source.offer.expect("offer"))
    }

    fn evaluate(&mut self, _request: &pd_source::Request) -> Decision {
        self.with(|w, _| w.source.decisions.pop_front().unwrap_or(Decision::Accept))
    }

    fn event(&mut self, event: pd_source::Event) {
        let node = self.node;
        self.with(|w, now| {
            use pd_source::{Event, ModeEvent};
            w.log_port(format!("source: {event:?}"));
            let modes = app_of!(w, node);
            match event {
                Event::PayloadSent(to, kind) | Event::PayloadFailed(to, kind) => {
                    w.ledger.kept(node, Promise::Payload(to, kind));
                }
                Event::Mode(ModeEvent::Entered(mode) | ModeEvent::Failed(mode, _)) => {
                    w.ledger.kept(node, Promise::Mode(mode));
                }
                Event::InvalidCommand => w.ledger.invalid(node, &modes.active, now),
                Event::VconnSource(on) => w.ledger.vconn[node as usize] = on,
                // VCONN is where Rp is again.
                Event::HardReset => w.ledger.vconn[node as usize] = w.wire.rp(node).is_some(),
                _ => {}
            }
            match event {
                pd_source::Event::Mode(event) => modes.see(event),
                pd_source::Event::DataReset(step) => modes.reset_data(step),
                pd_source::Event::EnterUsb(target, answer) => {
                    modes.answer_usb(target, answer, &mut w.referee.asked_usb)
                }
                pd_source::Event::DataRole(_) => modes.leave_usb(),
                pd_source::Event::CableSyncFailed(..) => modes.cable_usb = None,
                pd_source::Event::HardReset => modes.leave_usb(),
                pd_source::Event::Reply(Reply::Svids(page)) => modes.found(page.iter()),
                _ => {}
            }
            let done = match event {
                pd_source::Event::Reply(Reply::Identity(_)) => Some(Step::Identity(To::Partner)),
                pd_source::Event::Reply(Reply::CableIdentity(_)) => Some(Step::Identity(To::Cable)),
                pd_source::Event::Reply(Reply::Svids(page)) => {
                    page.iter().next().map(|svid| Step::Svids(svid.target()))
                }
                _ => None,
            };
            if let Some(next) = done.and_then(|done| modes.follow(done)) {
                w.source.commands.push_back(source_step(next));
            }
            w.source.events.push(event);
        });
    }

    fn accept_data_role_swap(&mut self, _role: pd_source::DataRole) -> bool {
        true
    }

    fn enter_epr(&mut self) -> bool {
        self.with(|w, _| w.source.epr_ready)
    }

    fn identity(&self) -> Option<PortIdentity> {
        let dual = self.inner.borrow().dual.ports[self.node as usize];
        Some(PortIdentity {
            port_number: u8::from(!dual),
            ..identity()
        })
    }

    fn modes(&self) -> &[SvidModes<'_>] {
        OFFERED
    }

    async fn enter_mode(&mut self, _mode: AltMode, _vdo: Option<u32>) -> ModeDecision {
        self.enter().await
    }

    async fn pins_safe(&mut self) {
        self.prepare_pins().await;
    }

    async fn svid_command(&mut self, _request: VdmHeader, vdos: &[u32]) -> VdmAnswer {
        self.prepare_pins().await;
        VdmAnswer::Ack(Objects::new(vdos).expect("up to six VDOs"))
    }

    fn vendor_message(&mut self, message: VendorMessage) -> VendorAnswer {
        VendorAnswer::Reply(message)
    }

    fn enter_usb(&mut self, request: EnterUsb) -> UsbDecision {
        self.modes(|modes| modes.decide_usb(request))
    }

    fn supports_data_reset(&self) -> bool {
        true
    }

    fn manufacturer_name(&self) -> &[u8] {
        b"Loopback Source"
    }

    fn payload(&self, _to: ModeTarget, kind: PayloadKind) -> &[u8] {
        self.inner.borrow().payloads.data(kind)
    }

    fn payload_received(
        &mut self,
        from: ModeTarget,
        kind: PayloadKind,
        data: &[u8],
    ) -> PayloadAnswer {
        self.with(|w, _| {
            let (answer, later) = w.payloads.receive(w.role(self.node), from, kind, data);
            w.log_port(format!("got {kind:?} from {from:?}: {answer:?}"));
            w.source.commands.extend(later.map(source_step));
            answer
        })
    }

    async fn command(&mut self) -> pd_source::Command {
        use pd_source::Command;
        let command = poll_fn(|_| ready(self.with(|w, _| w.source.commands.pop_front()))).await;
        let promise = match command {
            Command::Mode(command) => of_mode(command),
            Command::SendPayload(to, kind) => Some(Promise::Payload(to, kind)),
            _ => None,
        };
        self.with(|w, now| w.ledger.taken(self.node, promise, now));
        command
    }
}

impl pd_sink::Policy for Port {
    fn select(&mut self, source: &Capabilities) -> Option<pd_sink::Request> {
        self.with(|w, _| {
            w.sink.source = Some(*source);
            choose(source, w.sink.want)
        })
    }

    fn event(&mut self, event: pd_sink::Event) {
        use pd_sink::{Event, ModeEvent, Standby};
        let node = self.node;
        self.with(|w, now| {
            w.log_port(format!("sink: {event:?}"));
            let modes = app_of!(w, node);
            match event {
                Event::PayloadSent(to, kind) | Event::PayloadFailed(to, kind) => {
                    w.ledger.kept(node, Promise::Payload(to, kind));
                }
                Event::Mode(ModeEvent::Entered(mode) | ModeEvent::Failed(mode, _)) => {
                    w.ledger.kept(node, Promise::Mode(mode));
                }
                Event::Deferred(command) => {
                    if let Some(promise) = sink_promise(command) {
                        w.ledger.kept(node, promise);
                    }
                }
                Event::InvalidCommand => w.ledger.invalid(node, &modes.active, now),
                Event::VconnSource(on) => w.ledger.vconn[node as usize] = on,
                Event::HardReset => w.ledger.vconn[node as usize] = w.wire.rp(node).is_some(),
                _ => {}
            }
            match event {
                Event::Mode(event) => modes.see(event),
                Event::DataReset(step) => modes.reset_data(step),
                Event::EnterUsb(target, answer) => {
                    modes.answer_usb(target, answer, &mut w.referee.asked_usb)
                }
                Event::DataRole(_) => modes.leave_usb(),
                Event::CableSyncFailed(..) => modes.cable_usb = None,
                Event::Svids(page) => modes.found(page.iter()),
                Event::Transition { request, standby } => {
                    let mv = request
                        .voltage()
                        .map_or(48_000, |v| v.0)
                        .max(w.vbus.at(now));
                    let ceiling = match standby {
                        Some(Standby::Current(ma)) => ma.0,
                        Some(Standby::Power(mw)) => mw.0 * 1_000 / mv,
                        None => u32::MAX,
                    };
                    w.load.reduce(ceiling.min(amps(&request)), now);
                }
                Event::Contract(request) => {
                    let min_mv = request.voltage().map_or(5_000, |v| v.0);
                    w.load.draw(amps(&request), min_mv, now);
                    // The source missed the reset if VBUS is still up.
                    w.sink.resetting = false;
                }
                Event::HardReset => {
                    modes.leave_usb();
                    w.load.reset(now);
                    w.sink.resetting = true;
                }
                _ => {}
            }
            let done = match event {
                Event::Identity(_) => Some(Step::Identity(To::Partner)),
                Event::CableIdentity(_) => Some(Step::Identity(To::Cable)),
                Event::Svids(page) => page.iter().next().map(|svid| Step::Svids(svid.target())),
                _ => None,
            };
            if let Some(next) = done.and_then(|done| modes.follow(done)) {
                w.sink.commands.push_back(sink_step(next));
            }
            let enter = pd_sink::Command::EnterEpr;
            let try_now = match event {
                Event::Contract(request) => request.mode() == pd_sink::Mode::Spr,
                Event::Deferred(command) => command == enter,
                Event::Interrupted => true,
                _ => false,
            };
            let capable = w.sink.source.is_some_and(|source| source.epr_capable());
            if w.sink.enters_epr && try_now && capable && w.sink.commands.is_empty() {
                w.sink.commands.push_back(enter);
            }
            w.sink.events.push(event);
        });
    }

    fn identity(&self) -> Option<PortIdentity> {
        Some(identity())
    }

    fn modes(&self) -> &[SvidModes<'_>] {
        OFFERED
    }

    async fn enter_mode(&mut self, _mode: AltMode, _vdo: Option<u32>) -> ModeDecision {
        self.enter().await
    }

    async fn pins_safe(&mut self) {
        self.prepare_pins().await;
    }

    async fn svid_command(&mut self, _request: VdmHeader, vdos: &[u32]) -> VdmAnswer {
        self.prepare_pins().await;
        VdmAnswer::Ack(Objects::new(vdos).expect("up to six VDOs"))
    }

    fn vendor_message(&mut self, message: VendorMessage) -> VendorAnswer {
        VendorAnswer::Reply(message)
    }

    fn enter_usb(&mut self, request: EnterUsb) -> UsbDecision {
        self.modes(|modes| modes.decide_usb(request))
    }

    fn supports_data_reset(&self) -> bool {
        true
    }

    fn manufacturer_name(&self) -> &[u8] {
        b"Loopback Sink"
    }

    fn payload(&self, _to: ModeTarget, kind: PayloadKind) -> &[u8] {
        self.inner.borrow().payloads.data(kind)
    }

    fn payload_received(
        &mut self,
        from: ModeTarget,
        kind: PayloadKind,
        data: &[u8],
    ) -> PayloadAnswer {
        self.with(|w, _| {
            let (answer, later) = w.payloads.receive(w.role(self.node), from, kind, data);
            w.log_port(format!("got {kind:?} from {from:?}: {answer:?}"));
            w.sink.commands.extend(later.map(sink_step));
            answer
        })
    }

    fn accept_data_role_swap(&mut self, _role: pd_sink::DataRole) -> bool {
        true
    }

    fn accept_vconn_swap(&mut self) -> bool {
        self.with(|w, _| w.sink.accept_vconn)
    }

    async fn command(&mut self) -> pd_sink::Command {
        let command = poll_fn(|_| ready(self.with(|w, _| w.sink.commands.pop_front()))).await;
        self.with(|w, now| w.ledger.taken(self.node, sink_promise(command), now));
        command
    }
}

fn sink_promise(command: pd_sink::Command) -> Option<Promise> {
    match command {
        pd_sink::Command::Mode(command) => of_mode(command),
        pd_sink::Command::SendPayload(to, kind) => Some(Promise::Payload(to, kind)),
        _ => None,
    }
}

fn source_step(step: Step) -> pd_source::Command {
    use pd_source::Command as Source;
    match step {
        Step::Identity(To::Partner) => Source::Query(Query::Identity),
        Step::Identity(To::Cable) => Source::Query(Query::CableIdentity),
        Step::Svids(target) => Source::Query(Query::Svids(target)),
        Step::Mode(command) => Source::Mode(command),
        Step::EnterUsb(target, request) => Source::EnterUsb(target, request),
        Step::ResetData => Source::ResetData,
        Step::Payload(target, kind) => Source::SendPayload(target, kind),
    }
}

fn sink_step(step: Step) -> pd_sink::Command {
    use pd_sink::Command as Sink;
    match step {
        Step::Identity(To::Partner) => Sink::DiscoverIdentity,
        Step::Identity(To::Cable) => Sink::DiscoverCable,
        Step::Svids(target) => Sink::DiscoverSvids(target),
        Step::Mode(command) => Sink::Mode(command),
        Step::EnterUsb(target, request) => Sink::EnterUsb(target, request),
        Step::ResetData => Sink::ResetData,
        Step::Payload(target, kind) => Sink::SendPayload(target, kind),
    }
}

/// Both ports can take both data roles.
fn identity() -> PortIdentity {
    PortIdentity {
        ufp: Some(UfpProduct::Peripheral(UsbData::Usb2)),
        ufp_modes: KINDS,
        ..PortIdentity::dfp(
            DfpProduct::Host(UsbData::Usb2),
            ConnectorType::Receptacle,
            0x0100,
        )
    }
}

fn amps(request: &pd_sink::Request) -> u32 {
    request.current().map_or(0, |ma| ma.0)
}

fn choose(source: &Capabilities, want: Want) -> Option<pd_sink::Request> {
    use pd_message::units::{Milliamps as Ma, Millivolts as Mv};
    let up_to = |position, mv, ma| {
        let full = source.request_up_to(position, Mv(mv), Ma(ma), false)?;
        if full.current() == Some(Ma(ma)) {
            return Some(full);
        }
        source.request_up_to(position, Mv(mv), Ma(ma), true)
    };
    match want {
        Want::Most(ma) => source
            .offers()
            .filter_map(|(position, pdo)| match pdo {
                SourcePdo::Fixed(p) => up_to(position, p.voltage().0, ma),
                _ => None,
            })
            .max_by_key(|r| r.voltage().map(|v| (v.0 * amps(r) / 1_000, v.0))),
        Want::Fixed(mv, ma) => source.offers().find_map(|(position, pdo)| match pdo {
            SourcePdo::Fixed(_) => up_to(position, mv, ma),
            _ => None,
        }),
        Want::Pps(mv, ma) => source.offers().find_map(|(position, pdo)| match pdo {
            SourcePdo::Pps(_) => up_to(position, mv, ma),
            _ => None,
        }),
        Want::Avs(mv, ma) => source
            .offers()
            .filter_map(|(position, pdo)| match pdo {
                SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => up_to(position, mv, ma),
                _ => None,
            })
            .max_by_key(amps),
    }
}

/// Set when a timer or anything else wants an engine to run.
struct Flag(AtomicBool);

impl Wake for Flag {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::Relaxed);
    }
}

pub struct Party {
    engine: Pin<Box<dyn Future<Output = String>>>,
    flag: Arc<Flag>,
    waker: Waker,
}

impl Party {
    pub fn new(engine: impl Future<Output = String> + 'static) -> Self {
        let flag = Arc::new(Flag(AtomicBool::new(true)));
        Self {
            engine: Box::pin(engine),
            waker: flag.clone().into(),
            flag,
        }
    }
}

pub struct Bench {
    setup: Setup,
    /// The engine of each port.
    parties: [Option<Party>; 2],
    sink_boots_at: Option<Instant>,
    /// The sink gave up on PD and stays at 5 V until it is unplugged.
    sink_gave_up: bool,
    failed: bool,
    /// Error recoveries so far.
    pub recoveries: usize,
    port: Port,
    _clock: MutexGuard<'static, ()>,
}

thread_local! {
    /// A sweep can fail in many places. A few traces are enough.
    static TRACES_LEFT: Cell<usize> = const { Cell::new(3) };
}

/// Run every case, then fail with the list of those that did not work.
pub fn sweep<C: Debug>(cases: impl IntoIterator<Item = C>, run: impl Fn(&C)) {
    let mut failed = Vec::new();
    let mut total = 0;
    for case in cases {
        total += 1;
        if catch_unwind(AssertUnwindSafe(|| run(&case))).is_err() {
            failed.push(format!("{case:?}"));
        }
    }
    assert!(
        failed.is_empty(),
        "{} of {total} failed:\n{}",
        failed.len(),
        failed.join("\n")
    );
}

impl Drop for Bench {
    fn drop(&mut self) {
        if let Ok(mut inner) = self.port.inner.try_borrow_mut() {
            inner.unplugging = true;
        }
        if !std::thread::panicking() {
            return;
        }
        let left = TRACES_LEFT.get();
        TRACES_LEFT.set(left.saturating_sub(1));
        if let Ok(inner) = self.port.inner.try_borrow()
            && left > 0
        {
            eprintln!(
                "--- last {} events, seed {} ---",
                inner.trace.len(),
                self.setup.seed
            );
            for (at, entry) in &inner.trace {
                eprintln!("{}", line(*at, entry));
            }
        }
    }
}

impl Bench {
    /// Attach at time zero, without running anything yet.
    pub fn new(setup: Setup) -> Self {
        let clock = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
        MockDriver::get().reset();
        // embassy-time treats zero like any other instant, but `now - x` must
        // not underflow in the first milliseconds.
        MockDriver::get().advance(ms(1_000));
        let now = Instant::now();
        let inner = Inner {
            wire: Wire::new(setup.marker, setup.latency, Rng(setup.seed)),
            vbus: Vbus::new(setup.pace),
            load: Load::default(),
            referee: Referee::new(setup.marker, now),
            source: SourceApp {
                offer: None,
                decisions: VecDeque::new(),
                epr_ready: true,
                modes: ModeApp::new(setup.seed ^ 0x5a5a),
                commands: VecDeque::new(),
                events: Vec::new(),
            },
            sink: SinkApp {
                want: setup.want,
                accept_vconn: true,
                enters_epr: setup.enters_epr,
                source: None,
                resetting: false,
                modes: ModeApp::new(setup.seed ^ 0xa5a5),
                commands: VecDeque::new(),
                events: Vec::new(),
            },
            dual: DualApp::new(setup.dual, setup.seed ^ 0x33cc),
            payloads: Payloads::new(setup.seed ^ 0x6996),
            flipped: false,
            open_since: None,
            supply_busy: [false; 2],
            vconn_faults: 0,
            vconn_dice: Rng(setup.seed ^ 0x0ff0),
            signaled: None,
            ledger: Ledger::default(),
            unplugging: false,
            trace: VecDeque::new(),
            print: std::env::var_os("LOOPBACK_TRACE").is_some(),
        };
        let bench = Self {
            port: Port {
                inner: Rc::new(RefCell::new(inner)),
                node: Node::Source,
            },
            setup,
            parties: [None, None],
            sink_boots_at: None,
            sink_gave_up: false,
            failed: false,
            recoveries: 0,
            _clock: clock,
        };
        bench.port.with(|w, _| {
            w.wire.duplicates_displace = bench.setup.duplicates_displace;
            w.wire.force_rev2 = bench.setup.rev2;
        });
        if !bench.setup.scripted {
            bench.offer(bench.setup.power);
        }
        bench
    }

    pub fn with<R>(&self, f: impl FnOnce(&mut Inner) -> R) -> R {
        self.port.with(|inner, _| f(inner))
    }

    pub fn attach(&mut self) {
        let source = self.port.clone();
        let marker = self.setup.marker;
        self.with(|w| {
            w.log_port("--- attach ---");
            w.count_swaps();
            w.referee = Referee::new(marker, Instant::now());
            w.supply_busy = [false; 2];
            w.load = Load::default();
            w.load.reset(Instant::now());
            w.source.modes.forget();
            w.dual.forget();
            w.flipped = false;
            w.open_since = None;
            w.wire.attach(Node::Source);
            w.wire.set_rp(Node::Source, Some(Rp::TypeC));
        });
        let party = if self.setup.scripted {
            let cable_ma = marker.map_or(3_000, |marker| marker.ma);
            let spr = limited(&self.setup.power.spr(), cable_ma);
            Party::new(scripted::source(
                source,
                spr,
                self.setup.power.epr(),
                marker,
            ))
        } else {
            self.boot(Node::Source, PowerRole::Source)
        };
        self.parties[Node::Source as usize] = Some(party);
        self.sink_gave_up = false;
    }

    /// Start the engine of a port that was attached with this role.
    fn boot(&self, node: Node, role: PowerRole) -> Party {
        let port = Port {
            node,
            ..self.port.clone()
        };
        let vconn = self.setup.marker.is_some() && role == PowerRole::Source;
        self.with(|w| w.ledger.boot(node, vconn));
        let (mut phy, mut supply, mut policy) = (port.clone(), port.clone(), port);
        let dual = self.setup.dual[node as usize];
        let source = self.source_config(dual);
        let (mut spr, epr) = (self.setup.sink_spr.clone(), self.setup.sink_epr.clone());
        if dual && let SinkPdo::Fixed(first) = &mut spr[0] {
            *first = first
                .with_dual_role_power(true)
                .with_dual_role_data(true)
                .with_frs_current(self.setup.fast_swap);
        }
        let extended = SinkCapsExtended {
            sink_modes: self.setup.sink_modes,
            spr_pdp_w: [1, 100, 100],
            epr_pdp_w: if epr.is_empty() {
                [0; 3]
            } else {
                [1, 240, 240]
            },
            ..Default::default()
        };
        Party::new(async move {
            let sink = pd_sink::Config {
                spr: &spr,
                epr: &epr,
                extended,
                no_usb_suspend: true,
            };
            if dual {
                let config = pd_drp::Config { sink, source };
                let exit = pd_drp::run(&mut phy, &mut supply, &mut policy, config, role).await;
                return format!("{exit:?}");
            }
            match role {
                PowerRole::Source => {
                    let exit = pd_source::run(&mut phy, &mut supply, &mut policy, source).await;
                    format!("{exit:?}")
                }
                PowerRole::Sink => {
                    let exit = pd_sink::run(&mut phy, &mut policy, sink).await;
                    format!("{exit:?}")
                }
            }
        })
    }

    fn source_config(&self, dual: bool) -> pd_source::Config {
        let power = self.setup.power;
        pd_source::Config {
            maximum_pdp: Mw(power.maximum_w * 1_000),
            guaranteed_pdp: Mw(power.guaranteed_w * 1_000),
            dynamic_power: false,
            epr: power.maximum_w > 100,
            cable: match self.setup.marker {
                Some(_) => CableConnection::Marked,
                None => CableConnection::Unmarked,
            },
            usb_communications: true,
            dual_role_data: true,
            dual_role_power: dual,
            usb_suspend: false,
            extended: LocalSourceCaps::default(),
        }
    }

    fn boot_sink(&mut self) {
        let node = self.with(|w| {
            let node = w.role(Node::Sink);
            w.wire.attach(node);
            node
        });
        self.parties[node as usize] = Some(self.boot(node, PowerRole::Sink));
    }

    fn unplug_sink(&mut self) {
        let node = self.with(|w| {
            w.unplugging = true;
            w.role(Node::Sink)
        });
        self.parties[node as usize] = None;
        self.sink_boots_at = None;
        self.with(|w| {
            w.unplugging = false;
            w.wire.leave(node);
            w.signaled = None;
            w.supply_busy[node as usize] = false;
            w.load.reset(Instant::now());
            w.sink.resetting = false;
            w.sink.source = None;
            w.sink.modes.forget();
            w.dual.forget();
        });
    }

    /// USB Type-C on the sink's side: VBUS present means attached. Outside a
    /// Hard Reset, a loss means detached.
    fn follow_vbus(&mut self, was: u8, is: u8) {
        let [source, sink] =
            PORTS.map(|role| self.parties[self.with(|w| w.role(role)) as usize].is_some());
        if is == 2 && was < 2 {
            self.with(|w| w.sink.resetting = false);
            if !sink && source && !self.sink_gave_up {
                self.sink_boots_at = Some(Instant::now() + self.setup.sink_boots_after);
            }
        }
        if is == 0 {
            // When VBUS returns, that is a new attach.
            self.sink_gave_up = false;
        }
        if is == 0 && was > 0 && !self.with(|w| w.sink.resetting) {
            if sink {
                self.with(|w| w.log_port("sink detaches"));
            }
            self.unplug_sink();
        }
    }

    /// An engine returned. Its port disconnects for tErrorRecovery, and the
    /// partner sees a detach.
    fn finished(&mut self, node: Node, exit: String) {
        let working = !exit.contains("HardResetFailed");
        assert!(
            self.setup.recovers && working,
            "{node:?} engine returned {exit}"
        );
        self.with(|w| w.log_port(format!("{node:?} engine returned {exit}")));
        if exit.contains("NoResponse") {
            self.unplug_sink();
            self.sink_gave_up = self.with(|w| w.vbus.at(Instant::now())) >= DISCONNECT;
        } else {
            self.failed = true;
        }
    }

    /// Pull the plug at any moment: both futures are dropped, VBUS and VCONN go.
    pub fn detach(&mut self) {
        self.with(|w| {
            w.unplugging = true;
            w.referee.vbus_removed();
            w.open_since = None;
        });
        self.parties[self.with(|w| w.role(Node::Source)) as usize] = None;
        self.unplug_sink();
        self.with(|w| {
            w.log_port("--- detach ---");
            w.wire.detach();
            w.vbus.limit_ma = None;
            w.vbus.go(0, 650, Instant::now());
        });
        while self.with(|w| w.vbus.moving(Instant::now())) {
            self.advance();
        }
    }

    pub fn faults(&self, faults: impl FnMut(Slot, Node) -> bool + 'static) {
        self.with(|w| w.wire.faults = Box::new(faults));
    }

    pub fn note(&self, text: impl Into<String>) {
        self.with(|w| w.log_port(text));
    }

    pub fn set_rp(&self, rp: Rp) {
        self.with(|w| {
            w.wire.set_rp(w.role(Node::Source), Some(rp));
            w.referee.set_rp(rp, Instant::now());
        });
    }

    /// Put a frame on the wire behind the engine's back.
    pub fn inject(&mut self, node: Node, frame: &[u8], mode: TxMode) {
        let what = What::Message(Sop::Sop, frame.into());
        self.with(|w| w.wire.submit(w.role(node), what, mode, Instant::now()));
        self.run(ms(3));
    }

    // Time.

    /// Run both engines until neither has anything left to do at this instant.
    fn poll(&mut self) {
        if self
            .sink_boots_at
            .take_if(|at| *at <= Instant::now())
            .is_some()
        {
            self.boot_sink();
        }
        let ready = |party: &Option<Party>| {
            party
                .as_ref()
                .is_some_and(|party| party.flag.0.load(Ordering::Relaxed))
        };
        if !self.parties.iter().any(ready) {
            return;
        }
        for round in 0.. {
            assert!(round < 1_000, "an engine spins without letting time pass");
            let mut idle = true;
            for node in PORTS {
                let Some(party) = self.parties[node as usize]
                    .as_mut()
                    .filter(|p| p.flag.0.swap(false, Ordering::Relaxed))
                else {
                    continue;
                };
                idle = false;
                let mut context = Context::from_waker(&party.waker);
                if let Poll::Ready(exit) = party.engine.as_mut().poll(&mut context) {
                    self.parties[node as usize] = None;
                    let role = self.with(|w| w.role(node));
                    self.finished(role, exit);
                }
            }
            // Something one engine did may concern the other immediately.
            if self.with(|w| w.wire.run(Instant::now())) {
                self.wake();
            } else if idle {
                return;
            }
        }
    }

    fn wake(&self) {
        for party in self.parties.iter().flatten() {
            party.flag.0.store(true, Ordering::Relaxed);
        }
    }

    /// Move the clock to the next event, by one millisecond at most or by
    /// 100 µs while VBUS moves. Then let the engines run.
    fn advance(&mut self) {
        let now = Instant::now();
        let (next, zone) = self.with(|w| {
            let step = if w.vbus.moving(now) { 100 } else { 1_000 };
            let due = [w.wire.next_due(), w.load.next_due()]
                .into_iter()
                .flatten()
                .min();
            let limit = now + Duration::from_micros(step);
            (
                due.map_or(limit, |due| due.clamp(now, limit)),
                vbus_zone(w.vbus.at(now)),
            )
        });
        MockDriver::get().advance(next - now);
        let (news, now_in) = self.with(|w| {
            let mv = w.vbus.at(next);
            w.load.track(next, mv);
            let load = w.load.at(mv);
            w.referee.check_power(next, mv, load, w.vbus.limit_ma);
            (w.wire.run(next), vbus_zone(mv))
        });
        self.follow_vbus(zone, now_in);
        if news || now_in != zone {
            self.wake();
        }
        self.poll();
        // Rd at both ends, after a Hard Reset in the middle of a swap: USB
        // Type-C sees a detach after tPDDebounce.
        let open = self
            .with(|w| !w.referee.swapping() && w.open_since.is_some_and(|at| next - at >= ms(25)));
        if open && !self.failed {
            self.with(|w| w.log_port("nobody presents Rp"));
            self.failed = true;
        }
        if std::mem::take(&mut self.failed) {
            self.recoveries += 1;
            self.detach();
            self.run(ms(25));
            self.attach();
        }
    }

    pub fn run(&mut self, time: Duration) {
        let end = Instant::now() + time;
        self.poll();
        while Instant::now() < end {
            self.advance();
        }
    }

    /// Run until `done`, and return how long it took.
    pub fn until(
        &mut self,
        limit: Duration,
        what: &str,
        done: impl Fn(&Inner) -> bool,
    ) -> Duration {
        let start = Instant::now();
        self.poll();
        while !self.with(|w| done(w)) {
            let took = Instant::now() - start;
            assert!(took < limit, "{what}: not within {} ms", limit.as_millis());
            self.advance();
        }
        Instant::now() - start
    }

    // Applications.

    pub fn command_source(&self, command: pd_source::Command) {
        let source = self.with(|w| w.role(Node::Source));
        let by_itself = self.setup.signals_by_itself
            && self.setup.dual[source as usize]
            && self.setup.fast_swap != FrsCurrent::NotSupported
            && self.with(|w| w.contract().is_some());
        if command == pd_source::Command::FastRoleSwap && by_itself {
            let superfluous = self.with(|w| {
                let (now, port) = (Instant::now(), w.role(Node::Source));
                w.log_port("the hardware of the source signals");
                w.lose_power(now);
                w.wire.signal_by_itself(port, now);
                w.signaled = Some((port, now));
                w.vconn_dice.below(4) == 0
            });
            if !superfluous {
                return self.wake();
            }
        }
        self.with(|w| {
            w.log_port(format!("source command: {command:?}"));
            w.source.commands.push_back(command);
        });
        self.wake();
    }

    pub fn command_sink(&self, command: pd_sink::Command) {
        self.with(|w| {
            w.log_port(format!("sink command: {command:?}"));
            w.sink.commands.push_back(command);
        });
        self.wake();
    }

    /// Let one application do something with modes, mostly the DFP's.
    pub fn random_mode(&self, dice: u64) {
        let node = match dice {
            0 => Node::Source,
            1 => Node::Sink,
            _ => self.with(|w| w.referee.dfp()).unwrap_or(Node::Source),
        };
        if node == Node::Source {
            let step = self.with(|w| w.source.modes.random());
            self.command_source(source_step(step));
        } else {
            let step = self.with(|w| w.sink.modes.random());
            self.command_sink(sink_step(step));
        }
    }

    pub fn random_payload(&self, from_source: bool) {
        let step = self.with(|w| w.payloads.random());
        if from_source {
            self.command_source(source_step(step));
        } else {
            self.command_sink(sink_step(step));
        }
    }

    pub fn want(&self, want: Want) {
        self.with(|w| w.sink.want = want);
    }

    /// Forget the events so far, so that `until` waits for new ones.
    pub fn clear_events(&self) {
        self.with(|w| {
            w.source.events.clear();
            w.sink.events.clear();
        });
    }

    /// The contract both sides and the supply agree on.
    pub fn contract(&self) -> Option<Point> {
        self.with(|w| w.contract())
    }

    /// Wait for a contract at this point that is still there 100 ms later.
    pub fn expect(&mut self, limit: Duration, mv: u32, ma: u32) -> Point {
        let at_point = |w: &Inner| {
            w.contract().is_some_and(|c| c.max_mv == mv && c.ma == ma)
                && w.vbus.at(Instant::now()) == mv
                && w.load.at(mv) == ma
        };
        let what = format!("contract for {mv} mV, {ma} mA");
        self.until(limit, &what, at_point);
        self.run(ms(100));
        // A renewed contract for the same point is fine.
        self.until(ms(600), &what, at_point);
        self.contract().expect("just seen")
    }

    /// New supplies from now on. The source still has to advertise them.
    pub fn offer(&self, power: Power) {
        let offer = Offer::new(&power.spr(), &power.epr()).expect("valid offer");
        self.with(|w| w.source.offer = Some(offer));
    }

    /// Ask for another operating point of the present offer.
    pub fn request(&mut self, want: Want) {
        self.want(want);
        let request = self.with(|w| {
            let source = w.sink.source.as_ref().expect("an offer");
            choose(source, want).expect("a matching supply")
        });
        self.command_sink(pd_sink::Command::Request(request));
    }

    /// Give a command until it is carried out: the partner may be faster, or
    /// the source may just be using the line.
    pub fn ask_sink(&mut self, command: pd_sink::Command, done: impl Fn(&pd_sink::Event) -> bool) {
        use pd_sink::Event as E;
        let unclear = self.vconn_unclear();
        for _ in 0..10 {
            let seen = self.with(|w| w.sink.events.len());
            self.command_sink(command);
            self.until(ms(2_000), &format!("{command:?}"), |w| {
                w.sink.events[seen..].iter().any(|event| {
                    let retry = [E::Deferred(command), E::Interrupted, E::InvalidCommand];
                    done(event) || retry.contains(event) || unclear && *event == E::HardReset
                })
            });
            if unclear && self.with(|w| w.sink.events[seen..].contains(&E::HardReset)) {
                self.settle(ms(12_000));
            }
            if self.with(|w| w.sink.events[seen..].iter().any(&done)) {
                return;
            }
            self.run(ms(150));
        }
        panic!("{command:?} never succeeds");
    }

    pub fn ask_source(
        &mut self,
        command: pd_source::Command,
        done: impl Fn(&pd_source::Event) -> bool,
    ) {
        use pd_source::Event as E;
        let unclear = self.vconn_unclear();
        for _ in 0..10 {
            let seen = self.with(|w| w.source.events.len());
            self.command_source(command);
            self.until(ms(2_000), &format!("{command:?}"), |w| {
                w.source.events[seen..].iter().any(|event| {
                    let retry = [E::Interrupted, E::InvalidCommand];
                    done(event) || retry.contains(event) || unclear && *event == E::HardReset
                })
            });
            if unclear && self.with(|w| w.source.events[seen..].contains(&E::HardReset)) {
                self.settle(ms(12_000));
            }
            if self.with(|w| w.source.events[seen..].iter().any(&done)) {
                return;
            }
            self.run(ms(150));
        }
        panic!("{command:?} never succeeds");
    }

    /// Wait for a contract that lasts for 300 ms. Returns when it began.
    pub fn settle(&mut self, limit: Duration) -> Duration {
        let start = Instant::now();
        let ready =
            |w: &Inner| w.contract().is_some() && !w.supply_moves() && w.referee.line_released();
        loop {
            self.until(limit, "a contract", ready);
            let (since, resets) = (Instant::now(), self.resets());
            self.run(ms(300));
            if self.with(|w| ready(w)) && self.resets() == resets {
                return since - start;
            }
        }
    }

    /// There is a contract, and both sides can still start a sequence.
    pub fn assert_working(&mut self) {
        self.settle(ms(12_000));
        let contract = |event: &pd_sink::Event| matches!(event, pd_sink::Event::Contract(_));
        self.ask_sink(pd_sink::Command::GetSourceCapabilities, contract);
        if !self.setup.scripted {
            let query = pd_source::Command::Query(pd_source::Query::SinkCapabilities);
            self.ask_source(query, |event| {
                matches!(
                    event,
                    pd_source::Event::Reply(pd_source::Reply::SinkCapabilities(_))
                )
            });
        }
        self.until(ms(1_000), "a quiet line", |w| {
            w.contract().is_some() && w.referee.line_released()
        });
        if !self.setup.scripted {
            self.with(|w| w.compare_modes());
        }
    }

    /// Nobody or both have ended up as VCONN Source, because an Accept or
    /// PS_RDY got lost for good. The next use of VCONN ends in a Hard Reset.
    pub fn vconn_unclear(&self) -> bool {
        self.setup.marker.is_some()
            && self.with(|w| w.wire.vconn(Node::Source) == w.wire.vconn(Node::Sink))
    }

    /// The applications have heard the end of what they wanted, and know who
    /// supplies VCONN.
    pub fn assert_informed(&self) {
        let marked = self.setup.marker.is_some();
        self.with(|w| {
            w.ledger.assert_settled();
            let real = PORTS.map(|port| w.wire.vconn(port));
            assert!(!marked || w.ledger.vconn == real, "VCONN is {real:?}");
        });
    }

    /// How often a plug did not even acknowledge Soft_Reset.
    pub fn silent_cables(&self) -> usize {
        use pd_source::CableSyncError::NoGoodCrc;
        self.with(|w| {
            let source = |e: &&_| matches!(e, pd_source::Event::CableSyncFailed(_, NoGoodCrc));
            let sink = |e: &&_| matches!(e, pd_sink::Event::CableSyncFailed(_, NoGoodCrc));
            let count = w.source.events.iter().filter(source).count();
            count + w.sink.events.iter().filter(sink).count()
        })
    }

    pub fn sink_saw(&self, wanted: impl Fn(&pd_sink::Event) -> bool) -> bool {
        self.with(|w| w.sink.events.iter().any(wanted))
    }

    pub fn source_saw(&self, wanted: impl Fn(&pd_source::Event) -> bool) -> bool {
        self.with(|w| w.source.events.iter().any(wanted))
    }

    /// Hard Resets and Soft Resets on the wire since the last attach.
    pub fn resets(&self) -> (usize, usize) {
        self.with(|w| (w.referee.hard_resets, w.referee.soft_resets))
    }
}

impl Inner {
    /// Whoever controls a mode knows less than whoever follows: an ACK may get
    /// lost, but nobody enters a mode without one (§8.6.4).
    pub fn compare_modes(&self) {
        use pd_source::ModeTarget::Partner;
        let (source, sink) = (&self.source.modes, &self.sink.modes);
        assert!(!source.resetting && !sink.resetting, "a Data Reset hangs");
        let Some(dfp) = self.referee.dfp() else {
            return;
        };
        let (dfp, ufp) = if dfp == Node::Source {
            (source, sink)
        } else {
            (sink, source)
        };
        // An unanswered request leaves the outcome open.
        let [partner_asked, plug_asked] = self.referee.asked_usb.map(|asked| asked.is_some());
        let usb = dfp.usb.filter(|_| !partner_asked);
        assert!(usb.is_none() || usb == ufp.usb, "USB modes differ");
        let cable = dfp.cable_usb.filter(|_| !plug_asked);
        let cable = cable.map(|usb| usb.raw());
        assert!(cable.is_none() || cable == self.wire.plug.usb, "{cable:?}");
        let (dfp, ufp) = (&dfp.active, &ufp.active);
        for mode in dfp {
            if mode.target == Partner {
                assert!(ufp.contains(mode), "the UFP is not in {mode:?}: {ufp:?}");
            } else {
                let in_mode = self.wire.plug.in_mode || self.referee.exit_displaced;
                assert!(in_mode, "the plug is not in {mode:?}");
            }
        }
        assert!(ufp.iter().all(|mode| mode.target == Partner), "{ufp:?}");
    }

    pub fn sink_has_vconn(&self) -> bool {
        self.wire.vconn(self.role(Node::Sink))
    }

    /// The scripted source reports no events and is taken at its word.
    pub fn contract(&self) -> Option<Point> {
        let agreed = self.referee.contract?;
        let sink = self.sink.events.iter().rev().find_map(|event| match event {
            pd_sink::Event::Contract(request) => Some(Some(request.rdo())),
            pd_sink::Event::HardReset | pd_sink::Event::Transition { .. } => Some(None),
            _ => None,
        });
        let source = self
            .source
            .events
            .iter()
            .rev()
            .find_map(|event| match event {
                pd_source::Event::Contract(request) => Some(Some(request.rdo())),
                pd_source::Event::HardReset | pd_source::Event::Transition(_) => Some(None),
                _ => None,
            });
        let same = |side: Option<Option<_>>| side.is_none_or(|rdo| rdo == Some(agreed.rdo));
        (same(sink) && same(source) && self.sink.source.is_some()).then_some(agreed)
    }
}
