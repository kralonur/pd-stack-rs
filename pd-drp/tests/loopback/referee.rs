//! Checks what crosses the wire and the VBUS pin against the specification,
//! without asking either engine. Any violation panics; the bench then prints
//! the trace. Section and table numbers refer to R3.3 V1.0.

use embassy_time::Instant;
use pd_message::enter_usb::EnterUsb;
use pd_message::epr_mode::{EprModeAction as Action, EprModeObject};
use pd_message::extended::{Assembler, ChunkProgress, ExtendedControl as Ec};
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::pdo::SourcePdo;
use pd_message::rdo::Rdo;
use pd_message::vdm::{Command, CommandType, SvdmVersion, VdmHeader};
use pd_message::{Body, DataRole, Message, MessageType, PowerRole, SpecRevision};
use pd_phy::{Roles, Rp, Sop, TxError, TxMode};

use crate::bench::ms;
use crate::modes::PLUG_SVID;
use crate::plug::Marker;
use crate::power::SWAP_STANDBY_MA;
use crate::wire::{Node, Notice};

/// This port's USB Type-C Current.
pub const TYPE_C_MA: u32 = 3_000;
/// iSnkStdby (Table 4.8) and pSnkStdby (PD 2.0 §7.2.3).
const STANDBY_MA: u32 = 500;
const STANDBY_MW: u32 = 2_500;

/// An operating point, decoded from the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Point {
    pub pdo: SourcePdo,
    pub rdo: Rdo,
    pub min_mv: u32,
    pub max_mv: u32,
    pub ma: u32,
}

impl Point {
    fn decode(pdo: SourcePdo, rdo: Rdo) -> Self {
        let (min_mv, max_mv, ma) = match pdo {
            SourcePdo::Fixed(p) => (p.voltage().0, p.voltage().0, rdo.fixed_current().0),
            SourcePdo::Variable(p) => (p.min_voltage().0, p.max_voltage().0, rdo.fixed_current().0),
            SourcePdo::Battery(p) => (
                p.min_voltage().0,
                p.max_voltage().0,
                rdo.battery_power().0 * 1_000 / p.min_voltage().0,
            ),
            SourcePdo::Pps(_) => (
                rdo.pps_voltage().0,
                rdo.pps_voltage().0,
                rdo.apdo_current().0,
            ),
            SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => (
                rdo.avs_voltage().0,
                rdo.avs_voltage().0,
                rdo.apdo_current().0,
            ),
            SourcePdo::Invalid(raw) => panic!("request for the invalid object {raw:08x}"),
        };
        Self {
            pdo,
            rdo,
            min_mv,
            max_mv,
            ma,
        }
    }

    /// Does this stay inside the object it refers to?
    fn fits(&self) -> bool {
        match self.pdo {
            SourcePdo::Fixed(p) => self.ma <= p.max_current().0,
            SourcePdo::Variable(p) => self.ma <= p.max_current().0,
            SourcePdo::Battery(p) => self.rdo.battery_power() <= p.max_power(),
            SourcePdo::Pps(p) => {
                (p.min_voltage().0..=p.max_voltage().0).contains(&self.max_mv)
                    && self.ma <= p.max_current().0
            }
            SourcePdo::SprAvs(p) => {
                let (max_mv, max_ma) = match (self.max_mv, p.max_current_20v().0) {
                    (..=15_000, _) => (15_000, p.max_current_15v().0),
                    (_, 0) => (0, 0),
                    (_, ma) => (20_000, ma),
                };
                (9_000..=max_mv).contains(&self.max_mv) && self.ma <= max_ma
            }
            SourcePdo::EprAvs(p) => {
                (15_000..=p.max_voltage().0).contains(&self.max_mv)
                    && self.ma <= 5_000
                    && u64::from(self.max_mv) * u64::from(self.ma) <= u64::from(p.power().0) * 1_000
            }
            SourcePdo::Invalid(_) => false,
        }
    }

    fn small_step(&self) -> u32 {
        match self.pdo {
            SourcePdo::Pps(_) => 500,
            SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => 1_000,
            _ => 0,
        }
    }
}

fn is_range(pdo: SourcePdo) -> bool {
    matches!(pdo, SourcePdo::Battery(_) | SourcePdo::Variable(_))
}

/// Must the sink go to standby for this change (§4.2.3, Table 4.6)? `None` is 5 V.
fn needs_standby(old: Option<Point>, new: Point) -> bool {
    let from = old.map_or(5_000, |old| old.max_mv);
    if is_range(new.pdo) || old.is_some_and(|old| is_range(old.pdo)) {
        return true;
    }
    match old {
        Some(old) if same_pps(old, new) => false,
        Some(old) if old.small_step() != 0 => new.max_mv > from + old.small_step(),
        _ => new.max_mv > from + new.small_step(),
    }
}

fn same_pps(old: Point, new: Point) -> bool {
    matches!(new.pdo, SourcePdo::Pps(_))
        && old.pdo == new.pdo
        && old.rdo.position() == new.rdo.position()
}

/// Milliseconds the supply may take for a change (Table 4.7), and by when
/// PS_RDY must start after the GoodCRC of Accept.
pub fn time_limits(old: Option<Point>, new: Point, epr: bool) -> (u64, u64) {
    let step = old.map_or(5_000, |old| old.max_mv).abs_diff(new.max_mv);
    match (old, new.pdo) {
        (Some(old), SourcePdo::Pps(_)) if same_pps(old, new) => {
            // A changed current limit may take tPpsCLProgramSettle.
            if step <= 500 && old.ma == new.ma {
                (25, 25)
            } else {
                (275, 275)
            }
        }
        // From Fixed Supply the same step counts as small (Table 4.6).
        (Some(old), SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_))
            if step <= 1_000 && !is_range(old.pdo) && !matches!(old.pdo, SourcePdo::Pps(_)) =>
        {
            (50, 50)
        }
        _ if epr => (720, 760),
        _ => (285, 325),
    }
}

/// vSrcNew plus vSrcValid (Table 4.7): ±5 % and ±0.5 V.
fn volts(min_mv: u32, max_mv: u32) -> (u32, u32) {
    (min_mv * 95 / 100 - 500, max_mv * 105 / 100 + 500)
}

/// What an Accept will agree to.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Open {
    Nothing,
    /// DR_Swap from this port.
    Data(Node),
    Power(Point),
    /// PR_Swap
    PowerRole,
    Vconn,
    SoftReset,
    DataReset,
    EnterUsb,
}

/// Accepted, but not complete (§7.1.2).
#[derive(Debug, Clone, Copy)]
struct DataReset {
    accepted: Instant,
    /// Since when the DFP has known that VCONN is off.
    vconn_off: Option<Instant>,
}

/// Exchange of power roles (§§4.3, 7.10, 7.11 and 10.4). The messages of a
/// PR_Swap count from its Accept on.
#[derive(Debug, Clone, Copy)]
struct PowerSwap {
    /// When the Fast Role Swap signal began.
    signaled: Option<Instant>,
    step: SwapStep,
    /// When the last step was heard.
    since: Instant,
    /// Since when VBUS has been low enough for the next step.
    level: Option<Instant>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SwapStep {
    /// The new source has seen the signal and has to send FR_Swap.
    Signaled,
    Asked,
    /// The old source has to go off, and to say so as a sink.
    Accepted,
    /// The new source has to come on, and to say so as a source.
    Off,
}

/// Accepted, but no PS_RDY yet.
#[derive(Debug, Clone, Copy)]
struct Change {
    to: Point,
    /// GoodCRC of Accept, once the source has it.
    source_knows: Option<Instant>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Rail {
    Contract,
    /// Hard Reset: anywhere below this maximum.
    Falling(u32),
    /// Reached vSafe0V at this time, next stop 5 V.
    Rising(Instant),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    /// First message of an atomic message sequence.
    Start,
    /// Part of the sequence that is under way.
    Within,
    /// Allowed as both, or exempt from collision avoidance.
    Either,
}

struct Last {
    from: Node,
    kind: MessageType,
    /// Extended Control type or EPR_Mode action.
    detail: Option<Detail>,
    after_soft_reset: bool,
    /// Accept of a DR_Swap.
    data_swap: bool,
    more_chunks: bool,
    at: Instant,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Detail {
    Control(Ec),
    Epr(Action),
}

/// A message to the partner or the plug, without MessageID and roles.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Request {
    from: Node,
    sop: Sop,
    kind: MessageType,
    payload: Vec<u8>,
    /// The sender has seen the GoodCRC. Otherwise it does not know that there is
    /// an answer.
    confirmed: bool,
}

impl Request {
    fn new(from: Node, sop: Sop, frame: &[u8]) -> Self {
        let kind = parse(frame).message_type();
        let payload = frame[2..].to_vec();
        Self {
            from,
            sop,
            kind,
            payload,
            confirmed: false,
        }
    }

    fn repeats(&self, other: &Self) -> bool {
        (self.from, self.sop, self.kind) == (other.from, other.sop, other.kind)
            && self.payload == other.payload
    }
}

/// The first offer after VBUS has come up (tFirstSourceCap).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FirstOffer {
    BeforeVbus,
    Since(Instant),
}

/// DFP with Rp, UFP with Rd.
const ATTACHED: [DataRole; 2] = [DataRole::Dfp, DataRole::Ufp];

pub struct Referee {
    marker: Option<Marker>,
    /// The newest SOP message that got through.
    last: Option<Last>,
    open: Open,
    soft_reset_at: Option<Instant>,
    source_in_epr: bool,
    /// What was heard of the message that each port sends, and when.
    copies: [Option<(Vec<u8>, Instant)>; 2],
    /// Data roles that the messages have established, and those that each PHY
    /// puts into its GoodCRC.
    data: [DataRole; 2],
    phy_data: [DataRole; 2],
    phy_power: [PowerRole; 2],
    /// Only one side has reset its modes.
    modes_unclear: bool,
    /// The Accept of a DR_Swap may have arrived although nobody confirmed it.
    roles_unclear: bool,
    /// A message from the partner displaced Exit Mode to a plug, which may have
    /// left the mode all the same. The port has to repeat the command.
    pub exit_displaced: bool,
    change: Option<Change>,
    data_reset: Option<DataReset>,
    swap: Option<PowerSwap>,
    /// Until when a Hard Reset may be too late to stop the first step.
    swap_overtaken: Option<Instant>,
    /// A new source may only advertise after this time.
    swapped_at: Option<Instant>,
    first_offer: Option<FirstOffer>,
    /// The last message on SOP and on SOP′, as long as it may be refused, and
    /// what was refused at which time.
    asked: [Option<Request>; 2],
    refused: Vec<(Request, Instant)>,
    /// Who wants to exchange VCONN, and whether the other port knows that it has
    /// accepted.
    vconn_asked: Option<(Node, bool)>,
    /// When a port gave VCONN away at its partner's request, and as what.
    vconn_lost: [Option<(Instant, DataRole)>; 2],
    /// The Explicit Contract as the sink understands it. `None`: default 5 V.
    pub contract: Option<Point>,
    /// Change that a Hard Reset has just overtaken, and for how long.
    overtaken: Option<(Instant, Change)>,
    /// Contract that VBUS follows.
    supplied: Option<Point>,
    offer: Vec<u32>,
    block: Assembler,
    pub rev2: bool,
    /// EPR Mode, and the entry sequence that leads there.
    pub epr: bool,
    entering: bool,
    rp: Rp,
    rp_since: Instant,
    vconn: [bool; 2],
    /// VCONN did not come up at this port outside a swap. It still owes it to the
    /// cable, as long as the partner does not take over.
    vconn_failed: [bool; 2],
    /// tVconnSourceOn after Accept, even if a Soft Reset ends the sequence.
    vconn_moves_until: Option<Instant>,
    rail: Rail,
    /// Hard Reset that VBUS has to follow. `None` while it was coming up anyway.
    reset_at: Option<Instant>,
    powering_up: bool,
    /// Highest load now, and a lower one from a later time.
    load_ma: u32,
    load_drop: Option<(Instant, u32)>,
    /// False after a lost Hard Reset: one partner still lives in the old
    /// session, so its messages make no sense to the other.
    in_step: bool,
    ids: [Option<u8>; 2],
    /// Unanswered Discover Identity messages on SOP′ since VCONN came on.
    unanswered: u8,
    pub hard_resets: usize,
    pub soft_resets: usize,
    pub vbus_cycles: usize,
    pub data_resets: usize,
    pub power_swaps: usize,
    pub fast_swaps: usize,
    /// A test makes the sink see a signal that nobody has sent.
    pub false_alarm: bool,
    /// Enter_USB to the partner and to the plug that nobody has answered.
    pub asked_usb: [Option<EnterUsb>; 2],
}

impl Referee {
    pub fn new(marker: Option<Marker>, now: Instant) -> Self {
        Self {
            marker,
            last: None,
            open: Open::Nothing,
            soft_reset_at: None,
            source_in_epr: false,
            copies: [None, None],
            data: ATTACHED,
            phy_data: ATTACHED,
            phy_power: [PowerRole::Source, PowerRole::Sink],
            modes_unclear: false,
            roles_unclear: false,
            exit_displaced: false,
            change: None,
            data_reset: None,
            swap: None,
            swap_overtaken: None,
            swapped_at: None,
            first_offer: None,
            asked: [None, None],
            refused: Vec::new(),
            vconn_asked: None,
            vconn_lost: [None; 2],
            overtaken: None,
            contract: None,
            supplied: None,
            offer: Vec::new(),
            block: Assembler::new(),
            rev2: false,
            epr: false,
            entering: false,
            rp: Rp::TypeC,
            rp_since: now,
            vconn: [false; 2],
            vconn_failed: [false; 2],
            vconn_moves_until: None,
            rail: Rail::Rising(Instant::MIN),
            reset_at: None,
            powering_up: true,
            load_ma: TYPE_C_MA,
            load_drop: None,
            in_step: true,
            ids: [None; 2],
            unanswered: 0,
            hard_resets: 0,
            soft_resets: 0,
            vbus_cycles: 0,
            data_resets: 0,
            power_swaps: 0,
            fast_swaps: 0,
            false_alarm: false,
            asked_usb: [None; 2],
        }
    }

    /// Rp has moved to the other port. Data roles, VCONN and MessageIDs stay
    /// with their ports.
    pub fn flip(&mut self) {
        assert!(
            (self.swap).is_none_or(|swap| swap.step == SwapStep::Off),
            "Rp before the old source is off"
        );
        self.copies.swap(0, 1);
        self.data.swap(0, 1);
        self.phy_data.swap(0, 1);
        self.phy_power.swap(0, 1);
        self.ids.swap(0, 1);
        self.vconn.swap(0, 1);
        self.vconn_failed.swap(0, 1);
        self.vconn_lost.swap(0, 1);
        if let Some(last) = &mut self.last {
            last.from = last.from.partner();
        }
        let requests = self.asked.iter_mut().flatten();
        for request in requests.chain(self.refused.iter_mut().map(|(request, _)| request)) {
            if request.from != Node::Plug {
                request.from = request.from.partner();
            }
        }
        if let Some((from, _)) = &mut self.vconn_asked {
            *from = from.partner();
        }
        if let Open::Data(from) = &mut self.open {
            *from = from.partner();
        }
        self.source_in_epr = false;
    }

    pub fn swapping(&self) -> bool {
        self.swap.is_some()
    }

    /// The old source is off, and the new one may switch VBUS on.
    pub fn vbus_changes_hands(&self) -> bool {
        self.swap.is_some_and(|swap| swap.step == SwapStep::Off) && self.reset_at.is_none()
    }

    pub fn fast_swapping(&self) -> bool {
        self.swap.is_some_and(|swap| swap.signaled.is_some())
    }

    fn begin_swap(&mut self, signaled: bool, now: Instant) {
        self.forget_session();
        self.contract = None;
        self.change = None;
        self.swap = Some(PowerSwap {
            signaled: signaled.then_some(now),
            step: if signaled {
                SwapStep::Signaled
            } else {
                SwapStep::Accepted
            },
            since: now,
            level: None,
        });
        // tSnkSwapStdby is 15 ms. In a Fast Role Swap the new sink may draw
        // iSnkStdby at once.
        if self.in_step {
            self.load_drop = Some(if signaled {
                (now + ms(1), STANDBY_MA)
            } else {
                (now + ms(17), SWAP_STANDBY_MA)
            });
        }
    }

    /// The old source has lost its power and is about to signal that.
    pub fn power_lost(&mut self, now: Instant) {
        if self.contract.is_none() && self.reset_at.is_some_and(|at| now - at <= ms(5)) {
            // The source has not noticed the Hard Reset yet.
            return;
        }
        assert!(
            self.supplied.is_some() || self.swap.is_some() || !self.in_step,
            "a Fast Role Swap needs an Explicit Contract (§7.11)"
        );
        let highest = |point: Option<Point>| point.map_or(5_000, |point| point.max_mv);
        let change = self.change.or(self.overtaken.map(|(_, change)| change));
        let max = highest(self.supplied).max(highest(change.map(|change| change.to)));
        // The signal voids an Accept that the engine has not seen yet. That of
        // the source as well, if it is the one that waits for an answer.
        let swapping_data =
            (self.last.as_ref()).is_some_and(|last| last.data_swap && now - last.at <= ms(5));
        self.roles_unclear |= swapping_data;
        self.begin_swap(true, now);
        self.rail = Rail::Falling(volts(5_000, max).1);
        self.supplied = None;
    }

    /// The sink has not seen the signal of a Fast Role Swap yet.
    fn crosses_signal(&self, from: Node, now: Instant) -> bool {
        self.swap.is_some_and(|swap| {
            swap.step == SwapStep::Signaled && from == Node::Sink && now - swap.since < ms(1)
        })
    }

    /// Whether a message fits into the swap that is under way.
    fn check_swap(&self, from: Node, kind: MessageType, now: Instant) {
        let Some(swap) = self.swap.filter(|_| self.in_step) else {
            return;
        };
        if self.crosses_signal(from, now) && kind != MessageType::Control(C::FrSwap) {
            return;
        }
        let (who, what) = match swap.step {
            SwapStep::Signaled => (Node::Sink, C::FrSwap),
            SwapStep::Asked => (Node::Source, C::Accept),
            SwapStep::Accepted | SwapStep::Off => (Node::Source, C::PsRdy),
        };
        assert_eq!(
            (from, kind),
            (who, MessageType::Control(what)),
            "in a power role swap after {:?}",
            swap.step
        );
        let took = now - swap.since;
        if swap.step == SwapStep::Signaled {
            assert!(took <= ms(15), "FR_Swap after {took:?} (tFRSwapInit)");
        }
    }

    /// PS_RDY in a swap. The old source says it as a sink.
    fn check_swap_ready(&self, swap: PowerSwap, vbus_mv: u32, moving: bool, now: Instant) {
        let took = now - swap.since;
        let ready = swap.level.map(|at| now - at.max(swap.since));
        let fast = swap.signaled.is_some();
        match (fast, swap.step) {
            (_, SwapStep::Accepted) if self.phy_power[0] != PowerRole::Sink => {
                panic!("off with Rp");
            }
            (false, SwapStep::Accepted) => {
                assert!(vbus_mv < 800, "off with VBUS at {vbus_mv} mV");
                assert!(took <= ms(690), "off after {took:?} (tSrcSwapStdby)");
            }
            (false, SwapStep::Off) => {
                assert!(
                    !moving && (4_750..=5_500).contains(&vbus_mv),
                    "on with VBUS at {vbus_mv} mV"
                );
                assert!(took <= ms(280), "on after {took:?} (tNewSrc)");
            }
            (true, SwapStep::Accepted) => {
                let ready = ready.expect("off with VBUS above vSafe5V");
                assert!(ready <= ms(15), "off after {ready:?} (tFRSwap5V)");
            }
            (true, SwapStep::Off) => {
                assert!(
                    (4_750..=5_500).contains(&vbus_mv),
                    "on with VBUS at {vbus_mv} mV"
                );
                let ready = ready.expect("VBUS is at 5 V");
                assert!(ready <= ms(15), "on after {ready:?} (tFRSwapComplete)");
            }
            _ => panic!("PS_RDY after {:?}", swap.step),
        }
    }

    /// A message of the swap got through.
    fn swap_goes_on(&mut self, kind: C, now: Instant) {
        let Some(swap) = &mut self.swap else { return };
        swap.step = match (swap.step, kind) {
            (SwapStep::Signaled, C::FrSwap) => SwapStep::Asked,
            (SwapStep::Asked, C::Accept) => SwapStep::Accepted,
            (SwapStep::Accepted, C::PsRdy) => SwapStep::Off,
            (SwapStep::Off, C::PsRdy) => {
                if swap.signaled.is_some() {
                    self.fast_swaps += 1;
                } else {
                    self.power_swaps += 1;
                }
                self.swap = None;
                self.swapped_at = Some(now);
                self.rail = Rail::Contract;
                self.supplied = None;
                self.load_drop = None;
                self.load_ma = TYPE_C_MA;
                return;
            }
            (step, _) => {
                assert!(!self.in_step, "{kind:?} after {step:?}");
                step
            }
        };
        swap.since = now;
    }

    /// The new source switches VBUS on.
    pub fn new_source_on(&mut self) {
        let step = self.swap.map(|swap| swap.step);
        assert_eq!(step, Some(SwapStep::Off), "two sources on VBUS");
        self.first_offer = Some(FirstOffer::BeforeVbus);
    }

    /// The Accept from this side was never confirmed.
    fn sink_did_not_accept(&mut self) {
        self.load_drop = None;
    }

    pub fn see(&mut self, now: Instant, notice: &Notice) {
        if let Notice::Sent {
            from,
            frame,
            outcome: Ok(_),
        } = notice
        {
            self.confirmed(*from, frame);
        }
        match notice {
            Notice::Start {
                from,
                sop,
                frame,
                attempt,
                mode,
            } => self.started(*from, *sop, frame, *attempt, *mode, now),
            Notice::Heard {
                by,
                from,
                sop,
                frame,
                fresh,
            } => {
                let message = parse(frame);
                self.note_refusal(*from, *sop, frame, now);
                match sop {
                    Sop::Sop if *fresh && !self.is_retry(*from, frame, now) => {
                        self.heard(*by, *from, &message, now);
                    }
                    // The sender missed the GoodCRC, so the time to answer runs
                    // from the last copy.
                    Sop::Sop => {
                        if let Some(last) = self.last.as_mut().filter(|last| last.from == *from) {
                            last.at = now;
                        }
                    }
                    Sop::SopPrime if *by == Node::Plug => self.unanswered = 0,
                    _ => {}
                }
            }
            Notice::Sent {
                from: from @ (Node::Source | Node::Sink),
                frame,
                outcome,
            } if self.open == Open::Data(from.partner())
                && parse(frame).message_type() == MessageType::Control(C::Accept) =>
            {
                // The responder changes with the GoodCRC, the initiator has
                // done so with the Accept.
                match outcome {
                    Ok(_) => {
                        self.swap_data(*from);
                        self.open = Open::Nothing;
                    }
                    Err(TxError::NoGoodCrc) => {
                        self.roles_unclear = true;
                        self.open = Open::Nothing;
                    }
                    // Not sent at all, or a Hard Reset settles it.
                    Err(_) => {}
                }
            }
            Notice::Sent {
                from: Node::Source,
                frame,
                outcome: Ok(at),
            } if parse(frame).message_type() == MessageType::Control(C::Accept) => {
                if let Some(change) = &mut self.change {
                    change.source_knows.get_or_insert(*at);
                }
            }
            Notice::Sent {
                from: Node::Source,
                frame,
                outcome: Ok(_),
            } if parse(frame).message_type() == MessageType::Data(D::EprMode) => {
                self.source_in_epr = self.epr;
            }
            Notice::Sent {
                from: Node::Sink,
                frame,
                outcome: Err(TxError::NoGoodCrc),
            } if !self.in_step
                && parse(frame).message_type() == MessageType::Control(C::Accept) =>
            {
                self.sink_did_not_accept();
            }
            Notice::Sent {
                frame,
                outcome: Err(TxError::NoGoodCrc),
                ..
            } if self
                .swap
                .is_some_and(|s| s.step == SwapStep::Accepted && s.signaled.is_none())
                && parse(frame).message_type() == MessageType::Control(C::Accept) =>
            {
                // Only the partner knows that there is a swap.
                self.in_step = false;
                self.sink_did_not_accept();
            }
            // A sink that has accepted counts from the GoodCRC, not from the
            // first copy that got through.
            Notice::Sent {
                from: Node::Sink,
                frame,
                outcome: Ok(at),
            } if self.swap.is_some_and(|s| s.step == SwapStep::Accepted)
                && parse(frame).message_type() == MessageType::Control(C::Accept) =>
            {
                if let Some((until, _)) = &mut self.load_drop {
                    *until = *at + ms(17);
                }
            }
            Notice::Sent {
                from: Node::Source | Node::Sink,
                frame,
                outcome,
            } if parse(frame).message_type() == MessageType::Data(D::VendorDefined) => {
                let vdm = VdmHeader(parse(frame).objects()[0]);
                let command = vdm.command();
                if vdm.svid() == PLUG_SVID
                    && matches!(command, Command::EnterMode | Command::ExitMode)
                {
                    self.exit_displaced =
                        command == Command::ExitMode && *outcome == Err(TxError::Discarded);
                }
            }
            Notice::HardReset { from, heard } => self.hard_reset(*from, *heard, now),
            Notice::FastSwap { heard, .. } => {
                if !heard {
                    self.in_step = false;
                    self.load_drop = None;
                }
            }
            Notice::Sent { .. } | Notice::Lost(_) | Notice::Collision | Notice::CableReset => {}
        }
    }

    fn started(
        &mut self,
        from: Node,
        sop: Sop,
        frame: &[u8],
        attempt: u8,
        mode: TxMode,
        now: Instant,
    ) {
        let message = parse(frame);
        let header = message.header;
        if from == Node::Plug {
            return;
        }
        // Table 6.2, B8 and B5. On SOP′ both are zero for a port.
        let kind = message.message_type();
        // The old source says PS_RDY, and repeats it, as a sink.
        let off = self.phy_power == [PowerRole::Sink; 2] && kind == MessageType::Control(C::PsRdy);
        let (power, data) = match (sop, from) {
            (Sop::Sop, Node::Source) if off => (PowerRole::Sink, self.data[0]),
            (Sop::Sop, Node::Source) => (PowerRole::Source, self.data[0]),
            (Sop::Sop, _) => (PowerRole::Sink, self.data[1]),
            _ => (PowerRole::Sink, DataRole::Ufp),
        };
        let data = if self.roles_unclear && sop == Sop::Sop {
            header.data_role()
        } else {
            data
        };
        assert_eq!(
            (header.power_role(), header.data_role()),
            (power, data),
            "role bits of {from:?} on {sop:?}"
        );
        if sop == Sop::Sop {
            assert_eq!(
                (header.power_role(), header.data_role()),
                (self.phy_power[from as usize], self.phy_data[from as usize]),
                "{from:?}: the PHY has other roles than the message"
            );
        }
        if let Body::Extended { header, payload } = message.body {
            assert!(
                header.chunked() && payload.len() <= 26,
                "neither port supports unchunked messages"
            );
        }
        if sop != Sop::Sop {
            assert!(
                self.vconn[from as usize],
                "{from:?} uses SOP′ without sourcing VCONN (§7.13)"
            );
        }
        if attempt != 0 {
            return;
        }
        if sop == Sop::Sop {
            // One that was displaced goes out again at once, as the same message.
            self.copies[from as usize].take_if(|(_, at)| now - *at > ms(4));
        }
        self.check_swap(from, kind, now);
        if kind == MessageType::Data(D::SourceCapabilities)
            && from == Node::Source
            && let Some(at) = self.swapped_at.take()
        {
            let took = now - at;
            assert!(
                took >= ms(20),
                "offer {took:?} after a swap (tSwapSourceStart)"
            );
        }
        if kind == MessageType::Data(D::SourceCapabilities)
            && from == Node::Source
            && let Some(FirstOffer::Since(at)) = self.first_offer.take()
        {
            let took = now - at;
            assert!(
                took <= ms(250),
                "first offer after {took:?} (tFirstSourceCap)"
            );
        }
        let soft_reset = kind == MessageType::Control(C::SoftReset);
        if sop == Sop::Sop {
            if soft_reset {
                assert_eq!(header.message_id(), 0, "Soft_Reset always has MessageID 0");
                self.ids = [None; 2];
            } else if self.in_step {
                assert_ne!(
                    self.ids[from as usize],
                    Some(header.message_id()),
                    "{from:?} repeats a MessageID: its partner will ignore the message (§7.32.1.2)"
                );
            }
        } else if matches!(message.objects(), [word] if VdmHeader(*word).is_discover_identity()) {
            self.unanswered += 1;
            assert!(self.unanswered <= 20, "nDiscoverIdentityCount exceeded");
        }

        if message.message_type() == MessageType::Data(D::VendorDefined) {
            self.check_vdm(from, VdmHeader(message.objects()[0]), now);
        }
        if kind == MessageType::Data(D::EnterUsb) {
            let request = EnterUsb::from_raw(message.objects()[0]);
            self.asked_usb[usize::from(sop != Sop::Sop)] = Some(request);
        }
        if let MessageType::Extended(
            X::SecurityRequest
            | X::SecurityResponse
            | X::FirmwareUpdateRequest
            | X::FirmwareUpdateResponse
            | X::VendorDefinedExtended,
        ) = kind
        {
            assert!(!self.rev2, "{kind:?} in PD 2.0");
            assert!(
                self.contract.is_some() || !self.in_step || self.crosses_signal(from, now),
                "{kind:?} without an Explicit Contract"
            );
        }
        self.check_usb(from, kind, now);
        self.check_vconn_delay(from, kind, now);
        let step = if sop == Sop::Sop {
            self.step(from, &message)
        } else {
            self.cable_step(from, &message)
        };
        if step == Step::Within {
            self.check_response_time(from, &message, now);
        } else if !self.crosses_signal(from, now) {
            self.check_repetition(&Request::new(from, sop, frame), now);
        }
        if from == Node::Source {
            assert_eq!(mode, TxMode::Normal, "StartAms is for sinks");
        }
        // Collision avoidance needs an Explicit Contract at Revision 3 (§5.2.2).
        if self.contract.is_none() || self.rev2 {
            return;
        }
        match (from, step) {
            (Node::Source, Step::Start) => {
                let held = now - self.rp_since;
                assert!(
                    self.rp == Rp::SinkTxNg && held >= ms(16),
                    "source starts an AMS with Rp = {:?} for {held:?} (tSinkTx, §7.31.13.1)",
                    self.rp
                );
            }
            (Node::Sink, Step::Start) => {
                let since = now - self.rp_since;
                assert!(
                    self.rp != Rp::SinkTxNg || since <= ms(5),
                    "sink starts an AMS {since:?} after SinkTxNG (tSinkDelay, §7.2)"
                );
                assert_eq!(
                    mode,
                    TxMode::StartAms,
                    "the PHY must check Rp for this message"
                );
            }
            (Node::Sink, Step::Within) => {
                assert_eq!(mode, TxMode::Normal, "Rp must not hold back a response");
            }
            _ => {}
        }
    }

    /// A GoodCRC has reached the sender.
    fn confirmed(&mut self, from: Node, frame: &[u8]) {
        for request in self.asked.iter_mut().flatten() {
            let sent = Request::new(from, request.sop, frame);
            request.confirmed |= sent.repeats(request);
        }
        if parse(frame).message_type() == MessageType::Control(C::Accept)
            && let Some((asks, accepted)) = &mut self.vconn_asked
        {
            *accepted |= self.open == Open::Vconn && *asks != from;
        }
    }

    /// Remember what the partner or the plug has turned down. Any other message
    /// ends that chance.
    fn note_refusal(&mut self, from: Node, sop: Sop, frame: &[u8], now: Instant) {
        let asked = &mut self.asked[usize::from(sop != Sop::Sop)];
        match parse(frame).message_type() {
            MessageType::Control(C::Reject | C::Wait | C::NotSupported) => {
                if let Some(request) = asked.take_if(|r| r.confirmed && r.from != from) {
                    self.refused.retain(|(_, at)| now - *at < ms(100));
                    self.refused.push((request, now));
                }
            }
            _ => *asked = Some(Request::new(from, sop, frame)),
        }
    }

    /// tAMSRepeat (§§7.4.5 and 7.31.4.2): the same message with the same content.
    fn check_repetition(&self, request: &Request, now: Instant) {
        for (refused, at) in &self.refused {
            assert!(
                !self.in_step || !refused.repeats(request) || now - *at >= ms(100),
                "{:?} repeats {:?} {:?} after a refusal (tAMSRepeat)",
                request.from,
                request.kind,
                now - *at
            );
        }
    }

    /// tVconnSwapDelayDFP and tVconnSwapDelayUFP (§§7.31.4.3 and 7.31.4.4). After
    /// a DR_Swap in between, the text leaves open which one counts.
    fn check_vconn_delay(&self, from: Node, kind: MessageType, now: Instant) {
        let Some((at, role)) = self.vconn_lost[from as usize] else {
            return;
        };
        let ufp = [role, self.data[from as usize]] == [DataRole::Ufp; 2] && !self.roles_unclear;
        let (waited, least) = (now - at, ms(if ufp { 500 } else { 100 }));
        assert!(
            kind != MessageType::Control(C::VconnSwap) || waited >= least,
            "{from:?} wants VCONN back after {waited:?} (tVconnSwapDelay)"
        );
    }

    /// Only a DFP controls modes (§8.5) and starts vendor messages (§8.4).
    fn check_vdm(&self, from: Node, vdm: VdmHeader, now: Instant) {
        assert!(
            !(self.rev2 && self.contract.is_some() && vdm.is_structured())
                || vdm.version() == SvdmVersion::V1_0,
            "{from:?} sends {:?} in PD 2.0 (Table 6.33)",
            vdm.version()
        );
        let request = vdm.is_structured() && vdm.command_type() == CommandType::Req;
        let controls = matches!(vdm.command(), Command::EnterMode | Command::ExitMode);
        assert!(
            self.roles_unclear
                || !(request && controls)
                || self.data[from as usize] == DataRole::Dfp,
            "{from:?} sends {vdm:?} as UFP"
        );
        let answered = self.after(from.partner(), MessageType::Data(D::VendorDefined))
            || self.crosses_signal(from, now);
        assert!(
            self.roles_unclear
                || vdm.is_structured()
                || answered
                || self.data[from as usize] == DataRole::Dfp,
            "{from:?} starts a vendor message as UFP"
        );
    }

    /// Only a DFP sends Enter_USB (§6.4.7) and completes a Data Reset, during
    /// which nobody talks about anything else.
    fn check_usb(&self, from: Node, kind: MessageType, now: Instant) {
        let role = (!self.roles_unclear).then(|| self.data[from as usize]);
        let (dfp, ufp) = (role != Some(DataRole::Ufp), role != Some(DataRole::Dfp));
        if kind == MessageType::Data(D::EnterUsb) {
            assert!(dfp, "{from:?} sends Enter_USB as UFP");
        }
        let complete = kind == MessageType::Control(C::DataResetComplete);
        let Some(reset) = self.data_reset.filter(|_| self.in_step) else {
            assert!(!complete || !self.in_step, "no Data Reset to complete");
            return;
        };
        let took = now - reset.accepted;
        assert!(
            complete || ufp && kind == MessageType::Control(C::PsRdy),
            "{from:?} sends {kind:?} during a Data Reset"
        );
        if complete {
            assert!(dfp, "{from:?} completes a Data Reset as UFP");
            assert!(
                (ms(200)..=ms(250)).contains(&took),
                "Data_Reset_Complete after {took:?} (tDataReset)"
            );
            assert!(
                self.marker.is_none() || self.vconn[from as usize],
                "the DFP does not source VCONN after a Data Reset"
            );
        } else {
            // The DFP may have it on as well, after a swap that went wrong.
            assert!(!self.vconn[from as usize], "PS_RDY with VCONN on (§4.6)");
        }
    }

    fn after(&self, from: Node, kind: MessageType) -> bool {
        self.last
            .as_ref()
            .is_some_and(|last| last.from == from && last.kind == kind)
    }

    fn after_detail(&self, detail: Detail) -> bool {
        self.last
            .as_ref()
            .is_some_and(|last| last.detail == Some(detail))
    }

    fn after_soft_reset(&self) -> bool {
        self.last.as_ref().is_some_and(|last| last.after_soft_reset)
    }

    /// Where an SOP message belongs (Table 7.4).
    fn step(&self, from: Node, message: &Message) -> Step {
        let partner = from.partner();
        let within = |yes| if yes { Step::Within } else { Step::Start };
        let alerted = self.after(partner, MessageType::Data(D::Alert));
        match (message.message_type(), message.body) {
            (MessageType::Control(kind), _) => match kind {
                C::SoftReset => Step::Either,
                C::Accept | C::Reject | C::Wait | C::PsRdy | C::NotSupported => Step::Within,
                C::DataResetComplete => Step::Within,
                C::GetStatus if alerted => Step::Either,
                // Rp of a source without power means nothing (§10.4.1).
                C::FrSwap => Step::Either,
                C::VconnSwap => within(self.entering && from == Node::Source),
                _ => Step::Start,
            },
            (MessageType::Data(kind), _) => match kind {
                D::SourceCapabilities => within(
                    self.after(partner, MessageType::Control(C::GetSourceCap))
                        || self.after_detail(Detail::Epr(Action::Exit))
                        || self.after_soft_reset(),
                ),
                D::Request => {
                    within(self.after(Node::Source, MessageType::Data(D::SourceCapabilities)))
                }
                D::EprRequest => within(self.after(
                    Node::Source,
                    MessageType::Extended(X::EprSourceCapabilities),
                )),
                D::EprMode => within(!matches!(
                    EprModeObject(message.objects()[0]).action(),
                    Action::Enter { .. } | Action::Exit
                )),
                D::VendorDefined => {
                    let vdm = VdmHeader(message.objects()[0]);
                    within(if vdm.is_structured() {
                        vdm.command_type() != CommandType::Req
                    } else {
                        self.data[from as usize] == DataRole::Ufp
                    })
                }
                D::Alert | D::GetCountryInfo | D::Bist | D::EnterUsb => Step::Start,
                _ => Step::Within,
            },
            (_, Body::Extended { header, .. })
                if header.request_chunk() || header.chunk_number() != 0 =>
            {
                Step::Within
            }
            (MessageType::Extended(kind), body) => match kind {
                X::GetBatteryStatus if alerted => Step::Either,
                X::GetBatteryCap | X::GetBatteryStatus | X::GetManufacturerInfo => Step::Start,
                // The application may need more time than the partner waits.
                X::SecurityResponse
                    if self.after(partner, MessageType::Extended(X::SecurityRequest)) =>
                {
                    Step::Either
                }
                X::FirmwareUpdateResponse
                    if self.after(partner, MessageType::Extended(X::FirmwareUpdateRequest)) =>
                {
                    Step::Either
                }
                X::VendorDefinedExtended if self.after(partner, message.message_type()) => {
                    Step::Either
                }
                X::SecurityRequest
                | X::SecurityResponse
                | X::FirmwareUpdateRequest
                | X::FirmwareUpdateResponse
                | X::VendorDefinedExtended => Step::Start,
                X::ExtendedControl => within(extended_control(body) == Some(Ec::EprKeepAliveAck)),
                X::EprSourceCapabilities => within(
                    self.after_detail(Detail::Control(Ec::EprGetSourceCap))
                        || self.after_detail(Detail::Epr(Action::EnterSucceeded))
                        || self.after_soft_reset(),
                ),
                _ => Step::Within,
            },
        }
    }

    /// Where a port's SOP′ message belongs. During EPR Mode entry the source
    /// already owns the line (§7.30.1).
    fn cable_step(&self, from: Node, message: &Message) -> Step {
        match (message.message_type(), message.body) {
            (MessageType::Control(C::SoftReset), _) => Step::Either,
            (_, Body::Extended { header, .. })
                if header.request_chunk() || header.chunk_number() != 0 =>
            {
                Step::Either
            }
            _ if self.entering && from == Node::Source => Step::Either,
            _ => Step::Start,
        }
    }

    /// tReceiverResponse and tChunkReceiver…: 15 ms (Table 7.10). Longer or
    /// open-ended steps are left to the partner's own timers.
    fn check_response_time(&self, from: Node, message: &Message, now: Instant) {
        let Some(last) = self.last.as_ref().filter(|last| last.from != from) else {
            return;
        };
        let slow = match message.message_type() {
            MessageType::Control(C::PsRdy | C::VconnSwap | C::DataResetComplete) => true,
            // tChunkingNotSupported comes first.
            MessageType::Control(C::NotSupported) => last.more_chunks,
            // tFirstSourceCap
            MessageType::Data(D::SourceCapabilities)
            | MessageType::Extended(X::EprSourceCapabilities) => {
                last.after_soft_reset || last.detail == Some(Detail::Epr(Action::Exit))
            }
            MessageType::Data(D::EprMode) => {
                !matches!(last.detail, Some(Detail::Epr(Action::Enter { .. })))
            }
            _ => false,
        };
        // tVDMEnterMode and tVDMExitMode
        let modes = message.message_type() == MessageType::Data(D::VendorDefined)
            && matches!(
                VdmHeader(message.objects()[0]).command(),
                Command::EnterMode | Command::ExitMode
            );
        let took = now - last.at;
        assert!(
            slow || took <= ms(if modes { 25 } else { 15 }),
            "{from:?} answers {:?} with {:?} after {took:?} (tReceiverResponse)",
            last.kind,
            message.message_type()
        );
    }

    /// A retry looks new to a port that has just reset its counters.
    fn is_retry(&mut self, from: Node, frame: &[u8], now: Instant) -> bool {
        let previous = self.copies[from as usize].replace((frame.to_vec(), now));
        parse(frame).message_type() != MessageType::Control(C::SoftReset)
            && previous.is_some_and(|(copy, _)| copy == frame)
    }

    fn heard(&mut self, by: Node, from: Node, message: &Message, now: Instant) {
        let kind = message.message_type();
        self.ids[from as usize] =
            (kind != MessageType::Control(C::SoftReset)).then(|| message.header.message_id());
        let mut last = Last {
            from,
            kind,
            detail: None,
            after_soft_reset: false,
            data_swap: false,
            more_chunks: matches!(message.body, Body::Extended { header, .. }
                if header.chunked() && header.data_size() > 26 && !header.request_chunk()),
            at: now,
        };
        let signaled = self.swap.is_some_and(|s| s.step == SwapStep::Signaled);
        match kind {
            // It has crossed the signal, so it no longer counts.
            _ if signaled && kind != MessageType::Control(C::FrSwap) => {}
            MessageType::Control(C::SoftReset) => {
                self.soft_resets += 1;
                self.in_step = true;
                self.open = Open::SoftReset;
                self.soft_reset_at = Some(now);
                // The source enters EPR Mode with the GoodCRC (§7.30.1.2, step
                // 12). A Soft Reset before that leaves both ports in SPR Mode.
                self.epr &= self.source_in_epr;
                self.entering = false;
                // The supply has not moved: otherwise this is a Hard Reset.
                self.change = None;
                // Not noticed yet: VCONN may still go on for a swap that is over.
                let noticed = now + ms(5);
                self.vconn_moves_until = self.vconn_moves_until.map(|until| until.min(noticed));
            }
            MessageType::Control(C::VconnSwap) => {
                self.open = Open::Vconn;
                self.vconn_asked = Some((from, false));
            }
            MessageType::Control(C::DrSwap) => self.open = Open::Data(from),
            MessageType::Control(C::DataReset) => self.open = Open::DataReset,
            MessageType::Control(C::PrSwap) => {
                assert!(!self.epr || !self.in_step || self.contract.is_some());
                self.open = Open::PowerRole;
            }
            MessageType::Control(kind @ (C::FrSwap | C::Accept | C::PsRdy))
                if self.swap.is_some() =>
            {
                self.swap_goes_on(kind, now);
            }
            MessageType::Control(C::FrSwap) => {
                assert!(
                    !self.in_step || self.false_alarm,
                    "FR_Swap without a signal"
                );
            }
            MessageType::Control(C::DataResetComplete) => {
                self.data_reset = None;
                self.data_resets += 1;
            }
            MessageType::Control(C::Accept) => match self.open {
                Open::PowerRole => {
                    assert!(!self.epr, "power role swap in EPR Mode (§7.10)");
                    self.begin_swap(false, now);
                }
                Open::Data(initiator) => {
                    last.data_swap = true;
                    self.swap_data(initiator);
                }
                Open::Power(to) => {
                    self.change = Some(Change {
                        to,
                        source_knows: None,
                    });
                    if self.in_step {
                        self.reduce_load(to, now);
                    }
                }
                Open::SoftReset => {
                    last.after_soft_reset = true;
                    self.open = Open::Nothing;
                }
                Open::Vconn => self.vconn_moves_until = Some(now + ms(50)),
                Open::EnterUsb => self.open = Open::Nothing,
                Open::DataReset => {
                    self.data_reset = Some(DataReset {
                        accepted: now,
                        vconn_off: None,
                    });
                    self.open = Open::Nothing;
                }
                // A Soft_Reset whose GoodCRC was lost is sent and accepted
                // once more.
                Open::Nothing if self.soft_reset_at.is_some_and(|at| now - at <= ms(15)) => {}
                Open::Nothing => assert!(!self.in_step, "{from:?} accepts nothing"),
            },
            MessageType::Control(C::Reject | C::Wait | C::NotSupported) => {
                self.open = Open::Nothing
            }
            MessageType::Control(C::PsRdy) if self.data_reset.is_some() => {
                let reset = self.data_reset.as_mut().expect("just seen");
                reset.vconn_off.get_or_insert(now);
            }
            MessageType::Control(C::PsRdy) => match (self.change.take(), self.open) {
                (Some(change), _) if by == Node::Sink => self.agreed(change.to),
                (_, Open::Vconn) => {
                    self.open = Open::Nothing;
                    if self.vconn_asked.take() == Some((from, true)) {
                        let loser = from.partner() as usize;
                        self.vconn_lost[loser] = Some((now, self.data[loser]));
                        self.vconn_failed[loser] = false;
                    }
                }
                _ => assert!(!self.in_step, "PS_RDY from {from:?} without a transition"),
            },
            // For information: what the sink could supply.
            MessageType::Data(D::SourceCapabilities) if from == Node::Sink => {}
            MessageType::Extended(X::EprSourceCapabilities) if from == Node::Sink => {}
            MessageType::Data(D::SourceCapabilities) => {
                self.check_offer(message.objects(), message.header.revision());
                self.offer = message.objects().to_vec();
            }
            MessageType::Data(D::Request) => {
                assert!(!self.epr, "Request in EPR Mode (§7.30.5)");
                self.rev2 = message.header.revision() == Some(SpecRevision::Rev2);
                self.requested(Rdo(message.objects()[0]), None);
            }
            MessageType::Data(D::EprRequest) => {
                assert!(self.epr || !self.in_step, "EPR_Request in SPR Mode");
                let &[rdo, copy] = message.objects() else {
                    panic!("EPR_Request has two objects (§6.4.2)");
                };
                self.requested(Rdo(rdo), Some(copy));
            }
            MessageType::Data(D::EnterUsb) => self.open = Open::EnterUsb,
            MessageType::Data(D::EprMode) => {
                let action = EprModeObject(message.objects()[0]).action();
                last.detail = Some(Detail::Epr(action));
                match action {
                    Action::EnterAcknowledged => self.entering = true,
                    Action::EnterFailed(_) => self.entering = false,
                    Action::EnterSucceeded => {
                        assert!(
                            self.marker.is_some_and(|m| m.epr && m.ma == 5_000),
                            "EPR Mode on a cable that is not EPR Capable (§7.30.1.2)"
                        );
                        self.entering = false;
                        self.epr = true;
                        self.source_in_epr = false;
                    }
                    Action::Exit => {
                        assert!(
                            !self.in_step
                                || self.contract.is_some_and(|c| {
                                    c.rdo.position().is_some_and(|position| !position.is_epr())
                                }),
                            "EPR Mode exit from an EPR contract (§7.30.7.1)"
                        );
                        self.epr = false;
                    }
                    _ => {}
                }
            }
            MessageType::Extended(X::ExtendedControl) => {
                last.detail = extended_control(message.body).map(Detail::Control);
            }
            MessageType::Extended(X::EprSourceCapabilities) => {
                if let Body::Extended { header, payload } = message.body
                    && !header.request_chunk()
                    && self.block.push(message.header.type_bits(), header, payload)
                        == Ok(ChunkProgress::Complete)
                {
                    let words = self.block.data().as_chunks::<4>().0;
                    let words: Vec<u32> =
                        words.iter().map(|word| u32::from_le_bytes(*word)).collect();
                    self.check_offer(&words, message.header.revision());
                    // In SPR Mode this is only information (§7.30.2).
                    if self.epr {
                        self.offer = words;
                    }
                }
            }
            _ => {}
        }
        self.last = Some(last);
    }

    fn requested(&mut self, rdo: Rdo, copy: Option<u32>) {
        if !self.in_step && self.offer.is_empty() {
            return; // to a source that has just reset
        }
        let position = rdo.position().expect("valid object position");
        let word = self.offer.get(position.index()).copied().unwrap_or(0);
        assert_ne!(
            word,
            0,
            "request for the empty object position {}",
            position.get()
        );
        assert!(
            copy.is_none_or(|copy| copy == word),
            "EPR_Request copies the wrong PDO (§7.30.3)"
        );
        let point = Point::decode(SourcePdo::from_raw(word), rdo);
        assert!(point.fits(), "request outside its object: {point:?}");
        self.open = Open::Power(point);
    }

    /// The cable limits every offer (§8.6.1.2.2), and Revision 2 knows no APDOs.
    fn check_offer(&self, words: &[u32], revision: Option<SpecRevision>) {
        let cable = self.marker.map_or(3_000, |marker| marker.ma);
        for (position, pdo) in SourcePdo::list(words) {
            let ma = match pdo {
                SourcePdo::Fixed(p) => p.max_current().0,
                SourcePdo::Variable(p) => p.max_current().0,
                SourcePdo::Battery(p) => p.max_power().0 * 1_000 / p.min_voltage().0,
                SourcePdo::Pps(p) => p.max_current().0,
                SourcePdo::SprAvs(p) => p.max_current_15v().max(p.max_current_20v()).0,
                SourcePdo::EprAvs(_) => 5_000,
                SourcePdo::Invalid(raw) => panic!("invalid object {raw:08x} in an offer"),
            };
            assert!(ma <= cable, "{pdo:?} offered over a {cable} mA cable");
            let epr = matches!(pdo, SourcePdo::EprAvs(_))
                || matches!(pdo, SourcePdo::Fixed(p) if p.voltage().0 > 20_000);
            assert_eq!(
                epr,
                position.is_epr(),
                "{pdo:?} in position {}",
                position.get()
            );
            assert!(
                revision != Some(SpecRevision::Rev2)
                    || matches!(
                        pdo,
                        SourcePdo::Fixed(_) | SourcePdo::Battery(_) | SourcePdo::Variable(_)
                    ),
                "{pdo:?} offered to a PD 2.0 sink"
            );
        }
    }

    fn reduce_load(&mut self, to: Point, now: Instant) {
        let old_ma = self.contract.map_or(TYPE_C_MA, |c| c.ma);
        let mut ma = old_ma.min(to.ma);
        if self.rev2 {
            let from_mv = self.contract.map_or(5_000, |c| c.max_mv);
            if from_mv != to.max_mv {
                ma = ma.min(STANDBY_MW * 1_000 / from_mv.max(to.max_mv));
            }
        } else if needs_standby(self.contract, to) {
            ma = ma.min(STANDBY_MA);
        }
        // Before the shortest tSrcTransition ends (§4.5.1.1).
        self.load_drop = Some((now + ms(25), ma));
    }

    fn agreed(&mut self, to: Point) {
        self.open = Open::Nothing;
        self.contract = Some(to);
        self.supplied = Some(to);
        self.load_ma = to.ma;
        self.load_drop = None;
    }

    /// The session follows the source, the load follows the sink. The two only
    /// differ if the signaling gets lost.
    fn hard_reset(&mut self, from: Node, heard: bool, now: Instant) {
        self.hard_resets += 1;
        self.in_step = heard;
        for node in [Node::Source, Node::Sink] {
            if node == from || heard {
                self.data[node as usize] = ATTACHED[node as usize];
            }
        }
        self.roles_unclear = !heard;
        self.modes_unclear = !heard;
        self.ids = [None; 2];
        self.contract = None;
        if heard {
            if self.swap.is_some_and(|s| s.step == SwapStep::Accepted) {
                // Not noticed yet: the old source may still go off.
                self.swap_overtaken = Some(now + ms(5));
            }
            self.swap = None;
        }
        self.swapped_at = None;
        self.first_offer = None;
        if self.data_reset.take().is_some() {
            // The DFP may be switching VCONN on at this very moment.
            self.vconn_moves_until = Some(now + ms(5));
        }
        // Until the new source shows Rp, `Source` is the old one. It has Rd and no
        // VBUS to cycle any more. If nobody hears it, the new one goes on.
        let old = self.swap.is_some() && self.phy_power[0] == PowerRole::Sink;
        if from == Node::Source && !old || heard {
            if let Some(change) = self.change {
                // Not noticed yet: the supply may still start to move.
                self.overtaken = Some((now + ms(5), change));
            }
            self.fall();
            self.vconn_failed = [false; 2];
            if !self.powering_up {
                self.reset_at.get_or_insert(now);
            }
            self.forget_session();
        }
        if from == Node::Sink || heard || old {
            self.load_ma = self.load_ma.max(TYPE_C_MA);
            self.load_drop = Some((now + ms(15), TYPE_C_MA));
        }
    }

    fn swap_data(&mut self, node: Node) {
        let role = &mut self.data[node as usize];
        *role = match *role {
            DataRole::Dfp => DataRole::Ufp,
            DataRole::Ufp => DataRole::Dfp,
        };
    }

    /// Who controls the modes, if both sides live in the same session.
    pub fn dfp(&self) -> Option<Node> {
        let agreed = self.in_step && !self.modes_unclear && !self.roles_unclear;
        let source = self.data[0] == DataRole::Dfp;
        agreed.then_some(if source { Node::Source } else { Node::Sink })
    }

    pub fn set_roles(&mut self, node: Node, roles: Roles) {
        self.phy_data[node as usize] = roles.data;
        self.phy_power[node as usize] = roles.power;
    }

    fn forget_session(&mut self) {
        self.last = None;
        self.asked = [None, None];
        self.open = Open::Nothing;
        self.data_reset = None;
        self.entering = false;
        self.epr = false;
        self.rev2 = false;
        self.offer.clear();
        self.unanswered = 0;
    }

    /// VBUS may go to 0 V from wherever it is.
    fn fall(&mut self) {
        let highest = |p: Option<Point>| p.map_or(5_000, |p| p.max_mv);
        let max = highest(self.supplied).max(highest(self.change.take().map(|c| c.to)));
        if self.rail == Rail::Contract {
            self.rail = Rail::Falling(volts(5_000, max).1);
        }
        self.supplied = None;
    }

    // Rp, VCONN and the supply.

    pub fn set_rp(&mut self, rp: Rp, now: Instant) {
        if self.rp != rp {
            self.rp = rp;
            self.rp_since = now;
        }
    }

    /// Not in the middle of a swap: there a failure means Hard Reset.
    pub fn vconn_failed(&mut self, node: Node, now: Instant) {
        let swap = self.vconn_moves_until.is_some_and(|until| now <= until);
        self.vconn_failed[node as usize] = !swap;
    }

    pub fn set_vconn(&mut self, node: Node, on: bool, now: Instant) {
        if on && !self.vconn[node as usize] {
            // Only the source can see Ra. A swap goes ahead without one, and so
            // does a sink that missed the Hard Reset which ended the swap.
            let swap = self.vconn_moves_until.is_some_and(|until| now <= until)
                || self.data_reset.is_some();
            let late = core::mem::take(&mut self.vconn_failed[node as usize]);
            if let Some(reset) = self.data_reset {
                if !late {
                    let off = now - reset.vconn_off.expect("VCONN on before it was off");
                    assert!(
                        (ms(10)..=ms(25)).contains(&off),
                        "VCONN off for {off:?} in a Data Reset (Table 4.9)"
                    );
                }
                assert_eq!(
                    self.data[node as usize],
                    DataRole::Dfp,
                    "VCONN from the UFP"
                );
            }
            assert!(
                swap || self.marker.is_some() || !self.in_step,
                "{node:?} sources VCONN without Ra"
            );
            assert!(
                swap || late || node == Node::Source && self.contract.is_none() || !self.in_step,
                "{node:?} takes VCONN without a VCONN_Swap"
            );
            self.unanswered = 0;
        }
        let was_on = self.vconn[node as usize];
        self.vconn[node as usize] = on;
        if let Some(reset) = self.data_reset.as_mut().filter(|_| was_on && !on) {
            let took = now - reset.accepted;
            assert!(took <= ms(125), "VCONN off after {took:?} (tVCONNZero)");
            if self.data[node as usize] == DataRole::Dfp {
                reset.vconn_off = Some(now);
            }
        }
        assert!(
            !was_on
                || self.vconn.contains(&true)
                || self.data_reset.is_some()
                || self.reset_at.is_some()
                || self.contract.is_none(),
            "VCONN interrupted: a swap must make before it breaks (§7.13)"
        );
    }

    /// Detach: the application switches VBUS and VCONN off.
    pub fn vbus_removed(&mut self) {
        self.fall();
        self.contract = None;
        self.data_reset = None;
        self.swap = None;
        self.load_drop = None;
        self.load_ma = u32::MAX;
    }

    pub fn vbus_off(&mut self, now: Instant) {
        if self.swap_overtaken.take().is_some_and(|until| now <= until) {
            self.fall();
            return;
        }
        if let Some(at) = self.reset_at {
            self.swap = None;
            let after = now - at;
            assert!(
                (ms(25)..=ms(40)).contains(&after),
                "VBUS off {after:?} after Hard Reset (tPSHardReset)"
            );
        }
        if let Some(swap) = self.swap.filter(|_| self.reset_at.is_none()) {
            let after = now - swap.since;
            assert_eq!(swap.step, SwapStep::Accepted, "VBUS off");
            assert!(
                (ms(25)..=ms(36)).contains(&after),
                "VBUS off {after:?} after Accept (tSrcTransition)"
            );
            self.fall();
            return;
        }
        self.vbus_cycles += 1;
        self.fall();
    }

    pub fn vbus_on(&mut self, now: Instant) {
        match self.rail {
            Rail::Rising(Instant::MIN) => {}
            Rail::Rising(since) => {
                let off = now - since;
                assert!(
                    off >= ms(660),
                    "VBUS back after {off:?} at vSafe0V (tSrcRecover)"
                );
            }
            rail => panic!("vbus_on while {rail:?}"),
        }
        self.reset_at = None;
        self.swap = None;
        self.first_offer = Some(FirstOffer::BeforeVbus);
        self.powering_up = true;
        self.vconn_failed = [false; 2];
        // Whatever happened before, both sides start again (§9.1.2.4.1).
        self.forget_session();
        self.ids = [None; 2];
        self.in_step = true;
        self.data = ATTACHED;
        self.roles_unclear = false;
        self.modes_unclear = false;
        self.contract = None;
        self.load_ma = self.load_ma.max(TYPE_C_MA);
    }

    /// VBUS has reached vSafe5V and the engine knows.
    pub fn powered_up(&mut self) {
        self.powering_up = false;
    }

    /// Does the sink have to reduce its load before the supply may move (§4.5)?
    pub fn sink_needs_time(&self) -> bool {
        let old_ma = self.supplied.map_or(TYPE_C_MA, |c| c.ma);
        self.change.is_some_and(|change| {
            !self.supplied.is_some_and(|old| same_pps(old, change.to))
                && (change.to.ma < old_ma || needs_standby(self.supplied, change.to))
        })
    }

    /// The supply starts to move. Returns the old point and the new one.
    pub fn supply_moves(&mut self, now: Instant) -> (Option<Point>, Point) {
        let overtaken = self
            .overtaken
            .filter(|(until, _)| now <= *until)
            .map(|(_, change)| change);
        if let Some(change) = overtaken {
            return (self.supplied, change.to);
        }
        let change = self
            .change
            .expect("the supply moves without an accepted request");
        let since = change
            .source_knows
            .expect("the supply moves before Accept was acknowledged");
        if self.sink_needs_time() {
            let waited = now - since;
            assert!(
                waited >= ms(25),
                "the supply moves {waited:?} after Accept (tSrcTransition, §4.5)"
            );
        }
        (self.supplied, change.to)
    }

    /// PS_RDY goes out for a power transition.
    pub fn ready_sent(&self, vbus_mv: u32, moving: bool, now: Instant) {
        if let Some(swap) = self.swap {
            if self.in_step {
                self.check_swap_ready(swap, vbus_mv, moving, now);
            }
            return;
        }
        let Some(change) = self.change else { return };
        let to = change.to;
        assert!(
            !moving && (to.min_mv * 95 / 100..=to.max_mv * 105 / 100).contains(&vbus_mv),
            "PS_RDY for {}…{} mV with VBUS at {vbus_mv} mV",
            to.min_mv,
            to.max_mv
        );
        let since = change
            .source_knows
            .expect("PS_RDY before Accept was acknowledged");
        let (took, limit) = (now - since, time_limits(self.supplied, to, self.epr).1);
        assert!(
            took <= ms(limit),
            "PS_RDY {took:?} after Accept, limit {limit} ms (Table 4.7)"
        );
    }

    pub fn is_power_ready(&self, from: Node, frame: &[u8]) -> bool {
        from == Node::Source
            && (self.change.is_some() || self.swap.is_some())
            && parse(frame).message_type() == MessageType::Control(C::PsRdy)
    }

    /// Runs at every step of the simulation.
    pub fn check_power(&mut self, now: Instant, vbus_mv: u32, load_ma: u32, limit_ma: Option<u32>) {
        match self.rail {
            Rail::Falling(_) if vbus_mv < 800 => self.rail = Rail::Rising(now),
            Rail::Rising(_) if vbus_mv >= 4_750 => self.rail = Rail::Contract,
            _ => {}
        }
        if let Some(swap) = self.swap.as_mut().filter(|_| vbus_mv <= 5_500) {
            swap.level.get_or_insert(now);
        }
        if self.first_offer == Some(FirstOffer::BeforeVbus) && vbus_mv >= 4_750 {
            self.first_offer = Some(FirstOffer::Since(now));
        }
        let (min, max) = match self.rail {
            Rail::Falling(max) => (0, max),
            Rail::Rising(_) => (0, volts(5_000, 5_000).1),
            Rail::Contract => {
                let old = self
                    .supplied
                    .map_or(volts(5_000, 5_000), |p| volts(p.min_mv, p.max_mv));
                let new = self.change.map_or(old, |c| volts(c.to.min_mv, c.to.max_mv));
                (old.0.min(new.0), old.1.max(new.1))
            }
        };
        assert!(
            (min..=max).contains(&vbus_mv),
            "VBUS at {vbus_mv} mV, allowed {min}…{max} mV"
        );
        if let Some((_, ma)) = self.load_drop.take_if(|(at, _)| *at <= now) {
            self.load_ma = ma;
        }
        assert!(
            load_ma <= self.load_ma,
            "sink draws {load_ma} mA, allowed {} mA",
            self.load_ma
        );
        // Within a PPS APDO the supply limits the current without tripping.
        let limiting =
            matches!((self.supplied, self.change), (Some(old), Some(c)) if same_pps(old, c.to));
        if let Some(limit) = limit_ma.filter(|_| !limiting && vbus_mv >= 4_000) {
            assert!(
                load_ma <= limit,
                "sink draws {load_ma} mA from a supply set to {limit} mA"
            );
        }
    }

    /// Rp has allowed the sink to talk for a while.
    pub fn line_released(&self) -> bool {
        self.rev2 || self.rp == Rp::SinkTxOk
    }
}

fn extended_control(body: Body) -> Option<Ec> {
    match body {
        Body::Extended {
            payload: [kind, ..],
            ..
        } => Some(Ec::from_type(*kind)),
        _ => None,
    }
}

fn parse(frame: &[u8]) -> Message<'_> {
    Message::parse(frame).unwrap_or_else(|e| panic!("malformed frame {frame:02x?}: {e}"))
}

/// The engines refuse most of this themselves, so the bench cannot show that
/// the referee would object. Each limit comes with a neighbour that is fine.
mod swap_rules {
    use std::panic::{AssertUnwindSafe, catch_unwind};

    use super::*;

    const RD: PowerRole = PowerRole::Sink;
    const RP: PowerRole = PowerRole::Source;

    fn at(step: SwapStep, signaled: bool, t0: Instant) -> Referee {
        let mut referee = Referee::new(None, t0);
        referee.swap = Some(PowerSwap {
            signaled: signaled.then_some(t0),
            step,
            since: t0,
            level: None,
        });
        referee
    }

    #[track_caller]
    fn judge(complaint: Option<&str>, act: impl FnOnce()) {
        let text = catch_unwind(AssertUnwindSafe(act)).err().map(|panic| {
            let text = panic.downcast_ref::<String>().cloned();
            text.or(panic.downcast_ref::<&str>().map(|text| text.to_string()))
                .expect("a message")
        });
        match (complaint, &text) {
            (None, None) => {}
            (Some(wanted), Some(text)) if text.contains(wanted) => {}
            _ => panic!("expected {complaint:?}, got {text:?}"),
        }
    }

    #[test]
    fn only_the_next_message_of_the_swap_fits() {
        use SwapStep as St;
        let t0 = Instant::from_millis(1_000);
        let order = [
            (St::Signaled, Node::Sink, C::FrSwap),
            (St::Asked, Node::Source, C::Accept),
            (St::Accepted, Node::Source, C::PsRdy),
            (St::Off, Node::Source, C::PsRdy),
        ];
        for (step, who, what) in order {
            let referee = at(step, step == St::Signaled, t0);
            for from in [Node::Source, Node::Sink] {
                for kind in [C::FrSwap, C::Accept, C::PsRdy, C::SoftReset, C::PrSwap] {
                    let fits = (from, kind) == (who, what);
                    judge((!fits).then_some("in a power role swap after"), || {
                        referee.check_swap(from, MessageType::Control(kind), t0 + ms(5));
                    });
                }
            }
        }
        let late = |after| {
            let referee = at(St::Signaled, true, t0);
            move || referee.check_swap(Node::Sink, MessageType::Control(C::FrSwap), t0 + after)
        };
        judge(None, late(ms(15)));
        judge(Some("tFRSwapInit"), late(ms(16)));
    }

    #[test]
    fn ps_rdy_needs_the_right_rail_at_the_right_time() {
        use SwapStep as St;
        let t0 = Instant::from_millis(1_000);
        // Fast, step, role of the old source's PHY, VBUS, moving, when VBUS
        // reached 5 V, time of PS_RDY.
        type Case = (bool, St, PowerRole, u32, bool, Option<u64>, u64);
        let cases: [(Option<&str>, Case); 16] = [
            (None, (false, St::Accepted, RD, 700, false, None, 690)),
            (
                Some("off with Rp"),
                (false, St::Accepted, RP, 0, false, None, 50),
            ),
            (
                Some("off with VBUS"),
                (false, St::Accepted, RD, 900, false, None, 50),
            ),
            (
                Some("tSrcSwapStdby"),
                (false, St::Accepted, RD, 0, false, None, 691),
            ),
            (None, (false, St::Off, RD, 5_000, false, None, 280)),
            (
                Some("on with VBUS"),
                (false, St::Off, RD, 5_000, true, None, 50),
            ),
            (
                Some("on with VBUS"),
                (false, St::Off, RD, 4_700, false, None, 50),
            ),
            (
                Some("tNewSrc"),
                (false, St::Off, RD, 5_000, false, None, 281),
            ),
            (None, (true, St::Accepted, RD, 5_000, false, Some(100), 115)),
            (
                Some("off with Rp"),
                (true, St::Accepted, RP, 5_000, false, Some(0), 5),
            ),
            (
                Some("above vSafe5V"),
                (true, St::Accepted, RD, 9_000, true, None, 5),
            ),
            (
                Some("tFRSwap5V"),
                (true, St::Accepted, RD, 5_000, false, Some(100), 116),
            ),
            (None, (true, St::Off, RD, 5_000, false, Some(0), 15)),
            (
                Some("on with VBUS"),
                (true, St::Off, RD, 4_000, false, Some(0), 5),
            ),
            (
                Some("tFRSwapComplete"),
                (true, St::Off, RD, 5_000, false, Some(0), 16),
            ),
            (
                Some("PS_RDY after"),
                (true, St::Asked, RD, 5_000, false, Some(0), 5),
            ),
        ];
        for (complaint, (fast, step, role, mv, moving, level, now)) in cases {
            let mut referee = at(step, fast, t0);
            referee.phy_power[0] = role;
            let mut swap = referee.swap.unwrap();
            swap.level = level.map(|after| t0 + ms(after));
            judge(complaint, || {
                referee.check_swap_ready(swap, mv, moving, t0 + ms(now));
            });
        }
    }

    #[test]
    fn vbus_has_one_source_at_a_time() {
        let t0 = Instant::from_millis(1_000);
        let off = |step, after| {
            let mut referee = at(step, false, t0);
            referee.rail = Rail::Contract;
            move || referee.vbus_off(t0 + ms(after))
        };
        judge(None, off(SwapStep::Accepted, 25));
        judge(None, off(SwapStep::Accepted, 36));
        judge(Some("tSrcTransition"), off(SwapStep::Accepted, 24));
        judge(Some("tSrcTransition"), off(SwapStep::Accepted, 37));
        judge(Some("VBUS off"), off(SwapStep::Off, 30));
        judge(None, || at(SwapStep::Off, false, t0).new_source_on());
        judge(Some("two sources"), || {
            at(SwapStep::Accepted, false, t0).new_source_on();
        });
        judge(Some("two sources"), || {
            Referee::new(None, t0).new_source_on()
        });
    }

    /// Only the new source has a VBUS to cycle, but the old one still counts as
    /// the source until the new one shows Rp.
    #[test]
    fn an_unheard_hard_reset_ends_the_swap_for_its_sender() {
        let t0 = Instant::from_millis(1_000);
        for old in [true, false] {
            let mut referee = at(SwapStep::Off, false, t0);
            referee.powering_up = false;
            referee.phy_power = if old { [RD, RD] } else { [RP, RD] };
            referee.hard_reset(Node::Source, false, t0);
            assert_eq!(referee.vbus_changes_hands(), old);
            let off = (!old).then_some("tPSHardReset");
            judge(off, || referee.vbus_off_too_early(t0 + ms(24)));
            assert_eq!(referee.load_drop.is_some(), old);
        }
    }

    impl Referee {
        /// 24 ms after a Hard Reset, if there was one to follow.
        fn vbus_off_too_early(&mut self, now: Instant) {
            if self.reset_at.is_some() {
                self.vbus_off(now);
            }
        }
    }

    #[test]
    fn a_power_failure_is_only_covered_by_a_contract() {
        let t0 = Instant::from_millis(1_000);
        judge(Some("needs an Explicit Contract"), || {
            Referee::new(None, t0).power_lost(t0);
        });
        // The sink may go on drawing iSnkStdby only.
        let mut referee = at(SwapStep::Off, false, t0);
        referee.power_lost(t0);
        assert_eq!(referee.load_drop, Some((t0 + ms(1), STANDBY_MA)));
    }

    #[test]
    fn a_new_source_advertises_after_a_pause() {
        let t0 = Instant::from_millis(1_000);
        let offer = |after| {
            let mut referee = Referee::new(None, t0);
            referee.swapped_at = Some(t0);
            referee.powering_up = false;
            referee.rail = Rail::Contract;
            let notice = Notice::Start {
                from: Node::Source,
                sop: Sop::Sop,
                frame: [0xa1, 0x11, 0x2c, 0x91, 0x01, 0x26].into(),
                attempt: 0,
                mode: TxMode::Normal,
            };
            move || referee.see(t0 + ms(after), &notice)
        };
        judge(Some("tSwapSourceStart"), offer(19));
        judge(None, offer(20));
    }

    const OFFER: [u8; 6] = [0xa1, 0x11, 0x2c, 0x91, 0x01, 0x26];

    fn sent(from: Node, sop: Sop, frame: &[u8]) -> Notice {
        Notice::Start {
            from,
            sop,
            frame: frame.into(),
            attempt: 0,
            mode: TxMode::Normal,
        }
    }

    fn heard(from: Node, sop: Sop, frame: &[u8]) -> Notice {
        Notice::Heard {
            by: from.partner(),
            from,
            sop,
            frame: frame.into(),
            fresh: true,
        }
    }

    #[test]
    fn the_first_offer_counts_from_vbus() {
        let t0 = Instant::from_millis(1_000);
        let offer = |after| {
            let mut referee = Referee::new(None, t0);
            referee.first_offer = Some(FirstOffer::BeforeVbus);
            referee.check_power(t0, 4_700, 0, None);
            referee.check_power(t0 + ms(10), 4_800, 0, None);
            referee.check_power(t0 + ms(20), 5_000, 0, None);
            move || referee.see(t0 + ms(after), &sent(Node::Source, Sop::Sop, &OFFER))
        };
        judge(None, offer(260));
        judge(Some("tFirstSourceCap"), offer(261));
    }

    /// Control messages of a sink and UFP, and of a source and DFP. The IDs only
    /// have to differ.
    fn control(from: Node, kind: u8, id: u8) -> [u8; 2] {
        let source = u8::from(from == Node::Source);
        [0x80 | source << 5 | kind, source | id << 1]
    }

    fn confirmed(from: Node, frame: &[u8], at: Instant) -> Notice {
        Notice::Sent {
            from,
            frame: frame.into(),
            outcome: Ok(at),
        }
    }

    /// Table 6.4
    const ACCEPT: u8 = 3;
    const PS_RDY: u8 = 6;
    const GET_SOURCE_CAP: u8 = 7;
    const VCONN_SWAP: u8 = 11;
    const GET_STATUS: u8 = 18;

    #[test]
    fn what_was_refused_needs_a_pause() {
        let t0 = Instant::from_millis(1_000);
        let ask = |refusal, then, after| {
            let mut referee = Referee::new(None, t0);
            let asked = control(Node::Sink, GET_SOURCE_CAP, 1);
            referee.see(t0, &heard(Node::Sink, Sop::Sop, &asked));
            referee.see(t0, &confirmed(Node::Sink, &asked, t0));
            let refusal = control(Node::Source, refusal, 1);
            referee.see(t0 + ms(2), &heard(Node::Source, Sop::Sop, &refusal));
            let again = control(Node::Sink, then, 2);
            move || referee.see(t0 + ms(after), &sent(Node::Sink, Sop::Sop, &again))
        };
        for refusal in [4, 12, 16] {
            judge(Some("tAMSRepeat"), ask(refusal, GET_SOURCE_CAP, 101));
            judge(None, ask(refusal, GET_SOURCE_CAP, 102));
            judge(None, ask(refusal, GET_STATUS, 10));
        }
    }

    /// The Soft_Reset of the partner crosses PS_RDY, so its last copy looks new.
    #[test]
    fn a_retry_is_not_another_message() {
        let t0 = Instant::from_millis(1_000);
        let ready = control(Node::Sink, PS_RDY, 3);
        let mut referee = Referee::new(None, t0);
        let point = Point::decode(SourcePdo::from_raw(0x0001_912c), Rdo(0x1000_0000));
        referee.contract = Some(point);
        let asked = control(Node::Sink, VCONN_SWAP, 2);
        referee.see(t0, &heard(Node::Sink, Sop::Sop, &asked));
        let accept = control(Node::Source, ACCEPT, 1);
        referee.see(t0, &heard(Node::Source, Sop::Sop, &accept));
        for after in [1, 3, 5, 7] {
            let start = Notice::Start {
                from: Node::Sink,
                sop: Sop::Sop,
                frame: ready.into(),
                attempt: after / 2,
                mode: TxMode::Normal,
            };
            referee.see(t0 + ms(after.into()), &start);
            if after != 3 && after != 5 {
                referee.see(t0 + ms(after.into()), &heard(Node::Sink, Sop::Sop, &ready));
            }
        }
    }

    #[test]
    fn vconn_stays_with_its_new_source_for_a_while() {
        let t0 = Instant::from_millis(1_000);
        // Who asks for VCONN, who gets it, and who wants it next.
        let swap = |known: bool, asks: Node, gets: Node, next: Node, after: u64| {
            let mut referee = Referee::new(None, t0);
            let asked = control(asks, VCONN_SWAP, 1);
            referee.see(t0, &heard(asks, Sop::Sop, &asked));
            let accept = control(asks.partner(), ACCEPT, 1);
            referee.see(t0, &heard(asks.partner(), Sop::Sop, &accept));
            if known {
                referee.see(t0, &confirmed(asks.partner(), &accept, t0));
            }
            let ready = control(gets, PS_RDY, 2);
            referee.see(t0 + ms(20), &heard(gets, Sop::Sop, &ready));
            let again = control(next, VCONN_SWAP, 3);
            move || referee.see(t0 + ms(20 + after), &sent(next, Sop::Sop, &again))
        };
        let (dfp, ufp) = (Node::Source, Node::Sink);
        let delay = Some("tVconnSwapDelay");
        judge(delay, swap(true, ufp, ufp, dfp, 99));
        judge(None, swap(true, ufp, ufp, dfp, 100));
        judge(delay, swap(true, dfp, dfp, ufp, 499));
        judge(None, swap(true, dfp, dfp, ufp, 500));
        // It was this port's own wish, or the other port asks, or this port does
        // not know that it has given VCONN away.
        judge(None, swap(true, dfp, ufp, dfp, 10));
        judge(None, swap(true, ufp, ufp, ufp, 10));
        judge(None, swap(false, ufp, ufp, dfp, 10));
    }

    #[test]
    fn a_pd_2_port_gets_old_vdms() {
        let t0 = Instant::from_millis(1_000);
        let identity = |version: SvdmVersion| {
            let mut referee = Referee::new(None, t0);
            let point = Point::decode(SourcePdo::from_raw(0x0001_912c), Rdo(0x1000_0000));
            referee.contract = Some(point);
            referee.rev2 = true;
            let vdm =
                VdmHeader::structured(0xff00, version, CommandType::Req, Command::DiscoverIdentity);
            let mut frame = vec![0x40 | 1 << 5 | 0x0f, 0x11];
            frame.extend(vdm.0.to_le_bytes());
            move || referee.see(t0, &sent(Node::Source, Sop::Sop, &frame))
        };
        judge(None, identity(SvdmVersion::V1_0));
        judge(Some("in PD 2.0"), identity(SvdmVersion::V2_0));
        judge(Some("in PD 2.0"), identity(SvdmVersion::V2_1));
    }
}
