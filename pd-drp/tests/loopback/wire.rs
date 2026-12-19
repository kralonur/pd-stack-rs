//! One CC line between two ports and a cable plug: frame times, GoodCRC,
//! retries, discards, collisions and losses (R3.3 V1.0, chapter 5, §§7.2, 7.3
//! and 7.32.2). It knows nothing about message sequences. All it does is
//! reported as a [`Notice`], which feeds the referee and the trace.

use std::collections::VecDeque;
use std::rc::Rc;

use embassy_time::{Duration, Instant};
use pd_message::header::ControlType;
use pd_message::{Header, MessageType, SpecRevision};
use pd_phy::{Rp, Sop, TxError, TxMode};

use crate::plug::{Marker, Plug};

pub type Frame = Rc<[u8]>;
type Outcome = Result<Instant, TxError<()>>;

const fn us(us: u64) -> Duration {
    Duration::from_micros(us)
}

/// tReceive (Table 7.10), from the end of a frame to the end of its GoodCRC.
const CRC_RECEIVE: Duration = us(1_000);
/// Start of a GoodCRC: at least tInterFrameGap (25 µs), at most tTransmit.
const TURNAROUND: Duration = us(30);
/// tTransitionWindow (20 µs) to see an idle line, then tInterFrameGap (§5.3.4.9).
const IDLE: Duration = us(50);
/// A Fast Role Swap signal, 60 to 120 µs (tFRSwapTx).
const FAST_SWAP: Duration = us(90);
/// Two transmitters that start this close together do not see each other.
const BLIND: Duration = us(20);

/// Time on the wire at 300 kbit/s: preamble (64), ordered set (20), then for a
/// frame 4b5b data, CRC (40) and EOP (5) (Figure 5.1).
fn airtime(frame_len: Option<usize>) -> Duration {
    let bits = 64 + 20 + frame_len.map_or(0, |len| len as u64 * 10 + 40 + 5);
    us((bits * 10).div_ceil(3))
}

/// SplitMix64. Everything random in a session comes from one seed.
pub struct Rng(pub u64);

impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Uniform enough in `0..n`.
    pub fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Node {
    Source,
    Sink,
    Plug,
}

pub const PORTS: [Node; 2] = [Node::Source, Node::Sink];

impl Node {
    /// The port at the other end of the cable.
    pub fn partner(self) -> Self {
        match self {
            Self::Source => Self::Sink,
            Self::Sink => Self::Source,
            Self::Plug => unreachable!("a plug has no partner"),
        }
    }
}

/// Something that can be lost. Frames are numbered from 0 per session, retries
/// and cable traffic included; a GoodCRC has the number of its frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    Frame(usize),
    GoodCrc(usize),
    HardReset,
    FastSwap,
}

/// Decides, in wire order, whether the others miss what this node sends.
pub type Faults = Box<dyn FnMut(Slot, Node) -> bool>;

#[derive(Debug, Clone)]
pub enum Notice {
    /// First bit of a frame. `attempt` is 0 for the first try.
    Start {
        from: Node,
        sop: Sop,
        frame: Frame,
        attempt: u8,
        mode: TxMode,
    },
    /// End of the GoodCRC sent by the receiver. A repeated MessageID is not `fresh`.
    Heard {
        by: Node,
        from: Node,
        sop: Sop,
        frame: Frame,
        fresh: bool,
    },
    /// What the sending PHY tells its engine.
    Sent {
        from: Node,
        frame: Frame,
        outcome: Outcome,
    },
    Lost(Slot),
    Collision,
    /// End of Hard Reset Signaling. The partner may have missed it.
    HardReset {
        from: Node,
        heard: bool,
    },
    CableReset,
    /// End of a Fast Role Swap signal. The partner notices it only if it is
    /// watching.
    FastSwap {
        from: Node,
        heard: bool,
    },
}

#[derive(Clone)]
pub enum What {
    Message(Sop, Frame),
    HardReset,
    CableReset,
}

enum Phase {
    Waiting(Instant),
    OnAir,
    Unacknowledged(Instant),
    Done(Instant, Outcome),
}

struct Job {
    what: What,
    mode: TxMode,
    attempt: u8,
    phase: Phase,
}

pub enum Incoming {
    Message {
        sop: Sop,
        frame: Frame,
        acknowledged_at: Instant,
    },
    HardReset,
    FastSwap,
}

struct Arrival {
    visible: Instant,
    incoming: Incoming,
    /// An unread SOP message makes the PHY discard what it is told to send.
    displaces: bool,
}

/// The controller of one port. It acknowledges and stores frames on its own;
/// its engine learns about them `latency` later.
#[derive(Default)]
struct Phy {
    on: bool,
    /// None is Rd.
    rp: Option<Rp>,
    /// Waits for a Fast Role Swap signal.
    watching: bool,
    vconn: bool,
    latency: Duration,
    inbox: VecDeque<Arrival>,
    job: Option<Job>,
}

enum Load {
    Message(Sop, Frame, usize),
    /// The acknowledged frame travels along, to be delivered when this ends.
    GoodCrc(Node, Sop, Frame, usize),
    HardReset,
    CableReset,
    FastSwap,
}

struct Signal {
    from: Node,
    load: Load,
    start: Instant,
    end: Instant,
    garbled: bool,
}

pub struct Wire {
    line: Vec<Signal>,
    idle_since: Instant,
    /// The GoodCRC that is due, sent by the first node to the second.
    ack: Option<(Instant, Node, Node, Sop, Frame, usize)>,
    phys: [Phy; 2],
    pub plug: Plug,
    pub frames: usize,
    /// Last MessageID heard, by receiver and sender.
    ids: [[Option<u8>; 3]; 3],
    /// MessageID of the PS_RDY that made a port the sink. Only a repeat of it is old.
    swapped_by: [Option<u8>; 2],
    /// Times at which an engine learns something.
    news: Vec<Instant>,
    pub notices: Vec<(Instant, Notice)>,
    pub faults: Faults,
    pub rng: Rng,
    /// Controllers may or may not discard for a repeated MessageID: the
    /// protocol layer would not (Figure 9.10), a TCPC cannot tell.
    pub duplicates_displace: bool,
    /// Present Source_Capabilities to the sink as sent by a PD 2.0 source.
    pub force_rev2: bool,
}

fn message_id(frame: &[u8]) -> u8 {
    header(frame).message_id()
}

pub fn header(frame: &[u8]) -> Header {
    Header::from_bytes([frame[0], frame[1]])
}

fn is_soft_reset(frame: &[u8]) -> bool {
    header(frame).message_type() == MessageType::Control(ControlType::SoftReset)
}

/// Table 6.2, B7…6: 01b is Revision 2.0.
fn as_rev2(frame: &[u8]) -> Frame {
    let mut bytes = frame.to_vec();
    bytes[0] = bytes[0] & 0x3f | 0x40;
    bytes.into()
}

impl Wire {
    pub fn new(marker: Option<Marker>, latency: [Duration; 2], rng: Rng) -> Self {
        Self {
            line: Vec::new(),
            idle_since: Instant::MIN,
            ack: None,
            phys: latency.map(|latency| Phy {
                latency,
                ..Phy::default()
            }),
            plug: Plug::new(marker),
            frames: 0,
            ids: Default::default(),
            swapped_by: [None; 2],
            news: Vec::new(),
            notices: Vec::new(),
            faults: Box::new(|_, _| false),
            rng,
            duplicates_displace: true,
            force_rev2: false,
        }
    }

    fn phy(&mut self, node: Node) -> &mut Phy {
        &mut self.phys[node as usize]
    }

    fn note(&mut self, at: Instant, notice: Notice) {
        self.notices.push((at, notice));
    }

    // What an engine can do. Everything else happens on its own.

    pub fn attach(&mut self, node: Node) {
        self.phy(node).on = true;
    }

    /// VBUS returns after a Hard Reset: every MessageID is new.
    pub fn start_over(&mut self) {
        self.ids = Default::default();
    }

    /// A power role swap is over for this port: any MessageID may follow (§7.32.1.3).
    pub fn end_swap(&mut self, node: Node) {
        let last = self.ids[node as usize][node.partner() as usize].take();
        self.swapped_by[node as usize] = last.filter(|_| self.rp(node).is_none());
    }

    /// The engine of this port is gone, and with it everything it had queued.
    pub fn leave(&mut self, node: Node) {
        let phy = self.phy(node);
        *phy = Phy {
            latency: phy.latency,
            ..Phy::default()
        };
        self.ids[node as usize] = Default::default();
        self.set_vconn(node, false, Instant::now());
    }

    /// Unplug: both controllers forget everything, VCONN goes away.
    pub fn detach(&mut self) {
        PORTS.into_iter().for_each(|node| self.leave(node));
        self.line.clear();
        self.ack = None;
        self.ids = Default::default();
    }

    pub fn set_rp(&mut self, node: Node, rp: Option<Rp>) {
        self.phy(node).rp = rp;
        let both = self.phys.iter().all(|phy| phy.rp.is_some());
        assert!(!both, "Rp at both ends");
    }

    pub fn rp(&self, node: Node) -> Option<Rp> {
        self.phys[node as usize].rp
    }

    /// The port that presents Rp.
    pub fn source(&self) -> Option<Node> {
        PORTS.into_iter().find(|&node| self.rp(node).is_some())
    }

    /// The level that this sink sees. The USB Type-C Current is 3 A, which is
    /// the same resistor as SinkTxOK (Table 5.1).
    pub fn sink_tx_ok(&self, node: Node) -> bool {
        matches!(self.rp(node.partner()), Some(Rp::TypeC | Rp::SinkTxOk))
    }

    /// True if this voids a signal that the engine has not heard about.
    pub fn watch(&mut self, node: Node, on: bool) -> bool {
        let phy = self.phy(node);
        phy.watching = on;
        let before = phy.inbox.len();
        phy.inbox
            .retain(|a| !matches!(a.incoming, Incoming::FastSwap));
        phy.inbox.len() != before
    }

    /// Pull CC low, whatever is on the line.
    pub fn signal_fast_swap(&mut self, node: Node, now: Instant) {
        self.ack = None;
        // The partner drops what it was just acknowledging.
        self.line.retain(|signal| {
            !matches!(signal.load, Load::GoodCrc(..)) || signal.from != node.partner()
        });
        self.start(node, Load::FastSwap, now, now + FAST_SWAP);
    }

    /// The same without the engine, which hears of it like of the partner's.
    pub fn signal_by_itself(&mut self, node: Node, now: Instant) {
        self.signal_fast_swap(node, now);
        self.interrupt(node, Incoming::FastSwap, TxError::FastRoleSwap, now);
    }

    /// The engine knows.
    pub fn forget_signal(&mut self, node: Node) {
        let inbox = &mut self.phy(node).inbox;
        inbox.retain(|arrival| !matches!(arrival.incoming, Incoming::FastSwap));
    }

    /// This port believes that it has seen the signal.
    pub fn alarm(&mut self, node: Node, now: Instant) -> bool {
        if self.resets(node) {
            return false; // It does not listen while it sends.
        }
        let phy = self.phy(node);
        let watching = std::mem::take(&mut phy.watching);
        let reset = (phy.inbox.iter()).any(|a| matches!(a.incoming, Incoming::HardReset));
        if !phy.on || !watching || reset {
            return false;
        }
        self.interrupt(node, Incoming::FastSwap, TxError::FastRoleSwap, now);
        true
    }

    /// Is this port sending Hard Reset Signaling right now?
    fn resets(&self, node: Node) -> bool {
        let job = self.phys[node as usize].job.as_ref();
        job.is_some_and(|job| matches!((&job.what, &job.phase), (What::HardReset, Phase::OnAir)))
    }

    /// Tell the engine once: with the message it is sending, or on its own.
    fn interrupt(&mut self, node: Node, incoming: Incoming, error: TxError<()>, now: Instant) {
        // A Hard Reset that is on the line was sent, whatever happens to it.
        let sent = error == TxError::FastRoleSwap && self.resets(node);
        let phy = self.phy(node);
        let visible = now + phy.latency;
        if matches!(&phy.job, Some(job) if !matches!(job.phase, Phase::Done(..))) && !sent {
            return self.finish(node, now, visible, Err(error));
        }
        // Before any message that the engine has not read yet.
        phy.inbox.push_front(Arrival {
            visible,
            incoming,
            displaces: false,
        });
        self.news.push(visible);
    }

    pub fn set_vconn(&mut self, node: Node, on: bool, now: Instant) {
        self.phy(node).vconn = on;
        let powered = self.phys.iter().any(|phy| phy.vconn);
        self.plug.power(powered.then_some(now));
        if !powered {
            self.forget_plug();
        }
    }

    pub fn vconn(&self, node: Node) -> bool {
        self.phys[node as usize].vconn
    }

    /// A Hard Reset or the signal of a Fast Role Swap. One notification each: from
    /// this call instead of `receive`.
    pub fn interrupted(&mut self, node: Node) -> Option<TxError<()>> {
        let inbox = &mut self.phy(node).inbox;
        let interrupt = match inbox.front()?.incoming {
            Incoming::HardReset => TxError::HardReset,
            Incoming::FastSwap => TxError::FastRoleSwap,
            Incoming::Message { .. } => return None,
        };
        inbox.pop_front();
        Some(interrupt)
    }

    pub fn submit(&mut self, node: Node, what: What, mode: TxMode, now: Instant) {
        let rp_ok = self.sink_tx_ok(node);
        let interrupt = self.interrupted(node);
        let phy = self.phy(node);
        assert!(phy.job.is_none(), "{node:?} transmits twice at once");
        let refused = if interrupt.is_some() {
            interrupt
        } else if !matches!(what, What::Message(..)) {
            phy.inbox.clear();
            None
        } else if mode == TxMode::StartAms && !rp_ok {
            Some(TxError::Deferred)
        } else if phy.inbox.iter().any(|a| a.displaces) {
            Some(TxError::Discarded)
        } else {
            None
        };
        phy.job = Some(Job {
            what,
            mode,
            attempt: 0,
            phase: Phase::Waiting(now),
        });
        if let Some(error) = refused {
            self.finish(node, now, now, Err(error));
        }
    }

    /// The result of the last submission, once the engine can know it.
    pub fn outcome(&mut self, node: Node, now: Instant) -> Option<Outcome> {
        let job = &mut self.phy(node).job;
        match job.as_ref()?.phase {
            Phase::Done(visible, outcome) if visible <= now => {
                *job = None;
                Some(outcome)
            }
            _ => None,
        }
    }

    pub fn receive(&mut self, node: Node, now: Instant) -> Option<Incoming> {
        let inbox = &mut self.phy(node).inbox;
        (inbox.front()?.visible <= now)
            .then(|| inbox.pop_front())?
            .map(|a| a.incoming)
    }

    // The line itself, driven by time.

    /// Next time at which something happens here without outside help.
    pub fn next_due(&self) -> Option<Instant> {
        let news = self.news.iter().copied().min();
        [self.next_event(), news].into_iter().flatten().min()
    }

    /// Catch up with the clock. True if an engine has something to look at.
    pub fn run(&mut self, now: Instant) -> bool {
        while let Some(at) = self.next_event().filter(|&at| at <= now) {
            self.step(at);
        }
        let waiting = self.news.len();
        self.news.retain(|&at| at > now);
        self.news.len() != waiting
    }

    fn next_event(&self) -> Option<Instant> {
        let ends = self.line.iter().map(|s| s.end);
        let ack = self.ack.iter().map(|ack| ack.0);
        let jobs = self
            .phys
            .iter()
            .filter_map(|phy| match phy.job.as_ref()?.phase {
                Phase::Waiting(from) => self.start_time(from),
                Phase::Unacknowledged(until) => Some(until),
                Phase::OnAir | Phase::Done(..) => None,
            });
        let reply = self
            .plug
            .reply
            .iter()
            .filter_map(|&(at, _)| self.start_time(at));
        ends.chain(ack).chain(jobs).chain(reply).min()
    }

    /// When a transmitter that is ready at `from` starts: at once on an idle
    /// line, or while it cannot yet see that somebody else has just started.
    fn start_time(&self, from: Instant) -> Option<Instant> {
        // `idle_since` is Instant::MIN before the first frame.
        let at = from.max(self.idle_since + IDLE);
        self.line.iter().all(|s| at < s.start + BLIND).then_some(at)
    }

    fn step(&mut self, now: Instant) {
        if let Some(i) = self.line.iter().position(|s| s.end <= now) {
            let signal = self.line.remove(i);
            return self.ended(signal, now);
        }
        if let Some((_, from, to, sop, frame, index)) = self.ack.take_if(|ack| ack.0 <= now) {
            let end = now + airtime(Some(2));
            return self.start(from, Load::GoodCrc(to, sop, frame, index), now, end);
        }
        for node in PORTS {
            let ready = match self.phys[node as usize].job.as_ref().map(|job| &job.phase) {
                Some(&Phase::Unacknowledged(until)) if until <= now => {
                    return self.unacknowledged(node, now);
                }
                Some(&Phase::Waiting(from)) => self.start_time(from),
                _ => None,
            };
            if ready.is_some_and(|at| at <= now) {
                return self.send(node, now);
            }
        }
        let (_, frame) = self.plug.reply.take().expect("no event was due");
        self.start_message(Node::Plug, Sop::SopPrime, frame, 0, TxMode::Normal, now);
    }

    fn start(&mut self, from: Node, load: Load, start: Instant, end: Instant) {
        let garbled = !self.line.is_empty();
        if garbled {
            self.line.iter_mut().for_each(|s| s.garbled = true);
            self.note(start, Notice::Collision);
        }
        self.line.push(Signal {
            from,
            load,
            start,
            end,
            garbled,
        });
    }

    fn start_message(
        &mut self,
        from: Node,
        sop: Sop,
        frame: Frame,
        attempt: u8,
        mode: TxMode,
        now: Instant,
    ) {
        if is_soft_reset(&frame)
            && let Some(partner) = self.listener(from, sop)
        {
            // The sender accepts any MessageID from now on (§7.32.1.3).
            self.ids[from as usize][partner as usize] = None;
        }
        self.note(
            now,
            Notice::Start {
                from,
                sop,
                frame: frame.clone(),
                attempt,
                mode,
            },
        );
        let end = now + airtime(Some(frame.len()));
        let index = self.frames;
        self.frames += 1;
        self.start(from, Load::Message(sop, frame, index), now, end);
    }

    fn send(&mut self, node: Node, now: Instant) {
        let Some(job) = &mut self.phy(node).job else {
            return;
        };
        job.phase = Phase::OnAir;
        let (attempt, mode) = (job.attempt, job.mode);
        match job.what.clone() {
            What::Message(sop, frame) => self.start_message(node, sop, frame, attempt, mode, now),
            What::HardReset => self.start(node, Load::HardReset, now, now + airtime(None)),
            What::CableReset => self.start(node, Load::CableReset, now, now + airtime(None)),
        }
    }

    /// CRCReceiveTimer expired. Retry within tRetry (195 µs), up to
    /// nRetryCount times: 2, or 3 at Revision 2.0 (Table 7.12, PD 2.0 Table 6-34).
    fn unacknowledged(&mut self, node: Node, now: Instant) {
        let retry_at = now + us(25 + self.rng.below(140));
        let Some(job) = &mut self.phy(node).job else {
            return;
        };
        let What::Message(_, frame) = &job.what else {
            return;
        };
        let retries = match header(frame).revision() {
            Some(SpecRevision::Rev2) => 3,
            _ => 2,
        };
        if job.attempt < retries {
            job.attempt += 1;
            job.phase = Phase::Waiting(retry_at);
        } else {
            let visible = now + self.phy(node).latency;
            self.finish(node, now, visible, Err(TxError::NoGoodCrc));
        }
    }

    fn finish(&mut self, node: Node, now: Instant, visible: Instant, outcome: Outcome) {
        let Some(job) = &mut self.phy(node).job else {
            return;
        };
        job.phase = Phase::Done(visible, outcome);
        if let What::Message(_, frame) = &job.what {
            let sent = Notice::Sent {
                from: node,
                frame: frame.clone(),
                outcome,
            };
            self.note(now, sent);
        }
        self.news.push(visible);
    }

    /// Table 7.3: a message on SOP displaces anything this port still has to
    /// send or has sent without an answer.
    fn displace(&mut self, node: Node, now: Instant, visible: Instant) {
        let pending = matches!(
            self.phy(node).job,
            Some(Job {
                what: What::Message(..),
                phase: Phase::Waiting(_) | Phase::Unacknowledged(_),
                ..
            })
        );
        if pending {
            self.finish(node, now, visible, Err(TxError::Discarded));
        }
    }

    /// Who acknowledges a frame. A port listens to SOP′ only as VCONN Source.
    fn listener(&self, from: Node, sop: Sop) -> Option<Node> {
        let on = |node: Node| self.phys[node as usize].on;
        match (from, sop) {
            (Node::Source | Node::Sink, Sop::Sop) => Some(from.partner()).filter(|&n| on(n)),
            (Node::Plug, _) => PORTS.into_iter().find(|&n| on(n) && self.vconn(n)),
            (_, Sop::SopPrime) => Some(Node::Plug),
            (_, Sop::SopDoublePrime) => None,
        }
    }

    fn lost(&mut self, slot: Slot, from: Node, garbled: bool, now: Instant) -> bool {
        let lost = garbled || (self.faults)(slot, from);
        if lost {
            self.note(now, Notice::Lost(slot));
        }
        lost
    }

    fn ended(&mut self, signal: Signal, now: Instant) {
        self.idle_since = now;
        let from = signal.from;
        match signal.load {
            Load::Message(sop, frame, index) => {
                // A Hard Reset may have cut it off.
                if from != Node::Plug
                    && let Some(job) = &mut self.phy(from).job
                    && matches!(job.phase, Phase::OnAir)
                {
                    job.phase = Phase::Unacknowledged(now + CRC_RECEIVE);
                }
                let Some(by) = self.listener(from, sop) else {
                    return;
                };
                if by == Node::Plug && !self.plug.ready(now)
                    || self.lost(Slot::Frame(index), from, signal.garbled, now)
                {
                    return;
                }
                let at = now + TURNAROUND;
                if by != Node::Plug && sop == Sop::Sop && self.displaces(by, from, &frame) {
                    let visible = at + airtime(Some(2)) + self.phy(by).latency;
                    self.displace(by, now, visible);
                }
                self.ack = Some((at, by, from, sop, frame, index));
            }
            Load::GoodCrc(to, sop, frame, index) => {
                self.hear(from, to, sop, frame.clone(), now);
                if !self.lost(Slot::GoodCrc(index), from, signal.garbled, now) && to != Node::Plug {
                    let visible = now + self.phy(to).latency;
                    let waiting = matches!(
                        &self.phy(to).job,
                        Some(Job { what: What::Message(_, sent), phase: Phase::Unacknowledged(_), .. })
                            if Rc::ptr_eq(sent, &frame)
                    );
                    if waiting {
                        self.finish(to, now, visible, Ok(now));
                    }
                }
            }
            Load::HardReset => {
                let visible = now + self.phy(from).latency;
                self.finish(from, now, visible, Ok(now));
                let inbox = &mut self.phy(from).inbox;
                inbox.retain(|arrival| matches!(arrival.incoming, Incoming::FastSwap));
                if self.rp(from).is_none() && self.vconn(from) {
                    self.set_vconn(from, false, now);
                }
                // The rest of the bus either sees the signal or it does not.
                let heard = !self.lost(Slot::HardReset, from, false, now);
                self.ids[from as usize] = Default::default();
                if heard {
                    self.ids = Default::default();
                    self.plug.reset(now);
                    self.hear_reset(from.partner(), now);
                }
                self.note(now, Notice::HardReset { from, heard });
            }
            Load::CableReset => {
                // Unless the signal of a Fast Role Swap was reported meanwhile.
                let phase = self.phy(from).job.as_ref().map(|job| &job.phase);
                if matches!(phase, Some(Phase::OnAir)) {
                    let visible = now + self.phy(from).latency;
                    self.finish(from, now, visible, Ok(now));
                }
                self.forget_plug();
                self.plug.reset(now);
                self.note(now, Notice::CableReset);
            }
            Load::FastSwap => {
                let heard =
                    !self.lost(Slot::FastSwap, from, false, now) && self.alarm(from.partner(), now);
                self.note(now, Notice::FastSwap { from, heard });
            }
        }
    }

    fn forget_plug(&mut self) {
        self.ids[Node::Plug as usize] = Default::default();
        self.ids
            .iter_mut()
            .for_each(|ids| ids[Node::Plug as usize] = None);
    }

    fn fresh(&self, by: Node, from: Node, frame: &[u8]) -> bool {
        let id = Some(message_id(frame));
        let repeated = by != Node::Plug
            && from != Node::Plug
            && header(frame).message_type() == MessageType::Control(ControlType::PsRdy)
            && self.swapped_by[by as usize] == id;
        is_soft_reset(frame) || self.ids[by as usize][from as usize] != id && !repeated
    }

    fn displaces(&self, by: Node, from: Node, frame: &[u8]) -> bool {
        self.duplicates_displace || self.fresh(by, from, frame)
    }

    /// `by` has acknowledged a frame. Its engine gets it even if the GoodCRC is lost.
    fn hear(&mut self, by: Node, from: Node, sop: Sop, frame: Frame, now: Instant) {
        let fresh = self.fresh(by, from, &frame);
        let displaces = sop == Sop::Sop && self.displaces(by, from, &frame);
        self.ids[by as usize][from as usize] = (!is_soft_reset(&frame)).then(|| message_id(&frame));
        if fresh && by != Node::Plug && from != Node::Plug {
            self.swapped_by[by as usize] = None;
        }
        self.note(
            now,
            Notice::Heard {
                by,
                from,
                sop,
                frame: frame.clone(),
                fresh,
            },
        );
        if by == Node::Plug {
            if fresh {
                self.plug.hear(&frame, now);
            }
            return;
        }
        let visible = now + self.phy(by).latency;
        if displaces {
            self.displace(by, now, visible);
        }
        // Table 7.3: a pending message wins against an incoming SOP′ message.
        let busy = matches!(
            self.phy(by).job,
            Some(Job {
                phase: Phase::Waiting(_) | Phase::Unacknowledged(_),
                ..
            })
        );
        if sop != Sop::Sop && busy {
            return;
        }
        let frame = if self.force_rev2 && self.rp(by).is_none() && sop == Sop::Sop {
            as_rev2(&frame)
        } else {
            frame
        };
        self.phy(by).inbox.push_back(Arrival {
            visible,
            incoming: Incoming::Message {
                sop,
                frame,
                acknowledged_at: now,
            },
            displaces,
        });
        self.news.push(visible);
    }

    fn hear_reset(&mut self, node: Node, now: Instant) {
        let phy = self.phy(node);
        if !phy.on {
            return;
        }
        // A sink's controller stops sourcing VCONN by itself (§7.1.3).
        let drop_vconn = phy.rp.is_none() && phy.vconn;
        phy.inbox.clear();
        self.interrupt(node, Incoming::HardReset, TxError::HardReset, now);
        if drop_vconn {
            self.set_vconn(node, false, now);
        }
    }
}
