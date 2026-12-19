//! What the applications can rely on: an event for every command that promises one,
//! and the truth about who supplies VCONN.

use embassy_time::Instant;
use pd_protocol::{AltMode, ModeCommand, Promise};

use crate::wire::Node;

#[derive(Default)]
pub struct Ledger {
    open: Vec<(Node, Promise)>,
    /// The command that a port has just taken, and what that promises.
    last: [Option<(Instant, Option<Promise>)>; 2],
    /// Whether a port supplies VCONN, as its application knows it.
    pub vconn: [bool; 2],
}

pub fn of_mode(command: ModeCommand) -> Option<Promise> {
    match command {
        ModeCommand::Enter(entry) => Some(Promise::Mode(entry.mode())),
        _ => None,
    }
}

impl Ledger {
    /// A new engine knows nothing of the promises of the last one.
    pub fn boot(&mut self, port: Node, vconn: bool) {
        self.open.retain(|(of, _)| *of != port);
        self.last[port as usize] = None;
        self.vconn[port as usize] = vconn;
    }

    pub fn taken(&mut self, port: Node, promise: Option<Promise>, now: Instant) {
        self.last[port as usize] = Some((now, promise));
        self.open.extend(promise.map(|promise| (port, promise)));
    }

    /// Not everything has a command: this port may have answered a request, or the
    /// partner has entered a mode.
    pub fn kept(&mut self, port: Node, promise: Promise) {
        if let Some(i) = self.open.iter().position(|open| *open == (port, promise)) {
            self.open.remove(i);
        }
    }

    /// A command that is refused at once may get no other event. One that had to wait
    /// gets its own as well, unless its mode is active by now: a Fast Role Swap taken
    /// at the same moment may be the reason.
    pub fn invalid(&mut self, port: Node, active: &[AltMode], now: Instant) {
        let last = self.last[port as usize].take();
        match last
            .filter(|(at, _)| *at == now)
            .and_then(|(_, promise)| promise)
        {
            Some(promise) => {
                let newest = self.open.iter().rposition(|o| *o == (port, promise));
                if let Some(i) = newest {
                    self.open.remove(i);
                }
            }
            None => self.open.retain(|(of, promise)| {
                *of != port || !matches!(promise, Promise::Mode(mode) if active.contains(mode))
            }),
        }
    }

    pub fn assert_settled(&self) {
        assert!(self.open.is_empty(), "nobody heard of {:?}", self.open);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pd_protocol::{ModeTarget, PayloadKind};

    const PROMISE: Promise = Promise::Payload(ModeTarget::Partner, PayloadKind::Vendor);

    #[test]
    #[should_panic = "nobody heard of"]
    fn a_dropped_command_is_noticed() {
        let mut ledger = Ledger::default();
        let now = Instant::from_millis(5);
        ledger.taken(Node::Sink, Some(PROMISE), now);
        // These mean another command, or another port.
        ledger.invalid(Node::Sink, &[], Instant::from_millis(6));
        ledger.kept(Node::Source, PROMISE);
        ledger.assert_settled();
    }

    #[test]
    fn a_refused_command_is_over() {
        let mut ledger = Ledger::default();
        let now = Instant::from_millis(5);
        ledger.taken(Node::Sink, Some(PROMISE), now);
        ledger.invalid(Node::Sink, &[], now);
        ledger.kept(Node::Sink, PROMISE);
        ledger.assert_settled();
    }
}
