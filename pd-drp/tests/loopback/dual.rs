//! What a port adds if it can change its power role, and what its application
//! does with the load meanwhile.

use std::collections::VecDeque;

use embassy_time::{Duration, Instant, Timer};
use pd_drp::{PowerEvent, SwapDecision};
use pd_message::PowerRole;
use pd_message::pdo::FrsCurrent;
use pd_phy::{DualRolePhy, Roles, Rp};

use crate::bench::Port;
use crate::wire::{Node, Rng};

/// The dual-role side of both applications.
pub struct DualApp {
    pub ports: [bool; 2],
    /// Consumed one per PR_Swap, then Accept.
    pub answers: VecDeque<SwapDecision>,
    /// Holds power ready for a Fast Role Swap.
    pub accepts_fast_swap: bool,
    /// The sink has said that it is ready to take over.
    pub fast_swap_ready: bool,
    /// Now and then a swap is refused.
    pub obliging: bool,
    dice: Rng,
    /// By port, not by role.
    pub events: Vec<(Node, PowerEvent)>,
    /// Power role swaps and fast ones in all attachments.
    pub swaps: [usize; 2],
}

impl DualApp {
    pub fn new(ports: [bool; 2], seed: u64) -> Self {
        Self {
            ports,
            answers: VecDeque::new(),
            accepts_fast_swap: true,
            fast_swap_ready: false,
            obliging: true,
            dice: Rng(seed),
            events: Vec::new(),
            swaps: [0; 2],
        }
    }

    pub fn forget(&mut self) {
        self.fast_swap_ready = false;
    }

    fn decide(&mut self) -> SwapDecision {
        if let Some(answer) = self.answers.pop_front() {
            return answer;
        }
        match self.dice.below(8) {
            0 if !self.obliging => SwapDecision::Reject,
            1 if !self.obliging => SwapDecision::Wait,
            _ => SwapDecision::Accept,
        }
    }
}

impl DualRolePhy for Port {
    const FAST_ROLE_SWAP_SIGNAL: bool = true;

    async fn set_power_role(&mut self, roles: Roles) -> Result<(), ()> {
        self.with(|w, now| {
            let rp = (roles.power == PowerRole::Source).then_some(Rp::TypeC);
            w.wire.set_rp(self.node, rp);
            w.follow_rp();
            if rp.is_some() {
                w.referee.set_rp(Rp::TypeC, now);
            }
            let role = w.role(self.node);
            w.log_port(format!("{role:?} presents {rp:?}"));
            w.referee.set_roles(role, roles);
        });
        Ok(())
    }

    async fn signal_fast_role_swap(&mut self) -> Result<Instant, ()> {
        let by_itself = self.with(|w, _| {
            w.wire.forget_signal(self.node); // This call counts as the report.
            w.signaled.take_if(|(of, _)| *of == self.node)
        });
        if let Some((_, at)) = by_itself {
            return Ok(at);
        }
        let start = self.with(|w, now| {
            w.log_port("the engine signals");
            w.wire.signal_fast_swap(self.node, now);
            now
        });
        Timer::after(Duration::from_micros(90)).await;
        Ok(start)
    }
}

impl pd_drp::Supply for Port {
    async fn release(&mut self) -> Result<(), ()> {
        self.vbus_release().await;
        Ok(())
    }
}

impl pd_drp::Policy for Port {
    fn power_event(&mut self, event: PowerEvent) {
        self.with(|w, now| {
            w.log_port(format!("{:?}: {event:?}", w.role(self.node)));
            let mut before = w.dual.events.iter().rev().filter(|(of, event)| {
                *of == self.node && !matches!(event, PowerEvent::FastSwapReady(_))
            });
            let swapped = matches!(
                before.next(),
                Some((_, PowerEvent::Swapping | PowerEvent::FastSwapping))
            );
            w.dual.events.push((self.node, event));
            match event {
                PowerEvent::Role(role) => {
                    if swapped {
                        w.wire.end_swap(self.node);
                    }
                    let source = w.wire.rp(self.node).is_some();
                    assert_eq!(source, role == PowerRole::Source, "Rp and the role differ");
                    if !source && w.role(self.node) == Node::Sink {
                        w.load.begin(now);
                        w.sink.resetting = false;
                    }
                }
                PowerEvent::Swapping if w.role(self.node) == Node::Sink => {
                    w.load.stand_by(now);
                    w.sink.resetting = true;
                }
                // Without the signal, the sink detaches once VBUS is gone.
                PowerEvent::FastSwapping if w.role(self.node) == Node::Sink => {
                    w.sink.resetting = true;
                    w.dual.fast_swap_ready = false;
                }
                PowerEvent::FastSwapping => {}
                PowerEvent::Swapping | PowerEvent::SwapAborted(_) => {}
                PowerEvent::FastSwapReady(ready) => {
                    assert_ne!(w.dual.fast_swap_ready, ready, "told twice");
                    w.dual.fast_swap_ready = ready;
                }
            }
        });
    }

    fn accept_power_role_swap(&mut self, role: PowerRole) -> SwapDecision {
        self.with(|w, _| {
            let is = w.role(self.node);
            assert_eq!(is == Node::Sink, role == PowerRole::Source);
            w.dual.decide()
        })
    }

    fn accept_fast_role_swap(&mut self, current: FrsCurrent) -> bool {
        assert_ne!(current, FrsCurrent::NotSupported);
        self.with(|w, _| w.dual.accepts_fast_swap)
    }
}
