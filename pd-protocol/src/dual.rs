//! What only a dual-role port needs: requests for a power role swap (§9.2.20),
//! and the handover of a live connection from one policy engine to the other.

use pd_message::header::ControlType as C;
use pd_phy::TxMode::{self, Normal};
use pd_phy::{DualRolePhy, Phy, Roles};

use crate::exchange::{Answer, Exchange, Host};
use crate::link::{Contract, Fault, Link, Packet};
use crate::modes::ActiveModes;

/// The answer to a PR_Swap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwapDecision {
    Accept,
    Reject,
    /// Perhaps later. One side asks again after at least 100 ms (§7.10.1).
    Wait,
}

/// How an engine starts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Start {
    /// USB Type-C attach.
    Attached,
    /// The PS_RDY of the new source has just ended a power role swap.
    Swapped,
    /// A Hard Reset arrived during the swap, or is due.
    HardReset { received: bool },
}

/// Why an engine stops although the ports stay connected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Handover {
    /// The Accept of a PR_Swap got through, at [`Link::last_sop`].
    Swap,
    /// Fast Role Swap. A sink has seen the signal, a source has yet to send it.
    FastSwap { epr: bool },
    /// Another message came between a Fast Role Swap and the first contract.
    /// Only USB Type-C error recovery helps (§10.4.2).
    Failed,
}

/// Everything about a connection that a power role swap leaves alone: data
/// roles, VCONN, active modes, revision and MessageIDs.
pub struct Connection<'a, P> {
    pub link: Link<'a, P>,
    pub(crate) generation: u32,
    pub(crate) modes: ActiveModes,
    pub(crate) svid_page: usize,
}

impl<'a, P: Phy> Connection<'a, P> {
    pub fn new(phy: &'a mut P, roles: Roles) -> Self {
        Self {
            link: Link::new(phy, roles),
            generation: 0,
            modes: ActiveModes::default(),
            svid_page: 0,
        }
    }
}

impl<'a, P: Phy, H: Host> Exchange<'a, P, H> {
    /// Take over a connection.
    pub fn resume(connection: Connection<'a, P>, host: H) -> Self {
        Self {
            link: connection.link,
            host,
            queued: None,
            generation: connection.generation,
            modes: connection.modes,
            svid_page: connection.svid_page,
        }
    }

    /// Give it to the other engine.
    pub fn suspend(self) -> Connection<'a, P> {
        Connection {
            link: self.link,
            generation: self.generation,
            modes: self.modes,
            svid_page: self.svid_page,
        }
    }

    /// Fast Role Swap can start from here. It ends EPR Mode (§7.30.7.2).
    pub fn fast_swap(&self) -> Handover {
        Handover::FastSwap {
            epr: matches!(self.link.contract, Contract::Epr { .. }),
        }
    }

    /// Ask the partner to exchange power roles (§§9.2.20.3, 9.2.20.4). `Got`
    /// tells whether it accepted; if not, it asked to wait. Not in EPR Mode.
    pub async fn swap_power(&mut self, mode: TxMode) -> Result<Answer<bool>, Fault<P::Error>> {
        self.swap(C::PrSwap, mode).await
    }

    /// Answer a PR_Swap. True if the swap begins.
    pub async fn incoming_power_swap(
        &mut self,
        decision: SwapDecision,
    ) -> Result<bool, Fault<P::Error>> {
        let answer = match decision {
            SwapDecision::Accept => C::Accept,
            SwapDecision::Reject => C::Reject,
            SwapDecision::Wait => C::Wait,
        };
        self.link.control(answer, Normal).await?;
        Ok(decision == SwapDecision::Accept)
    }

    /// Send a request that Accept, Reject or Wait answers.
    pub(crate) async fn swap(
        &mut self,
        kind: C,
        mode: TxMode,
    ) -> Result<Answer<bool>, Fault<P::Error>> {
        Ok(match self.request(kind, mode).await? {
            Answer::Got(Packet::Control(C::Accept)) => Answer::Got(true),
            Answer::Got(Packet::Control(C::Wait)) => Answer::Got(false),
            Answer::Got(_) => return Err(Fault::Protocol),
            Answer::NotSupported => Answer::NotSupported,
            Answer::Rejected => Answer::Rejected,
            Answer::Timeout(late) => Answer::Timeout(late),
        })
    }
}

impl<P: DualRolePhy> Link<'_, P> {
    /// Exchange Rp and Rd. Data role, VCONN and contract stay.
    pub async fn swap_power_role(&mut self) -> Result<(), Fault<P::Error>> {
        let roles = self.other_power_role();
        self.phy.set_power_role(roles).await.map_err(Fault::Phy)
    }
}
