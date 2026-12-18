//! Allocation-free, async dual-role USB PD port (R3.3 V1.0): `pd-sink` and
//! `pd-source` on one connector, joined by Power Role Swap (§7.10) and Fast Role
//! Swap (chapter 10). One [`run`] per attach.
//!
//! The application attaches as a source or a sink, as USB Type-C decides, and
//! implements the policies of both crates for one type, plus [`Policy`] for what
//! only a dual-role port has to know. The engine of the present role asks its
//! own policy. Commands belong to a role too: [`PowerEvent::Role`] tells which
//! `command` is polled from then on.
//!
//! Drop the run future on detach, then remove VBUS and VCONN and return the load
//! to default.
#![no_std]
// The engines drive these futures directly; none crosses a thread.
#![allow(async_fn_in_trait)]

mod swap;
mod timers;

use core::convert::Infallible;
use core::future::Future;
use pd_message::SpecRevision;
use pd_message::message::Objects;
use pd_message::pdo::FrsCurrent;
use pd_message::status::{SINK_CAPS_EXTENDED_LEN, SOURCE_CAPS_EXTENDED_LEN};
use pd_phy::{DualRolePhy, Roles};
use pd_protocol::{Connection, EprBlock, Start};
use pd_sink::dual::SourceHalf;
use pd_source::dual::SinkHalf;

pub use pd_message::PowerRole;
pub use pd_protocol::SwapDecision;

/// Both halves of the port. They have to describe the same device: equal IDs,
/// USB Communications Capable and Dual-Role Data (Tables 6.8 and 6.9).
///
/// Set Dual-Role Power in both: in the first sink PDO, and with
/// `dual_role_power` for the source. The Fast Role Swap current in the first
/// sink PDO announces that this port signals a Fast Role Swap when it loses its
/// own power as a source, and how much it then needs.
///
/// A port that attached as a sink cannot know the cable. Unless it is captive,
/// use [`CableConnection::Marked`](pd_source::CableConnection::Marked).
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    pub sink: pd_sink::Config<'a>,
    pub source: pd_source::Config,
}

/// What a dual-role port does with VBUS.
///
/// In a Power Role Swap the engine uses `vbus_off` and `vbus_on`. In a Fast Role
/// Swap the old sink takes over at `vbus_on`. Its power path must have started
/// by itself, see [`SinkPhy::watch_fast_role_swap`](pd_phy::SinkPhy::watch_fast_role_swap);
/// `vbus_on` then only confirms that VBUS is at vSafe5V.
pub trait Supply: pd_source::Supply {
    /// This port has lost its power and signals a Fast Role Swap. Stop driving
    /// VBUS at once, whatever `transition` was doing, and draw up to 500 mA
    /// (iSnkStdby) until VBUS is down to vSafe5V. Return when it is at most 5.5 V,
    /// within 275 ms (tSafe5V). 200 µs later (tSnkFRSwap) the port may draw the
    /// current it has announced. Only used if it has announced one.
    fn release(&mut self) -> impl Future<Output = Result<(), Self::Error>> {
        self.vbus_off()
    }
}

/// What happens to VBUS besides the events of the two engines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerEvent {
    /// The port now has this role, after attach or a swap. `command` of this
    /// role is polled from now on.
    ///
    /// There is no contract yet. As a sink, draw no more than the USB Type-C
    /// Current, and take the loss of VBUS for a detach again. As a source, watch
    /// CC for a detach. The data role stays as it was.
    Role(PowerRole),
    /// A Hard Reset has ended a swap, and the port now has this role. Leave the
    /// load as it is: `HardReset` of the engine follows. `command` of this role
    /// is polled from now on.
    SwapAborted(PowerRole),
    /// A Power Role Swap begins. The contract is over.
    ///
    /// A sink has 15 ms (tSnkSwapStdby) to reduce its load to 2.5 mA
    /// (iSnkSwapStdby). VBUS then goes off, which is not a detach. A source
    /// switches VBUS off after 26 ms, and draws no more than 2.5 mA afterwards.
    Swapping,
    /// A Fast Role Swap begins, and with it EPR Mode ends. The old sink has to
    /// supply VBUS now; the old source has signaled that it cannot. Neither
    /// takes a change of VBUS for a detach until [`Self::Role`] or
    /// [`Self::SwapAborted`].
    ///
    /// The partner may have agreed to a VCONN_Swap or DR_Swap at the last moment.
    /// Then `VconnSource(false)` or `DataRole` of the old role follow.
    FastSwapping,
    /// As a sink: ready to take over in a Fast Role Swap, or no longer. While
    /// ready, hold the promised power in reserve and do not take the loss of
    /// VBUS for a detach at once (§10.2). [`Self::FastSwapping`] uses it up.
    FastSwapReady(bool),
}

/// Policy of a dual-role port, besides that of each role. Shared properties such
/// as `identity`, `modes`, `manufacturer_name` or `supports_data_reset` have to be
/// the same in both.
pub trait Policy: pd_sink::Policy + pd_source::Policy {
    fn power_event(&mut self, event: PowerEvent);

    /// The partner asks this port to become `role`. The default keeps the role:
    /// that is allowed, but the port must be able to answer (Table 7.4).
    fn accept_power_role_swap(&mut self, _role: PowerRole) -> SwapDecision {
        SwapDecision::Reject
    }

    /// The source needs this current if it loses its power. Can this port, now a
    /// sink, hold it ready and take over in a Fast Role Swap? Requires PHY
    /// support. Its USB Type-C Current as a source must not be lower (§10.4.1).
    /// The engine then takes over VCONN as well, if the PHY can supply it. If the
    /// source wants VCONN back later, it gets it. The port stays ready, and after
    /// the swap takes VCONN again if the cable has to be identified for EPR.
    /// Otherwise use `Command::SwapVconn`.
    fn accept_fast_role_swap(&mut self, _current: FrsCurrent) -> bool {
        false
    }
}

/// Terminal conditions. On return remove the load, VBUS and VCONN. All except
/// [`Error::InvalidConfig`] and [`pd_sink::Error::NoResponse`] need USB Type-C
/// error recovery, which has to begin within 15 ms (tInitiateErrorRecovery).
#[derive(Debug, thiserror::Error)]
pub enum Error<P, S> {
    #[error("the two halves of the port contradict each other or the PHY")]
    InvalidConfig,
    #[error("PHY failure")]
    Phy(P),
    #[error("power supply failure")]
    Supply(S),
    /// VBUS missed its level during a swap.
    #[error("VBUS did not change in time for a power role swap")]
    SupplyTimeout,
    /// The partner did not do its part of a swap, or sent something else. A Fast
    /// Role Swap lasts until the next contract (§10.4.2). It also fails if a Hard
    /// Reset arrives while neither port presents Rp.
    #[error("power role swap failed; Type-C error recovery required")]
    SwapFailed,
    #[error("the port failed as a sink")]
    Sink(pd_sink::Error<P>),
    #[error("the port failed as a source")]
    Source(pd_source::Error<P, S>),
}

/// Run from USB Type-C attach until detach (cancellation) or a terminal error.
/// `attached_as` is what USB Type-C decided: Source with Rp or Sink with Rd.
pub async fn run<P: DualRolePhy, S: Supply, Dpm: Policy>(
    phy: &mut P,
    supply: &mut S,
    policy: &mut Dpm,
    config: Config<'_>,
    attached_as: PowerRole,
) -> Result<Infallible, Error<P::Error, S::Error>> {
    let mut port = Port::new::<P, Dpm>(policy, config).ok_or(Error::InvalidConfig)?;
    port.unchunked = phy.supports_unchunked();
    let roles = match attached_as {
        PowerRole::Sink => Roles::SINK,
        PowerRole::Source => Roles::SOURCE,
    };
    // Nobody could do that when the last attachment ended.
    if P::FAST_ROLE_SWAP {
        phy.watch_fast_role_swap(false).await.map_err(Error::Phy)?;
    }
    phy.set_power_role(roles).await.map_err(Error::Phy)?;
    let mut connection = Connection::new(phy, roles);
    let mut start = Start::Attached;
    loop {
        let role = connection.link.power_role();
        policy.power_event(match start {
            Start::HardReset { .. } => PowerEvent::SwapAborted(role),
            _ => PowerEvent::Role(role),
        });
        let handover;
        (connection, handover) = match role {
            PowerRole::Sink => {
                let setup = port.sink;
                pd_sink::dual::serve(connection, policy, &mut port, setup, start)
                    .await
                    .map_err(Error::Sink)?
            }
            PowerRole::Source => {
                let setup = port.source;
                pd_source::dual::serve(connection, supply, policy, &mut port, setup, start)
                    .await
                    .map_err(Error::Source)?
            }
        };
        start = swap::perform(&mut connection.link, supply, policy, handover).await?;
    }
}

/// Lets each engine answer for the other role.
struct Port<'a> {
    sink: pd_sink::dual::Setup<'a>,
    source: pd_source::dual::Setup,
    unchunked: bool,
}

impl<'a> Port<'a> {
    fn new<P: DualRolePhy, Dpm: Policy>(policy: &mut Dpm, config: Config<'a>) -> Option<Self> {
        let sink = pd_sink::dual::Setup::new::<P, Dpm>(policy, config.sink, true)?;
        let source = pd_source::dual::Setup::new::<P, Dpm>(policy, config.source, true)?;
        let first = sink.first();
        let (a, b) = (&config.sink.extended, &config.source.extended);
        let consistent = P::DATA_ROLE_SWAP
            && first.dual_role_data() == config.source.dual_role_data
            && first.usb_communications_capable() == config.source.usb_communications
            && sink.identity() == source.identity()
            && pd_sink::Policy::supports_data_reset(policy)
                == pd_source::Policy::supports_data_reset(policy)
            && (a.vid, a.pid, a.xid) == (b.vid, b.pid, b.xid)
            && (first.frs_current() == FrsCurrent::NotSupported || P::FAST_ROLE_SWAP_SIGNAL);
        consistent.then_some(Self {
            sink,
            source,
            unchunked: false,
        })
    }
}

impl<Dpm: Policy> SourceHalf<Dpm> for Port<'_> {
    const DUAL_ROLE: bool = true;

    fn accept_swap(&mut self, policy: &mut Dpm) -> SwapDecision {
        policy.accept_power_role_swap(PowerRole::Source)
    }

    fn accept_fast_swap(&mut self, policy: &mut Dpm, current: FrsCurrent) -> bool {
        policy.accept_fast_role_swap(current)
    }

    fn fast_swap_armed(&mut self, policy: &mut Dpm, armed: bool) {
        policy.power_event(PowerEvent::FastSwapReady(armed));
    }

    fn capabilities(&mut self, policy: &mut Dpm, revision: SpecRevision) -> Objects {
        (self.source).capabilities(policy, revision, self.unchunked)
    }

    fn epr_capabilities(&mut self, policy: &mut Dpm) -> Option<EprBlock> {
        self.source.epr_capabilities(policy, self.unchunked)
    }

    fn capabilities_extended(&self) -> [u8; SOURCE_CAPS_EXTENDED_LEN] {
        self.source.capabilities_extended()
    }

    fn info(&mut self, policy: &mut Dpm) -> Objects {
        self.source.info(policy)
    }
}

impl<Dpm: Policy> SinkHalf<Dpm> for Port<'_> {
    const DUAL_ROLE: bool = true;

    fn accept_swap(&mut self, policy: &mut Dpm) -> SwapDecision {
        policy.accept_power_role_swap(PowerRole::Sink)
    }

    fn fast_swap(&self) -> bool {
        self.sink.first().frs_current() != FrsCurrent::NotSupported
    }

    fn capabilities(&self, revision: SpecRevision) -> Objects {
        self.sink.capabilities(revision)
    }

    fn epr_capabilities(&self) -> Option<EprBlock> {
        self.sink.epr_capabilities()
    }

    fn capabilities_extended(&self) -> [u8; SINK_CAPS_EXTENDED_LEN] {
        self.sink.capabilities_extended()
    }
}
