//! The sink as one half of a dual-role port. An interface for `pd-drp`, which
//! may change between releases.

use pd_message::message::Objects;
use pd_message::pdo::FrsCurrent;
use pd_message::status::{ManufacturerInfo, SOURCE_CAPS_EXTENDED_LEN};
use pd_message::vdm::PortIdentity;
use pd_message::{SpecRevision, pdo::SinkFixed};
use pd_phy::SinkPhy;
use pd_protocol::{Connection, EprBlock, Handover, Start, SwapDecision};

use crate::{Config, Error, Policy};

/// The other half. The engine owns the policy `D` and lends it out.
pub trait SourceHalf<D> {
    const DUAL_ROLE: bool;

    /// The partner wants to become the sink.
    fn accept_swap(&mut self, policy: &mut D) -> SwapDecision;

    /// Can this port take over VBUS with this current in a Fast Role Swap?
    fn accept_fast_swap(&mut self, policy: &mut D, current: FrsCurrent) -> bool;

    /// The PHY has started or stopped to watch for the Fast Role Swap signal.
    fn fast_swap_armed(&mut self, policy: &mut D, armed: bool);

    /// Source_Capabilities, not limited by the cable (§7.17).
    fn capabilities(&mut self, policy: &mut D, revision: SpecRevision) -> Objects;

    /// The same for EPR. None without EPR as a source.
    fn epr_capabilities(&mut self, policy: &mut D) -> Option<EprBlock>;

    fn capabilities_extended(&self) -> [u8; SOURCE_CAPS_EXTENDED_LEN];

    fn info(&mut self, policy: &mut D) -> Objects;
}

/// A port that never becomes a source.
pub(crate) struct SinkOnly;

impl<D> SourceHalf<D> for SinkOnly {
    const DUAL_ROLE: bool = false;

    fn accept_swap(&mut self, _policy: &mut D) -> SwapDecision {
        SwapDecision::Reject
    }

    fn accept_fast_swap(&mut self, _policy: &mut D, _current: FrsCurrent) -> bool {
        false
    }

    fn fast_swap_armed(&mut self, _policy: &mut D, _armed: bool) {}

    fn capabilities(&mut self, _policy: &mut D, _revision: SpecRevision) -> Objects {
        Objects::default()
    }

    fn epr_capabilities(&mut self, _policy: &mut D) -> Option<EprBlock> {
        None
    }

    fn capabilities_extended(&self) -> [u8; SOURCE_CAPS_EXTENDED_LEN] {
        [0; _]
    }

    fn info(&mut self, _policy: &mut D) -> Objects {
        Objects::default()
    }
}

/// A checked description of the sink.
#[derive(Clone, Copy)]
pub struct Setup<'a> {
    pub(crate) config: Config<'a>,
    pub(crate) first: SinkFixed,
    pub(crate) manufacturer: ManufacturerInfo,
    pub(crate) identity: Option<PortIdentity>,
}

impl<'a> Setup<'a> {
    pub fn new<P: SinkPhy, D: Policy>(policy: &D, config: Config<'a>, dual: bool) -> Option<Self> {
        crate::engine::check::<P, D>(policy, config, dual)
    }

    /// Flags of the port, from its 5 V supply.
    pub fn first(&self) -> SinkFixed {
        self.first
    }

    pub fn identity(&self) -> Option<PortIdentity> {
        self.identity
    }

    /// Sink_Capabilities.
    pub fn capabilities(&self, revision: SpecRevision) -> Objects {
        self.config.capabilities(revision)
    }

    /// EPR_Sink_Capabilities. None without EPR.
    pub fn epr_capabilities(&self) -> Option<EprBlock> {
        (!self.config.epr.is_empty()).then(|| self.config.epr_block())
    }

    /// Sink_Capabilities_Extended.
    pub fn capabilities_extended(&self) -> [u8; pd_message::status::SINK_CAPS_EXTENDED_LEN] {
        self.config.extended_block()
    }
}

/// Run the sink until its role in the connection ends, or the connection does.
pub async fn serve<'c, P: SinkPhy, D: Policy, S: SourceHalf<D>>(
    connection: Connection<'c, P>,
    policy: &mut D,
    source: &mut S,
    setup: Setup<'_>,
    start: Start,
) -> Result<(Connection<'c, P>, Handover), Error<P::Error>> {
    crate::engine::serve(connection, policy, source, setup, start).await
}
