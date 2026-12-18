//! The source as one half of a dual-role port. An interface for `pd-drp`, which
//! may change between releases.

use pd_message::SpecRevision;
use pd_message::message::Objects;
use pd_message::status::{ManufacturerInfo, SINK_CAPS_EXTENDED_LEN, SOURCE_CAPS_EXTENDED_LEN};
use pd_message::vdm::PortIdentity;
use pd_phy::SourcePhy;
use pd_protocol::{Connection, EprBlock, Handover, Mode, Start, SwapDecision};

use crate::power::{Advertisement, CableLimit, Terms};
use crate::{Config, Error, Offer, Policy, Supply};

/// The other half. The engine owns the policy `D` and lends it out.
pub trait SinkHalf<D> {
    const DUAL_ROLE: bool;

    /// The partner wants to become the source.
    fn accept_swap(&mut self, policy: &mut D) -> SwapDecision;

    /// This port announces Fast Role Swap: it can signal a loss of its power.
    fn fast_swap(&self) -> bool;

    /// Sink_Capabilities.
    fn capabilities(&self, revision: SpecRevision) -> Objects;

    /// EPR_Sink_Capabilities. None without EPR as a sink.
    fn epr_capabilities(&self) -> Option<EprBlock>;

    fn capabilities_extended(&self) -> [u8; SINK_CAPS_EXTENDED_LEN];
}

/// A port that never becomes a sink.
pub(crate) struct SourceOnly;

impl<D> SinkHalf<D> for SourceOnly {
    const DUAL_ROLE: bool = false;

    fn accept_swap(&mut self, _policy: &mut D) -> SwapDecision {
        SwapDecision::Reject
    }

    fn fast_swap(&self) -> bool {
        false
    }

    fn capabilities(&self, _revision: SpecRevision) -> Objects {
        Objects::default()
    }

    fn epr_capabilities(&self) -> Option<EprBlock> {
        None
    }

    fn capabilities_extended(&self) -> [u8; SINK_CAPS_EXTENDED_LEN] {
        [0; _]
    }
}

/// A checked description of the source.
#[derive(Clone, Copy)]
pub struct Setup {
    pub(crate) config: Config,
    /// The last offer from the policy that fits the port.
    pub(crate) offer: Offer,
    pub(crate) manufacturer: ManufacturerInfo,
    pub(crate) identity: Option<PortIdentity>,
}

impl Setup {
    pub fn new<P: SourcePhy, D: Policy>(
        policy: &mut D,
        config: Config,
        dual: bool,
    ) -> Option<Self> {
        crate::engine::check::<P, D>(policy, config, dual)
    }

    pub fn identity(&self) -> Option<PortIdentity> {
        self.identity
    }

    /// What the port could supply, not limited by a cable (§7.17).
    fn advertisement<D: Policy>(
        &mut self,
        policy: &mut D,
        mode: Mode,
        revision: SpecRevision,
        unchunked: bool,
    ) -> Advertisement {
        let offer = policy.offer();
        if self.config.permits(&offer) && !offer.no_power() {
            self.offer = offer;
        }
        let terms = Terms {
            mode,
            revision,
            cable: CableLimit::NONE,
            unchunked,
            avs: true,
            pps: true,
            epr_supplies: true,
        };
        Advertisement::new(&self.offer, &self.config, terms)
    }

    /// Source_Capabilities, while the port is a sink.
    pub fn capabilities<D: Policy>(
        &mut self,
        policy: &mut D,
        revision: SpecRevision,
        unchunked: bool,
    ) -> Objects {
        let caps = self.advertisement(policy, Mode::Spr, revision, unchunked);
        Objects::new(caps.words()).unwrap_or_default()
    }

    /// EPR_Source_Capabilities, while the port is a sink. None without EPR.
    pub fn epr_capabilities<D: Policy>(
        &mut self,
        policy: &mut D,
        unchunked: bool,
    ) -> Option<EprBlock> {
        self.config.epr.then(|| {
            self.advertisement(policy, Mode::Epr, SpecRevision::Rev3, unchunked)
                .block()
        })
    }

    /// Source_Capabilities_Extended.
    pub fn capabilities_extended(&self) -> [u8; SOURCE_CAPS_EXTENDED_LEN] {
        let (spr, epr) = self.config.pdp_ratings();
        self.config.extended.to_bytes(spr, epr)
    }

    /// Source_Info, while the port is a sink.
    pub fn info<D: Policy>(&mut self, policy: &mut D) -> Objects {
        let caps = self.advertisement(policy, Mode::Spr, SpecRevision::Rev3, false);
        let info = self
            .config
            .source_info(&self.offer, CableLimit::NONE, &caps);
        let words = [info.sido1, info.sido2.unwrap_or(0)];
        Objects::new(&words[..1 + usize::from(info.sido2.is_some())]).unwrap_or_default()
    }
}

/// Run the source until its role in the connection ends, or the connection does.
pub async fn serve<'c, P: SourcePhy, S: Supply, D: Policy, N: SinkHalf<D>>(
    connection: Connection<'c, P>,
    supply: &mut S,
    policy: &mut D,
    sink: &mut N,
    setup: Setup,
    start: Start,
) -> Result<(Connection<'c, P>, Handover), Error<P::Error, S::Error>> {
    crate::engine::serve(connection, supply, policy, sink, setup, start).await
}
