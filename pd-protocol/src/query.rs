//! Questions a port may ask its partner or cable, and their answers.

use pd_message::OBJECT_LEN;
use pd_message::country::{CountryCode, CountryCodes, CountryInfo};
use pd_message::message::Objects;
use pd_message::rdo::ObjectPosition;
use pd_message::status::{
    BatteryCapabilities, BatteryRef, BatteryStatus, CableStatus, ManufacturerInfo, PartnerSinkCaps,
    PpsStatus, Revision, SourceCapsExtended, SourceInfo, Status,
};
use pd_message::vdm::{CableIdentity, Identity, Modes, SvidPage};

/// SPR and EPR together, including the zero-filled SPR slots (§6.5.18).
pub const MAX_PDOS: usize = ObjectPosition::MAX_EPR as usize;

/// The data block of EPR_Source_Capabilities or EPR_Sink_Capabilities, and its
/// length.
pub type EprBlock = ([u8; MAX_PDOS * OBJECT_LEN], usize);

/// Standard or Extended Power Range operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Spr,
    Epr,
}

/// Discovery SVDMs only address SOP and SOP′, never SOP″ (§8.7.1.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiscoveryTarget {
    Partner,
    Cable,
}

/// Active cable status destinations (Table 6.61).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CablePlug {
    Near,
    Far,
}

/// Why a plug did not synchronize its protocol counters (§7.1.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableSyncError {
    NoGoodCrc,
    NoAccept,
    InvalidResponse,
}

/// A mode query is tied to the responder and discovery pass that advertised
/// this SVID. Never carry IDs across attachments or between ports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DiscoveredSvid {
    pub(crate) target: DiscoveryTarget,
    pub(crate) generation: u32,
    pub(crate) id: u16,
}

impl DiscoveredSvid {
    pub fn target(self) -> DiscoveryTarget {
        self.target
    }

    pub fn id(self) -> u16 {
        self.id
    }
}

/// One page in wire order. Retain only IDs of interest; a plug may repeat
/// its last full page if it missed GoodCRC (§8.6.2.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Svids {
    pub(crate) target: DiscoveryTarget,
    pub(crate) generation: u32,
    pub(crate) page: SvidPage,
}

impl Svids {
    pub fn target(self) -> DiscoveryTarget {
        self.target
    }

    /// Original ACK, including the Structured VDM header.
    pub fn objects(&self) -> &[u32] {
        self.page.objects()
    }

    pub fn iter(&self) -> impl Iterator<Item = DiscoveredSvid> {
        self.page.ids().map(move |id| DiscoveredSvid {
            target: self.target,
            generation: self.generation,
            id,
        })
    }

    /// Request another page before discovering modes.
    pub fn more(self) -> bool {
        self.page.more()
    }
}

/// An optional question. Asking never changes the contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Query {
    /// Sink PDOs for SPR. Also available in PD 2.0; the rest needs PD 3.x.
    SinkCapabilities,
    /// Sink PDOs for EPR. Only an EPR-capable port can ask.
    EprSinkCapabilities,
    /// What a dual-role partner could supply. For a source; a sink negotiates.
    SourceCapabilities,
    /// The same for EPR.
    EprSourceCapabilities,
    SinkCapabilitiesExtended,
    SourceCapabilitiesExtended,
    SourceInfo,
    Revision,
    Status,
    PpsStatus,
    ManufacturerInfo,
    CountryCodes,
    CountryInfo(CountryCode),
    /// The manufacturer of a battery behind the partner, not of the port.
    BatteryManufacturerInfo(BatteryRef),
    BatteryCapabilities(BatteryRef),
    BatteryStatus(BatteryRef),
    /// Identify the port partner (SOP), not the cable.
    Identity,
    /// Identify the cable (SOP′). Requires VCONN ownership. If this port is the
    /// UFP and has taken VCONN by swap, a cable that stays silent, such as one
    /// without electronics, costs a Hard Reset (§9.2.26.2.4). So do not ask
    /// without need.
    CableIdentity,
    /// One page after a modal identity. Repeat while [`Svids::more`].
    Svids(DiscoveryTarget),
    /// Inspect, but do not enter, the modes for an advertised SVID.
    Modes(DiscoveredSvid),
    /// On SOP′, after discovering a PD 3.x cable.
    CableManufacturerInfo,
    /// The specification revision of an active cable on SOP′ (§7.25).
    CableRevision,
    /// On SOP′ or SOP″, after discovering a PD 3.x active cable.
    CableStatus(CablePlug),
}

/// The answer to a [`Query`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// Use [`pd_message::pdo::SinkFixed::first`] for flags and
    /// [`pd_message::pdo::SinkPdo::list`] for all supplies.
    SinkCapabilities(Objects),
    /// Zero-padded to preserve object positions. Inspect with
    /// [`pd_message::pdo::SinkPdo::list`].
    EprSinkCapabilities([u32; MAX_PDOS]),
    /// For information only, without the limits of the cable (§7.17). Inspect
    /// with [`pd_message::pdo::SourcePdo::list`].
    SourceCapabilities(Objects),
    /// The same for EPR, zero-padded to preserve object positions.
    EprSourceCapabilities([u32; MAX_PDOS]),
    SinkCapabilitiesExtended(PartnerSinkCaps),
    SourceCapabilitiesExtended(SourceCapsExtended),
    SourceInfo(SourceInfo),
    Revision(Revision),
    /// Older 3.x ports may omit the Power fields.
    Status(Status),
    PpsStatus(PpsStatus),
    ManufacturerInfo(ManufacturerInfo),
    CountryCodes(CountryCodes),
    /// For the requested code, including the "Unsupported Code" sentinel.
    CountryInfo(CountryInfo),
    BatteryManufacturerInfo(BatteryRef, ManufacturerInfo),
    BatteryCapabilities(BatteryRef, BatteryCapabilities),
    BatteryStatus(BatteryRef, BatteryStatus),
    /// Inspect [`Identity::ufp_vdo`] and [`Identity::dfp_vdo`] independently.
    Identity(Identity),
    IdentityNak,
    IdentityBusy,
    /// Physical details and active electronics are version-dependent.
    CableIdentity(CableIdentity),
    Svids(Svids),
    Modes(DiscoveredSvid, Modes),
    /// NAK during SVID or mode discovery.
    DiscoveryNak(DiscoveryTarget),
    /// BUSY during SVID or mode discovery.
    DiscoveryBusy(DiscoveryTarget),
    CableManufacturerInfo(ManufacturerInfo),
    CableRevision(Revision),
    CableStatus(CablePlug, CableStatus),
}
