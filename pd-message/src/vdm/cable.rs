//! SOP′ cable identity and version-specific attributes (§6.4.12.3).

use super::{Identity, SvdmVersion, cable_product};
use crate::SpecRevision;
use crate::bits::{flag, get};
use crate::message::Objects;
use crate::units::{Milliamps, Millivolts};

/// SOP′ product type and supported status destinations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableKind {
    Passive,
    Active {
        /// None if the VDO layout is unknown. Only Some(true) permits SOP″.
        second_controller: Option<bool>,
    },
    Vpd,
}

/// SOP′ identity with the negotiated PD revision and version-specific VDO
/// layout. Cable ratings are informational, never permission to raise VBUS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CableIdentity {
    identity: Identity,
    kind: CableKind,
    layout: Layout,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Layout {
    Pd2,
    Svdm10,
    Passive10,
    Active10,
    Active11Or12,
    Active13,
    Unknown,
}

impl CableIdentity {
    /// Tables 6.45–6.52, and PD 2.0 Tables 6-28/29. A known two-VDO
    /// layout must be complete before B3 can authorize SOP″ traffic.
    pub fn from_ack(objects: Objects, revision: SpecRevision) -> Option<Self> {
        use cable_product::{ACTIVE, PASSIVE, VPD};
        let identity = Identity::from_ack(objects)?;
        let (&first, rest) = identity.product_vdos().split_first()?;
        let product = identity.header().ufp_product_type();
        let version = identity.version();
        let layout = match (revision, version, product, get(first, 23, 21)) {
            (SpecRevision::Rev2, SvdmVersion::V1_0, PASSIVE | ACTIVE, _) => Layout::Pd2,
            (SpecRevision::Rev2, ..) => return None,
            (_, SvdmVersion::V1_0, PASSIVE | ACTIVE, _) => Layout::Svdm10,
            (_, _, PASSIVE, 0) => Layout::Passive10,
            (_, SvdmVersion::V2_0, ACTIVE, 0) => Layout::Active10,
            (_, SvdmVersion::V2_0, ACTIVE, 1 | 2) => Layout::Active11Or12,
            (_, _, ACTIVE, 3) => Layout::Active13,
            _ => Layout::Unknown,
        };
        if matches!(layout, Layout::Active11Or12 | Layout::Active13) && rest.is_empty() {
            return None;
        }
        let kind = match product {
            PASSIVE => CableKind::Passive,
            ACTIVE => CableKind::Active {
                second_controller: (layout != Layout::Unknown).then(|| flag(first, 3)),
            },
            VPD => CableKind::Vpd,
            _ => return None,
        };
        Some(Self {
            identity,
            kind,
            layout,
        })
    }

    pub fn identity(&self) -> &Identity {
        &self.identity
    }

    pub fn kind(&self) -> CableKind {
        self.kind
    }

    pub fn revision(&self) -> SpecRevision {
        if self.layout == Layout::Pd2 {
            SpecRevision::Rev2
        } else {
            SpecRevision::Rev3
        }
    }

    fn vdo(&self) -> u32 {
        self.identity.product_vdos()[0]
    }

    /// Raw cable VDO version (B23…21) for SVDM 2.x passive/active cables.
    /// Unknown codes are preserved; these bits mean something else in 1.0.
    pub fn vdo_version(&self) -> Option<u8> {
        (self.kind != CableKind::Vpd && self.identity.version() != SvdmVersion::V1_0)
            .then(|| get(self.vdo(), 23, 21) as u8)
    }

    /// B17 was a connector or reserved bit in legacy layouts.
    pub fn epr_capable(&self) -> Option<bool> {
        matches!(self.layout, Layout::Passive10 | Layout::Active13).then(|| flag(self.vdo(), 17))
    }

    /// Maximum fixed voltage. SVDM 1.0 defaults to 20 V; modern B10…9
    /// selects 50 V only for 11b. PD 2.0 does not encode a voltage here.
    pub fn max_vbus(&self) -> Option<Millivolts> {
        match self.layout {
            Layout::Unknown | Layout::Pd2 => None,
            Layout::Svdm10 => Some(Millivolts(20_000)),
            _ if get(self.vdo(), 10, 9) == 3 => Some(Millivolts(50_000)),
            _ => Some(Millivolts(20_000)),
        }
    }

    /// Passive invalid current codes default to 3 A only in Tables 6.45–46.
    pub fn current_assumed(&self) -> bool {
        self.kind == CableKind::Passive
            && matches!(self.layout, Layout::Passive10 | Layout::Svdm10)
            && matches!(get(self.vdo(), 6, 5), 0 | 3)
    }

    /// B6…5: 3 A or 5 A. Ignore on active cables without VBUS through
    /// (B4), and on layouts that do not define these bits (Table 6.51).
    pub fn max_current(&self) -> Option<Milliamps> {
        if matches!(self.layout, Layout::Unknown | Layout::Active11Or12)
            || matches!(self.kind, CableKind::Active { .. }) && !flag(self.vdo(), 4)
        {
            return None;
        }
        match get(self.vdo(), 6, 5) {
            1 => Some(Milliamps(3_000)),
            2 => Some(Milliamps(5_000)),
            _ if self.current_assumed() => Some(Milliamps(3_000)),
            _ => None,
        }
    }

    /// B2…0, interpreted according to the cable's data and VDO versions.
    pub fn speed_code(&self) -> Option<u8> {
        (self.layout != Layout::Unknown).then(|| get(self.vdo(), 2, 0) as u8)
    }
}

/// Physical attributes shared by known active and passive cable layouts
/// (Tables 6.45–6.51 and PD 2.0 Tables 6-28/29).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CableDetails {
    pub hardware_version: u8,
    pub firmware_version: u8,
    /// Opposite end: 0 Type-A, 1 Type-B, 2 Type-C, 3 captive.
    pub plug_code: u8,
    /// B17 on legacy cables only; not the EPR capability bit.
    pub receptacle: Option<bool>,
    /// Signal delay encoding. Code 8 has different meanings on active
    /// and passive cables; this is not a measured length.
    pub latency_code: u8,
    /// Passive: 0/1 VCONN optional/required. Active: 2/3 one/both ends active.
    pub termination_code: u8,
    /// B4 is reserved on PD 3.x passive cables.
    pub vbus_through: Option<bool>,
    /// SSTX1, SSTX2, SSRX1, SSRX2 (B3…0), PD 2.0 active cables only.
    pub configurable_directions: Option<u8>,
}

/// Sideband connections (Table 6.47, B8…7).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sbu {
    Unsupported,
    Passive,
    Active,
}

/// Characteristics introduced with Active Cable VDO 2 v1.3 (Table 6.48).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CableTechnology {
    pub optical: bool,
    pub retimer: bool,
    pub optically_isolated: bool,
    pub usb4: bool,
    pub asymmetric_usb4: bool,
}

/// Two-VDO active cable identity (Tables 6.47–48, 6.51–52).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActiveCable {
    pub sbu: Sbu,
    pub max_operating_temp_c: u8,
    pub shutdown_temp_c: u8,
    /// U3/CLd power, B14…12. Invalid code 7 defaults to 0 (>10 mW).
    pub idle_power_code: u8,
    pub u3_via_u3s: bool,
    /// None without USB2; zero means supported with no hub hops consumed.
    pub usb2_hub_hops: Option<u8>,
    /// None without USB3.
    pub usb3_lanes: Option<u8>,
    /// False for Gen1; absent for an invalid legacy signaling code.
    pub gen2_or_higher: Option<bool>,
    /// Absent when these bits are reserved or have a legacy meaning.
    pub technology: Option<CableTechnology>,
}

impl CableIdentity {
    /// Unknown layouts and VPDs are not decoded as cables.
    pub fn details(&self) -> Option<CableDetails> {
        if self.layout == Layout::Unknown {
            return None;
        }
        let word = self.vdo();
        let active = matches!(self.kind, CableKind::Active { .. });
        let pd2 = self.layout == Layout::Pd2;
        Some(CableDetails {
            hardware_version: get(word, 31, 28) as u8,
            firmware_version: get(word, 27, 24) as u8,
            plug_code: get(word, 19, 18) as u8,
            receptacle: (self.layout == Layout::Svdm10 || pd2 && !active).then(|| flag(word, 17)),
            latency_code: get(word, 16, 13) as u8,
            termination_code: get(word, 12, 11) as u8,
            vbus_through: (active || pd2).then(|| flag(word, 4)),
            configurable_directions: (pd2 && active).then(|| get(word, 10, 7) as u8),
        })
    }

    /// Decode both VDOs only when their negotiated layout defines them.
    /// An extra word on a single-VDO cable is not a capabilities claim.
    pub fn active_cable(&self) -> Option<ActiveCable> {
        let modern = match self.layout {
            Layout::Active13 => true,
            Layout::Active11Or12 => false,
            _ => return None,
        };
        let first = self.vdo();
        let second = self.identity.product_vdos()[1];
        let power = get(second, 14, 12) as u8;
        Some(ActiveCable {
            sbu: if flag(first, 8) {
                Sbu::Unsupported
            } else if flag(first, 7) {
                Sbu::Active
            } else {
                Sbu::Passive
            },
            max_operating_temp_c: get(second, 31, 24) as u8,
            shutdown_temp_c: get(second, 23, 16) as u8,
            idle_power_code: if power == 7 { 0 } else { power },
            u3_via_u3s: flag(second, 11),
            usb2_hub_hops: (!flag(second, 5)).then(|| get(second, 7, 6) as u8),
            usb3_lanes: (!flag(second, 4)).then(|| 1 + u8::from(flag(second, 3))),
            // Table 6.52 uses both low bits for signaling. In Table 6.48
            // only B0 is the generation, and B1 advertises asymmetric USB4.
            gen2_or_higher: (modern || !flag(second, 1)).then(|| flag(second, 0)),
            technology: modern.then(|| CableTechnology {
                optical: flag(second, 10),
                retimer: flag(second, 9),
                optically_isolated: flag(second, 2),
                usb4: !flag(second, 8),
                asymmetric_usb4: !flag(second, 8) && flag(second, 1),
            }),
        })
    }
}
