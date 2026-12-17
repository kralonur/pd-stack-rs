//! Request Data Objects (section 6.4.2.1, Tables 6.19 to 6.22).
//!
//! The four RDO layouts share bits 31..21; the low bits depend on the kind of
//! PDO being requested, which the RDO alone does not reveal. Builders are
//! therefore per kind, and decoding requires the referenced PDO.

use crate::bits::{flag, get, set, set_flag};
use crate::units::{Milliamps, Millivolts, Milliwatts};

/// 10 mA: Operating Current unit of Fixed and Variable RDOs (Table 6.19).
pub const FIXED_CURRENT_UNIT_MA: u32 = 10;
/// 250 mW: Operating Power unit of Battery RDOs (Table 6.20).
const BATTERY_POWER_UNIT_MW: u32 = 250;
/// 20 mV: Output Voltage unit of PPS RDOs (Table 6.21).
const PPS_VOLTAGE_UNIT_MV: u32 = 20;
/// 25 mV: Output Voltage unit of AVS RDOs (Table 6.22).
const AVS_VOLTAGE_UNIT_MV: u32 = 25;
/// 100 mV: vAvsStep; AVS RDO bits 10..9 Shall be 00b, so requests are in this step (Table 6.22).
pub const AVS_VOLTAGE_STEP_MV: u32 = 100;
/// 50 mA: Operating Current unit of PPS and AVS RDOs (Tables 6.21, 6.22).
pub const APDO_CURRENT_UNIT_MA: u32 = 50;

/// Object Position of a requested PDO, 1-based (section 6.4.2.1.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ObjectPosition(u8);

impl ObjectPosition {
    /// Highest SPR position, 0111b; a Request above it triggers Hard Reset (section 6.4.2.1.5).
    pub const MAX_SPR: u8 = 7;
    /// Highest EPR position, 1011b (section 6.4.2.1.5).
    pub const MAX_EPR: u8 = 11;

    /// Position for the PDO at `index` (0-based) in a capabilities list.
    pub const fn from_index(index: usize) -> Option<Self> {
        if index < Self::MAX_EPR as usize {
            Some(Self(index as u8 + 1))
        } else {
            None
        }
    }

    /// 1-based position.
    pub const fn get(self) -> u8 {
        self.0
    }

    /// 0-based index into the capabilities list.
    pub const fn index(self) -> usize {
        self.0 as usize - 1
    }

    /// True for EPR positions 8..=11, which only an EPR_Request may reference.
    pub const fn is_epr(self) -> bool {
        self.0 > Self::MAX_SPR
    }
}

/// Fields common to all RDO layouts (bits 26..22, Tables 6.19 to 6.22).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct RequestFlags {
    /// Capability Mismatch (bit 26, section 6.4.2.1.6).
    pub capability_mismatch: bool,
    /// USB Communications Capable (bit 25, section 6.4.2.1.7).
    pub usb_communications_capable: bool,
    /// No USB Suspend (bit 24, section 6.4.2.1.8).
    pub no_usb_suspend: bool,
    /// Unchunked Extended Messages Supported (bit 23, section 6.4.2.1.9).
    pub unchunked_extended_messages: bool,
    /// EPR Capable (bit 22, section 6.4.2.1.10).
    pub epr_capable: bool,
}

impl RequestFlags {
    const fn apply(self, raw: u32) -> u32 {
        let raw = set_flag(raw, 26, self.capability_mismatch);
        let raw = set_flag(raw, 25, self.usb_communications_capable);
        let raw = set_flag(raw, 24, self.no_usb_suspend);
        let raw = set_flag(raw, 23, self.unchunked_extended_messages);
        set_flag(raw, 22, self.epr_capable)
    }
}

/// Raw Request Data Object.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Rdo(pub u32);

impl Rdo {
    const fn base(position: ObjectPosition, flags: RequestFlags) -> u32 {
        flags.apply(set(0, 31, 28, position.0 as u32))
    }

    /// Fixed or Variable RDO (Table 6.19). The Deprecated Maximum Operating
    /// Current is set equal to Operating Current as required.
    pub const fn fixed(position: ObjectPosition, current: Milliamps, flags: RequestFlags) -> Self {
        let code = current.0 / FIXED_CURRENT_UNIT_MA;
        let raw = set(Self::base(position, flags), 19, 10, code);
        Self(set(raw, 9, 0, code))
    }

    /// Battery RDO (Table 6.20). Maximum Operating Power mirrors Operating Power.
    pub const fn battery(position: ObjectPosition, power: Milliwatts, flags: RequestFlags) -> Self {
        let code = power.0 / BATTERY_POWER_UNIT_MW;
        let raw = set(Self::base(position, flags), 19, 10, code);
        Self(set(raw, 9, 0, code))
    }

    /// PPS RDO (Table 6.21). `voltage` is truncated to 20 mV.
    pub const fn pps(
        position: ObjectPosition,
        voltage: Millivolts,
        current: Milliamps,
        flags: RequestFlags,
    ) -> Self {
        let raw = set(
            Self::base(position, flags),
            20,
            9,
            voltage.0 / PPS_VOLTAGE_UNIT_MV,
        );
        Self(set(raw, 6, 0, current.0 / APDO_CURRENT_UNIT_MA))
    }

    /// AVS RDO (Table 6.22). `voltage` is truncated to the 100 mV vAvsStep so bits 10..9 stay 00b.
    pub const fn avs(
        position: ObjectPosition,
        voltage: Millivolts,
        current: Milliamps,
        flags: RequestFlags,
    ) -> Self {
        let stepped = voltage.0 / AVS_VOLTAGE_STEP_MV * AVS_VOLTAGE_STEP_MV;
        let raw = set(
            Self::base(position, flags),
            20,
            9,
            stepped / AVS_VOLTAGE_UNIT_MV,
        );
        Self(set(raw, 6, 0, current.0 / APDO_CURRENT_UNIT_MA))
    }

    /// Object Position (bits 31..28); `None` outside positions 1 through 11.
    pub const fn position(self) -> Option<ObjectPosition> {
        match get(self.0, 31, 28) {
            n if n > 0 && n <= ObjectPosition::MAX_EPR as u32 => Some(ObjectPosition(n as u8)),
            _ => None,
        }
    }

    /// Common flags (bits 26..22).
    pub const fn flags(self) -> RequestFlags {
        RequestFlags {
            capability_mismatch: flag(self.0, 26),
            usb_communications_capable: flag(self.0, 25),
            no_usb_suspend: flag(self.0, 24),
            unchunked_extended_messages: flag(self.0, 23),
            epr_capable: flag(self.0, 22),
        }
    }

    /// Operating Current of a Fixed or Variable RDO (bits 19..10).
    pub const fn fixed_current(self) -> Milliamps {
        Milliamps(get(self.0, 19, 10) * FIXED_CURRENT_UNIT_MA)
    }

    /// Operating Power of a Battery RDO (bits 19..10).
    pub const fn battery_power(self) -> Milliwatts {
        Milliwatts(get(self.0, 19, 10) * BATTERY_POWER_UNIT_MW)
    }

    /// Output Voltage of a PPS RDO (bits 20..9).
    pub const fn pps_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 20, 9) * PPS_VOLTAGE_UNIT_MV)
    }

    /// Output Voltage of an AVS RDO (bits 20..9).
    pub const fn avs_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 20, 9) * AVS_VOLTAGE_UNIT_MV)
    }

    /// Operating Current of a PPS or AVS RDO (bits 6..0).
    pub const fn apdo_current(self) -> Milliamps {
        Milliamps(get(self.0, 6, 0) * APDO_CURRENT_UNIT_MA)
    }
}

impl From<Rdo> for u32 {
    fn from(rdo: Rdo) -> u32 {
        rdo.0
    }
}
