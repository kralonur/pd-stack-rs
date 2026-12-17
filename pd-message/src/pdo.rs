//! Power Data Objects (section 6.4.1.3, Tables 6.6 to 6.17).
//!
//! Source and Sink PDOs share a PDO Type encoding but differ in field meaning,
//! so they decode into separate enums. Every view is a `u32` newtype: unknown
//! and reserved bits are preserved, and range checks are explicit `is_valid`
//! calls rather than decode failures, matching the spec's "receiver Should
//! consider this Power Data Object as Invalid" wording.

use crate::bits::{flag, get, set, set_flag};
use crate::rdo::ObjectPosition;
use crate::units::{Milliamps, Millivolts, Milliwatts};

/// 50 mV: voltage unit of Fixed, Battery and Variable PDOs (Tables 6.8 to 6.12).
const PDO_VOLTAGE_UNIT_MV: u32 = 50;
/// 10 mA: current unit of Fixed and Variable PDOs and SPR AVS APDOs (Tables 6.8 to 6.12, 6.15).
const PDO_CURRENT_UNIT_MA: u32 = 10;
/// 250 mW: power unit of Battery PDOs (Table 6.11).
const BATTERY_POWER_UNIT_MW: u32 = 250;
/// 100 mV: voltage unit of PPS and AVS APDOs (Tables 6.13 to 6.17).
const APDO_VOLTAGE_UNIT_MV: u32 = 100;
/// 50 mA: current unit of PPS APDOs (Tables 6.13, 6.14).
const PPS_CURRENT_UNIT_MA: u32 = 50;
/// 1 W: power unit of EPR AVS APDOs (Tables 6.16, 6.17).
const EPR_AVS_POWER_UNIT_MW: u32 = 1000;

/// Highest Fixed/Variable current code: 500 x 10 mA = 5 A (Tables 6.8 to 6.12).
const MAX_CURRENT_10MA: u32 = 500;
/// Highest Battery power code: 400 x 250 mW = 100 W (Table 6.11).
const MAX_BATTERY_POWER_250MW: u32 = 400;
/// Highest PPS current code: 100 x 50 mA = 5 A (Tables 6.13, 6.14).
const MAX_PPS_CURRENT_50MA: u32 = 100;
/// Highest EPR AVS power code: 240 x 1 W (Tables 6.16, 6.17).
const MAX_EPR_AVS_POWER_W: u32 = 240;
/// vSafe5V Fixed PDO voltage code: 100 x 50 mV (Tables 6.8, 6.9).
const VSAFE5V_50MV: u32 = 100;

/// PDO Type field, bits 31..30 (Table 6.6).
const TYPE_FIXED: u32 = 0b00;
const TYPE_BATTERY: u32 = 0b01;
const TYPE_VARIABLE: u32 = 0b10;
const TYPE_AUGMENTED: u32 = 0b11;
/// APDO Type field, bits 29..28 (Table 6.7).
const APDO_PPS: u32 = 0b00;
const APDO_EPR_AVS: u32 = 0b01;
const APDO_SPR_AVS: u32 = 0b10;

const fn pdo_type(raw: u32) -> u32 {
    get(raw, 31, 30)
}

const fn apdo_type(raw: u32) -> u32 {
    get(raw, 29, 28)
}

macro_rules! raw_object {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub struct $name(pub u32);

        impl From<$name> for u32 {
            fn from(value: $name) -> u32 {
                value.0
            }
        }
    };
}

/// Peak Current field of Source Fixed PDOs and AVS APDOs (Table 6.18).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PeakCurrent {
    /// 00b - Peak equals IoC, or see Source_Capabilities_Extended.
    Ioc,
    /// 01b - Up to 150% IoC overload profile.
    Overload1,
    /// 10b - Up to 200% IoC overload profile, 150% for 2 ms.
    Overload2,
    /// 11b - Up to 200% IoC overload profile, 175% for 2 ms.
    Overload3,
}

impl PeakCurrent {
    const fn from_bits(bits: u32) -> Self {
        match bits & 0b11 {
            0b00 => Self::Ioc,
            0b01 => Self::Overload1,
            0b10 => Self::Overload2,
            _ => Self::Overload3,
        }
    }

    const fn bits(self) -> u32 {
        match self {
            Self::Ioc => 0b00,
            Self::Overload1 => 0b01,
            Self::Overload2 => 0b10,
            Self::Overload3 => 0b11,
        }
    }
}

/// Fast Role Swap required USB Type-C Current (Table 6.9, bits 24..23).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FrsCurrent {
    /// 00b - Fast Role Swap not supported.
    NotSupported,
    /// 01b - Default USB Port.
    Default,
    /// 10b - 1.5 A at 5 V.
    Current1A5,
    /// 11b - 3.0 A at 5 V.
    Current3A0,
}

raw_object! {
    /// Source Fixed Supply PDO (Tables 6.8 and 6.10). The Device Flags in bits
    /// 29..22 are only meaningful in object position 1 (vSafe5V).
    SourceFixed
}

impl SourceFixed {
    /// Builds a Fixed PDO with no flags set.
    pub const fn new(voltage: Millivolts, max_current: Milliamps) -> Self {
        let raw = set(0, 19, 10, voltage.0 / PDO_VOLTAGE_UNIT_MV);
        Self(set(raw, 9, 0, max_current.0 / PDO_CURRENT_UNIT_MA))
    }
    /// Dual-Role Power (bit 29, position 1 only).
    pub const fn dual_role_power(self) -> bool {
        flag(self.0, 29)
    }
    /// Sets Dual-Role Power (bit 29, position 1 only).
    pub const fn with_dual_role_power(self, value: bool) -> Self {
        Self(set_flag(self.0, 29, value))
    }
    /// USB Suspend Supported (bit 28, position 1 only).
    pub const fn usb_suspend_supported(self) -> bool {
        flag(self.0, 28)
    }
    /// Sets USB Suspend Supported (bit 28, position 1 only).
    pub const fn with_usb_suspend_supported(self, value: bool) -> Self {
        Self(set_flag(self.0, 28, value))
    }
    /// Unconstrained Power (bit 27, position 1 only).
    pub const fn unconstrained_power(self) -> bool {
        flag(self.0, 27)
    }
    /// Sets Unconstrained Power (bit 27, position 1 only).
    pub const fn with_unconstrained_power(self, value: bool) -> Self {
        Self(set_flag(self.0, 27, value))
    }
    /// USB Communications Capable (bit 26, position 1 only).
    pub const fn usb_communications_capable(self) -> bool {
        flag(self.0, 26)
    }
    /// Sets USB Communications Capable (bit 26, position 1 only).
    pub const fn with_usb_communications_capable(self, value: bool) -> Self {
        Self(set_flag(self.0, 26, value))
    }
    /// Dual-Role Data (bit 25, position 1 only).
    pub const fn dual_role_data(self) -> bool {
        flag(self.0, 25)
    }
    /// Sets Dual-Role Data (bit 25, position 1 only).
    pub const fn with_dual_role_data(self, value: bool) -> Self {
        Self(set_flag(self.0, 25, value))
    }
    /// Unchunked Extended Messages Supported (bit 24, position 1 only).
    pub const fn unchunked_extended_messages(self) -> bool {
        flag(self.0, 24)
    }
    /// Sets Unchunked Extended Messages Supported (bit 24, position 1 only).
    pub const fn with_unchunked_extended_messages(self, value: bool) -> Self {
        Self(set_flag(self.0, 24, value))
    }
    /// EPR Capable (bit 23, position 1 only).
    pub const fn epr_capable(self) -> bool {
        flag(self.0, 23)
    }
    /// Sets EPR Capable (bit 23, position 1 only).
    pub const fn with_epr_capable(self, value: bool) -> Self {
        Self(set_flag(self.0, 23, value))
    }
    /// Peak Current (bits 21..20).
    pub const fn peak_current(self) -> PeakCurrent {
        PeakCurrent::from_bits(get(self.0, 21, 20))
    }
    /// Sets Peak Current (bits 21..20).
    pub const fn with_peak_current(self, value: PeakCurrent) -> Self {
        Self(set(self.0, 21, 20, value.bits()))
    }
    /// Voltage (bits 19..10).
    pub const fn voltage(self) -> Millivolts {
        Millivolts(get(self.0, 19, 10) * PDO_VOLTAGE_UNIT_MV)
    }
    /// Maximum Current (bits 9..0).
    pub const fn max_current(self) -> Milliamps {
        Milliamps(get(self.0, 9, 0) * PDO_CURRENT_UNIT_MA)
    }
    /// True when this is the vSafe5V PDO that carries the Device Flags.
    pub const fn is_vsafe5v(self) -> bool {
        get(self.0, 19, 10) == VSAFE5V_50MV
    }
    /// Range check of Maximum Current (Tables 6.8, 6.10).
    pub const fn is_valid(self) -> bool {
        get(self.0, 9, 0) <= MAX_CURRENT_10MA
    }
}

raw_object! {
    /// Sink Fixed Supply PDO (Tables 6.9 and 6.10). The flags in bits 29..23
    /// are only meaningful in object position 1 (vSafe5V).
    SinkFixed
}

impl SinkFixed {
    /// Only the first PDO at vSafe5V carries the sink device flags
    /// (Table 6.9). Never search later positions for a replacement.
    pub fn first(words: &[u32]) -> Option<Self> {
        let &word = words.first()?;
        (pdo_type(word) == TYPE_FIXED && get(word, 19, 10) == VSAFE5V_50MV).then_some(Self(word))
    }

    /// Builds a Fixed PDO with no flags set.
    pub const fn new(voltage: Millivolts, operational_current: Milliamps) -> Self {
        let raw = set(0, 19, 10, voltage.0 / PDO_VOLTAGE_UNIT_MV);
        Self(set(raw, 9, 0, operational_current.0 / PDO_CURRENT_UNIT_MA))
    }
    /// Dual-Role Power (bit 29).
    pub const fn dual_role_power(self) -> bool {
        flag(self.0, 29)
    }
    /// Sets Dual-Role Power (bit 29).
    pub const fn with_dual_role_power(self, value: bool) -> Self {
        Self(set_flag(self.0, 29, value))
    }
    /// Higher Capability (bit 28).
    pub const fn higher_capability(self) -> bool {
        flag(self.0, 28)
    }
    /// Sets Higher Capability (bit 28).
    pub const fn with_higher_capability(self, value: bool) -> Self {
        Self(set_flag(self.0, 28, value))
    }
    /// Unconstrained Power (bit 27).
    pub const fn unconstrained_power(self) -> bool {
        flag(self.0, 27)
    }
    /// Sets Unconstrained Power (bit 27).
    pub const fn with_unconstrained_power(self, value: bool) -> Self {
        Self(set_flag(self.0, 27, value))
    }
    /// USB Communications Capable (bit 26).
    pub const fn usb_communications_capable(self) -> bool {
        flag(self.0, 26)
    }
    /// Sets USB Communications Capable (bit 26).
    pub const fn with_usb_communications_capable(self, value: bool) -> Self {
        Self(set_flag(self.0, 26, value))
    }
    /// Dual-Role Data (bit 25).
    pub const fn dual_role_data(self) -> bool {
        flag(self.0, 25)
    }
    /// Sets Dual-Role Data (bit 25).
    pub const fn with_dual_role_data(self, value: bool) -> Self {
        Self(set_flag(self.0, 25, value))
    }
    /// Fast Role Swap required USB Type-C Current (bits 24..23).
    pub const fn frs_current(self) -> FrsCurrent {
        match get(self.0, 24, 23) {
            0b00 => FrsCurrent::NotSupported,
            0b01 => FrsCurrent::Default,
            0b10 => FrsCurrent::Current1A5,
            _ => FrsCurrent::Current3A0,
        }
    }
    /// Sets the Fast Role Swap required USB Type-C Current (bits 24..23).
    pub const fn with_frs_current(self, current: FrsCurrent) -> Self {
        let bits = match current {
            FrsCurrent::NotSupported => 0b00,
            FrsCurrent::Default => 0b01,
            FrsCurrent::Current1A5 => 0b10,
            FrsCurrent::Current3A0 => 0b11,
        };
        Self(set(self.0, 24, 23, bits))
    }
    /// Voltage (bits 19..10).
    pub const fn voltage(self) -> Millivolts {
        Millivolts(get(self.0, 19, 10) * PDO_VOLTAGE_UNIT_MV)
    }
    /// Operational Current (bits 9..0).
    pub const fn operational_current(self) -> Milliamps {
        Milliamps(get(self.0, 9, 0) * PDO_CURRENT_UNIT_MA)
    }
    /// Range check of Operational Current (Tables 6.9, 6.10).
    pub const fn is_valid(self) -> bool {
        get(self.0, 9, 0) <= MAX_CURRENT_10MA
    }
}

raw_object! {
    /// Battery Supply PDO, Source or Sink (Table 6.11).
    Battery
}

impl Battery {
    /// Builds a Battery PDO.
    pub const fn new(min: Millivolts, max: Millivolts, power: Milliwatts) -> Self {
        let raw = set(TYPE_BATTERY << 30, 29, 20, max.0 / PDO_VOLTAGE_UNIT_MV);
        let raw = set(raw, 19, 10, min.0 / PDO_VOLTAGE_UNIT_MV);
        Self(set(raw, 9, 0, power.0 / BATTERY_POWER_UNIT_MW))
    }
    /// Maximum Voltage (bits 29..20).
    pub const fn max_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 29, 20) * PDO_VOLTAGE_UNIT_MV)
    }
    /// Minimum Voltage (bits 19..10).
    pub const fn min_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 19, 10) * PDO_VOLTAGE_UNIT_MV)
    }
    /// Maximum Power (bits 9..0).
    pub const fn max_power(self) -> Milliwatts {
        Milliwatts(get(self.0, 9, 0) * BATTERY_POWER_UNIT_MW)
    }
    /// Range check of Maximum Power (Table 6.11).
    pub const fn is_valid(self) -> bool {
        get(self.0, 9, 0) <= MAX_BATTERY_POWER_250MW
    }
}

raw_object! {
    /// Variable (non-Battery) Supply PDO, Source or Sink (Table 6.12).
    Variable
}

impl Variable {
    /// Builds a Variable PDO.
    pub const fn new(min: Millivolts, max: Millivolts, current: Milliamps) -> Self {
        let raw = set(TYPE_VARIABLE << 30, 29, 20, max.0 / PDO_VOLTAGE_UNIT_MV);
        let raw = set(raw, 19, 10, min.0 / PDO_VOLTAGE_UNIT_MV);
        Self(set(raw, 9, 0, current.0 / PDO_CURRENT_UNIT_MA))
    }
    /// Maximum Voltage (bits 29..20).
    pub const fn max_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 29, 20) * PDO_VOLTAGE_UNIT_MV)
    }
    /// Minimum Voltage (bits 19..10).
    pub const fn min_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 19, 10) * PDO_VOLTAGE_UNIT_MV)
    }
    /// Maximum Current (bits 9..0).
    pub const fn max_current(self) -> Milliamps {
        Milliamps(get(self.0, 9, 0) * PDO_CURRENT_UNIT_MA)
    }
    /// Range check of Maximum Current (Table 6.12).
    pub const fn is_valid(self) -> bool {
        get(self.0, 9, 0) <= MAX_CURRENT_10MA
    }
}

raw_object! {
    /// SPR Programmable Power Supply APDO, Source (Table 6.13) or Sink (Table 6.14).
    Pps
}

impl Pps {
    /// Builds a PPS APDO.
    pub const fn new(min: Millivolts, max: Millivolts, current: Milliamps) -> Self {
        let raw = set(
            (TYPE_AUGMENTED << 30) | (APDO_PPS << 28),
            24,
            17,
            max.0 / APDO_VOLTAGE_UNIT_MV,
        );
        let raw = set(raw, 15, 8, min.0 / APDO_VOLTAGE_UNIT_MV);
        Self(set(raw, 6, 0, current.0 / PPS_CURRENT_UNIT_MA))
    }
    /// PPS Power Limited (bit 27, Source only).
    pub const fn power_limited(self) -> bool {
        flag(self.0, 27)
    }
    /// Sets PPS Power Limited (bit 27, Source only).
    pub const fn with_power_limited(self, value: bool) -> Self {
        Self(set_flag(self.0, 27, value))
    }
    /// Maximum Voltage (bits 24..17).
    pub const fn max_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 24, 17) * APDO_VOLTAGE_UNIT_MV)
    }
    /// Minimum Voltage (bits 15..8).
    pub const fn min_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 15, 8) * APDO_VOLTAGE_UNIT_MV)
    }
    /// Maximum Current (bits 6..0).
    pub const fn max_current(self) -> Milliamps {
        Milliamps(get(self.0, 6, 0) * PPS_CURRENT_UNIT_MA)
    }
    /// Range check of Maximum Current (Tables 6.13, 6.14).
    pub const fn is_valid(self) -> bool {
        get(self.0, 6, 0) <= MAX_PPS_CURRENT_50MA
    }
}

raw_object! {
    /// SPR Adjustable Voltage Supply Source APDO (Table 6.15): 9 V up to 15 V or 20 V.
    SprAvs
}

impl SprAvs {
    /// Builds an SPR AVS APDO. Pass 0 mA above 15 V to stop at 15 V.
    pub const fn new(max_current_15v: Milliamps, max_current_20v: Milliamps) -> Self {
        let raw = set(
            (TYPE_AUGMENTED << 30) | (APDO_SPR_AVS << 28),
            19,
            10,
            max_current_15v.0 / PDO_CURRENT_UNIT_MA,
        );
        Self(set(raw, 9, 0, max_current_20v.0 / PDO_CURRENT_UNIT_MA))
    }
    /// Sets Peak Current (bits 27..26).
    pub const fn with_peak_current(self, value: PeakCurrent) -> Self {
        Self(set(self.0, 27, 26, value.bits()))
    }
    /// Peak Current (bits 27..26).
    pub const fn peak_current(self) -> PeakCurrent {
        PeakCurrent::from_bits(get(self.0, 27, 26))
    }
    /// Maximum Current for 9 V to 15 V (bits 19..10).
    pub const fn max_current_15v(self) -> Milliamps {
        Milliamps(get(self.0, 19, 10) * PDO_CURRENT_UNIT_MA)
    }
    /// Maximum Current for 15 V to 20 V (bits 9..0); 0 when the APDO stops at 15 V.
    pub const fn max_current_20v(self) -> Milliamps {
        Milliamps(get(self.0, 9, 0) * PDO_CURRENT_UNIT_MA)
    }
    /// Range check of both current fields (Table 6.15).
    pub const fn is_valid(self) -> bool {
        get(self.0, 19, 10) <= MAX_CURRENT_10MA && get(self.0, 9, 0) <= MAX_CURRENT_10MA
    }
}

raw_object! {
    /// EPR Adjustable Voltage Supply APDO, Source (Table 6.16) or Sink (Table 6.17).
    EprAvs
}

impl EprAvs {
    /// Builds an EPR AVS APDO.
    pub const fn new(min: Millivolts, max: Millivolts, power: Milliwatts) -> Self {
        let raw = set(
            (TYPE_AUGMENTED << 30) | (APDO_EPR_AVS << 28),
            25,
            17,
            max.0 / APDO_VOLTAGE_UNIT_MV,
        );
        let raw = set(raw, 16, 8, min.0 / APDO_VOLTAGE_UNIT_MV);
        Self(set(raw, 7, 0, power.0 / EPR_AVS_POWER_UNIT_MW))
    }
    /// Peak Current (bits 27..26, Source only).
    pub const fn peak_current(self) -> PeakCurrent {
        PeakCurrent::from_bits(get(self.0, 27, 26))
    }
    /// Sets Peak Current (bits 27..26, Source only).
    pub const fn with_peak_current(self, value: PeakCurrent) -> Self {
        Self(set(self.0, 27, 26, value.bits()))
    }
    /// Maximum Voltage (bits 25..17).
    pub const fn max_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 25, 17) * APDO_VOLTAGE_UNIT_MV)
    }
    /// Source Minimum Voltage (bits 15..8, Table 6.16). Ignore reserved bit 16.
    pub const fn source_min_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 15, 8) * APDO_VOLTAGE_UNIT_MV)
    }
    /// Sink Minimum Voltage (bits 16..8, Table 6.17).
    pub const fn sink_min_voltage(self) -> Millivolts {
        Millivolts(get(self.0, 16, 8) * APDO_VOLTAGE_UNIT_MV)
    }
    /// PDP for a Source, Maximum Power for a Sink (bits 7..0).
    pub const fn power(self) -> Milliwatts {
        Milliwatts(get(self.0, 7, 0) * EPR_AVS_POWER_UNIT_MW)
    }
    /// Range check of the power field (Tables 6.16, 6.17).
    pub const fn is_valid(self) -> bool {
        get(self.0, 7, 0) <= MAX_EPR_AVS_POWER_W
    }
}

// EPR capabilities reserve the first seven positions for SPR, with zero
// padding. Never compact the list before assigning positions (§6.5.18).
fn positions(words: &[u32]) -> impl Iterator<Item = (ObjectPosition, u32)> + '_ {
    words.iter().enumerate().filter_map(|(index, &word)| {
        let pos = ObjectPosition::from_index(index)?;
        (word != 0).then_some((pos, word))
    })
}

/// A PDO received in Source_Capabilities or EPR_Source_Capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SourcePdo {
    /// Fixed Supply.
    Fixed(SourceFixed),
    /// Battery Supply.
    Battery(Battery),
    /// Variable Supply.
    Variable(Variable),
    /// SPR PPS APDO.
    Pps(Pps),
    /// SPR AVS APDO.
    SprAvs(SprAvs),
    /// EPR AVS APDO.
    EprAvs(EprAvs),
    /// APDO Type 11b, Invalid (Table 6.7).
    Invalid(u32),
}

impl SourcePdo {
    /// Inspect SPR or EPR source PDOs in wire order. Skip zero padding
    /// without renumbering positions; retain unknown APDOs as `Invalid`.
    pub fn list(words: &[u32]) -> impl Iterator<Item = (ObjectPosition, Self)> + '_ {
        positions(words).map(|(pos, word)| (pos, Self::from_raw(word)))
    }

    /// Check a locally constructed source word before advertising it. Reserved
    /// bits must be clear on transmit, but not when decoding received words.
    pub fn valid_encoding(self, first: bool) -> bool {
        if Self::from_raw(self.raw()) != self {
            return false;
        }
        match self {
            // Tables 6.8 and 6.10: no device flags above the first 5 V supply.
            Self::Fixed(p) if first => get(p.0, 22, 22) == 0,
            Self::Fixed(p) => get(p.0, 29, 22) == 0,
            Self::Pps(p) => {
                p == Pps::new(p.min_voltage(), p.max_voltage(), p.max_current())
                    .with_power_limited(p.power_limited())
            }
            Self::SprAvs(p) => get(p.0, 25, 20) == 0,
            // Table 6.16: bit 16 belongs to the sink's wider minimum voltage.
            Self::EprAvs(p) => get(p.0, 16, 16) == 0,
            Self::Battery(_) | Self::Variable(_) => true,
            Self::Invalid(_) => false,
        }
    }

    /// Decodes by PDO Type and APDO Type.
    pub const fn from_raw(raw: u32) -> Self {
        match (pdo_type(raw), apdo_type(raw)) {
            (TYPE_FIXED, _) => Self::Fixed(SourceFixed(raw)),
            (TYPE_BATTERY, _) => Self::Battery(Battery(raw)),
            (TYPE_VARIABLE, _) => Self::Variable(Variable(raw)),
            (_, APDO_PPS) => Self::Pps(Pps(raw)),
            (_, APDO_EPR_AVS) => Self::EprAvs(EprAvs(raw)),
            (_, APDO_SPR_AVS) => Self::SprAvs(SprAvs(raw)),
            _ => Self::Invalid(raw),
        }
    }

    /// Raw object.
    pub const fn raw(self) -> u32 {
        match self {
            Self::Fixed(SourceFixed(r))
            | Self::Battery(Battery(r))
            | Self::Variable(Variable(r))
            | Self::Pps(Pps(r))
            | Self::SprAvs(SprAvs(r))
            | Self::EprAvs(EprAvs(r))
            | Self::Invalid(r) => r,
        }
    }
}

/// A PDO in Sink_Capabilities or EPR_Sink_Capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SinkPdo {
    /// Fixed Supply.
    Fixed(SinkFixed),
    /// Battery Supply.
    Battery(Battery),
    /// Variable Supply.
    Variable(Variable),
    /// SPR PPS APDO.
    Pps(Pps),
    /// EPR AVS APDO.
    EprAvs(EprAvs),
    /// SPR AVS (Deprecated for Sinks, section 6.4.1.3.10) or APDO Type 11b (Invalid).
    Invalid(u32),
}

impl SinkPdo {
    /// Inspect sink PDOs in wire order, skipping padding without renumbering.
    pub fn list(words: &[u32]) -> impl Iterator<Item = (ObjectPosition, Self)> + '_ {
        positions(words).map(|(pos, word)| (pos, Self::from_raw(word)))
    }

    /// Check a locally constructed sink word before advertising it. Reserved
    /// bits must be clear on transmit, but not when decoding received words.
    pub fn valid_encoding(self, first: bool) -> bool {
        if Self::from_raw(self.raw()) != self {
            return false;
        }
        match self {
            // Tables 6.9–10: no device flags or peak current above 5 V.
            Self::Fixed(p) if first => get(p.0, 22, 20) == 0,
            Self::Fixed(p) => get(p.0, 29, 20) == 0,
            // Tables 6.14, 6.17: source-only APDO flags are reserved.
            Self::Pps(p) => p == Pps::new(p.min_voltage(), p.max_voltage(), p.max_current()),
            Self::EprAvs(p) => get(p.0, 27, 26) == 0,
            Self::Battery(_) | Self::Variable(_) => true,
            Self::Invalid(_) => false,
        }
    }

    /// Decodes by PDO Type and APDO Type.
    pub const fn from_raw(raw: u32) -> Self {
        match (pdo_type(raw), apdo_type(raw)) {
            (TYPE_FIXED, _) => Self::Fixed(SinkFixed(raw)),
            (TYPE_BATTERY, _) => Self::Battery(Battery(raw)),
            (TYPE_VARIABLE, _) => Self::Variable(Variable(raw)),
            (_, APDO_PPS) => Self::Pps(Pps(raw)),
            (_, APDO_EPR_AVS) => Self::EprAvs(EprAvs(raw)),
            _ => Self::Invalid(raw),
        }
    }

    /// Raw object.
    pub const fn raw(self) -> u32 {
        match self {
            Self::Fixed(SinkFixed(r))
            | Self::Battery(Battery(r))
            | Self::Variable(Variable(r))
            | Self::Pps(Pps(r))
            | Self::EprAvs(EprAvs(r))
            | Self::Invalid(r) => r,
        }
    }
}

impl From<SinkPdo> for u32 {
    fn from(pdo: SinkPdo) -> u32 {
        pdo.raw()
    }
}

impl From<SourcePdo> for u32 {
    fn from(pdo: SourcePdo) -> u32 {
        pdo.raw()
    }
}
