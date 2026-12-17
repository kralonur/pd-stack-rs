//! Informational objects and data blocks a port receives or sends: Alert
//! (Table 6.25), Source_Info (Tables 6.29, 6.30), Revision (Table 6.31),
//! Source_Capabilities_Extended (Table 6.59), Status (Table 6.60),
//! PPS_Status (Table 6.67) and Sink_Capabilities_Extended (Table 6.70).

use crate::bits::{flag, get, set, set_flag};
use crate::units::{Milliamps, Millivolts, Milliwatts};

/// Alert Data Object (Table 6.25).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Alert(pub u32);

/// Extended Alert Event Type (Table 6.25, bits 3..0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ExtendedAlert {
    /// 1 - Power State change (DFP only).
    PowerStateChange,
    /// 2 - Power button press (UFP only).
    PowerButtonPress,
    /// 3 - Power button release (UFP only).
    PowerButtonRelease,
    /// 4 - Controller initiated wake (UFP only).
    ControllerWake,
    /// 5 - Source is about to reduce Source Capabilities (Source only).
    SourceReducingCapabilities,
    /// Reserved value.
    Reserved(u8),
}

impl Alert {
    /// Table 6.25: a battery event requires one or more slot bits, and vice versa.
    const BATTERY_EVENT: u32 = 1 << 25;
    const BATTERY_SLOTS: u32 = 0xff << 16;

    fn battery_change(slot: BatteryRef) -> Self {
        let bit = (1u8 << slot.get()).rotate_left(SLOTS_PER_KIND.into());
        Self(Self::BATTERY_EVENT | (u32::from(bit) << 16))
    }

    const fn battery_slots_consistent(self) -> bool {
        self.battery_status_change() == (self.0 & Self::BATTERY_SLOTS != 0)
    }

    /// Extended Alert Event (bit 31) with its type (bits 3..0).
    pub const fn extended(self) -> Option<ExtendedAlert> {
        if !flag(self.0, 31) {
            return None;
        }
        Some(match get(self.0, 3, 0) as u8 {
            1 => ExtendedAlert::PowerStateChange,
            2 => ExtendedAlert::PowerButtonPress,
            3 => ExtendedAlert::PowerButtonRelease,
            4 => ExtendedAlert::ControllerWake,
            5 => ExtendedAlert::SourceReducingCapabilities,
            other => ExtendedAlert::Reserved(other),
        })
    }
    /// OVP Event (bit 30).
    pub const fn ovp(self) -> bool {
        flag(self.0, 30)
    }
    /// Source Input Change Event (bit 29).
    pub const fn source_input_change(self) -> bool {
        flag(self.0, 29)
    }
    /// Operating Condition Change (bit 28), including PPS CV/CL transitions.
    pub const fn operating_condition_change(self) -> bool {
        flag(self.0, 28)
    }
    /// OTP Event (bit 27).
    pub const fn otp(self) -> bool {
        flag(self.0, 27)
    }
    /// OCP Event (bit 26).
    pub const fn ocp(self) -> bool {
        flag(self.0, 26)
    }
    /// Battery Status Change Event (bit 25).
    pub const fn battery_status_change(self) -> bool {
        flag(self.0, 25)
    }
    /// Fixed slots occupy B23…20, hot-swappable slots B19…16 (Table 6.25).
    /// The slot flags are reserved unless Battery Status Change is set.
    pub fn changed_batteries(self) -> impl Iterator<Item = BatteryRef> {
        let mask = if self.battery_status_change() {
            (get(self.0, 23, 16) as u8).rotate_left(SLOTS_PER_KIND.into())
        } else {
            0
        };
        (0..2 * SLOTS_PER_KIND)
            .filter(move |i| mask & (1 << i) != 0)
            .map(BatteryRef)
    }
    /// Source events for which Table 7.9 recommends Get_Status.
    pub const fn wants_status(self) -> bool {
        self.ovp()
            || self.source_input_change()
            || self.operating_condition_change()
            || self.otp()
            || self.ocp()
            || matches!(
                self.extended(),
                Some(ExtendedAlert::PowerStateChange | ExtendedAlert::SourceReducingCapabilities)
            )
    }
    /// Update Power Capabilities (bit 15, section 6.4.5.6).
    pub const fn update_power_capabilities(self) -> bool {
        flag(self.0, 15)
    }
    /// Update Informational Capabilities (bit 14, section 6.4.5.7).
    pub const fn update_informational_capabilities(self) -> bool {
        flag(self.0, 14)
    }
    /// Update Revision (bit 13, section 6.4.5.8).
    pub const fn update_revision(self) -> bool {
        flag(self.0, 13)
    }
    /// Update Discovery (bit 12, section 6.4.5.9).
    pub const fn update_discovery(self) -> bool {
        flag(self.0, 12)
    }
}

/// A latched sink event (Table 6.25). Capture at detection,
/// not when the line becomes available: a prior Status may clear SDB flags
/// without clearing the independently pending Alert (§7.14.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SinkAlert(Alert);

impl SinkAlert {
    /// UFP power button edges (Table 6.25, B31 and B3…0). Follow every
    /// acknowledged press with a release when the physical button is released.
    pub const POWER_BUTTON_PRESS: Self = Self(Alert((1 << 31) | 2));
    pub const POWER_BUTTON_RELEASE: Self = Self(Alert((1 << 31) | 3));
    /// A one-shot UFP wake event, e.g. Wake on LAN (§6.4.5.4).
    pub const CONTROLLER_WAKE: Self = Self(Alert((1 << 31) | 4));

    /// OVP, input change, thermal operating condition change and OTP (B30…27).
    const EVENTS: u32 = 0b1111 << 27;

    /// Capture Status-related events, optionally alongside battery changes.
    /// For standalone UFP events use the associated constants instead.
    pub fn new(alert: Alert, status: Status) -> Option<Self> {
        (alert.0 != 0
            && alert.0 & !(Self::EVENTS | Alert::BATTERY_EVENT | Alert::BATTERY_SLOTS) == 0
            && alert.battery_slots_consistent()
            && status.valid_for_sink()
            && (!alert.ovp() || status.ovp())
            && (!alert.otp() || status.otp())
            && (!alert.operating_condition_change()
                || status.temperature() != Temperature::NotSupported))
            .then_some(Self(alert))
    }

    /// Report a charging-state change or slot insertion/removal (Table 6.25).
    pub fn battery_change(slot: BatteryRef) -> Self {
        Self(Alert::battery_change(slot))
    }

    pub const fn alert(self) -> Alert {
        self.0
    }
}

/// A latched source event (Table 6.25). Capture at detection, like
/// [`SinkAlert`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SourceAlert(Alert);

impl SourceAlert {
    /// Send tReducePowerAlert (2.0 to 2.4 s) before advertising less power.
    pub const REDUCING_CAPABILITIES: Self = Self(Alert((1 << 31) | 5));
    /// The DFP entered another system power state. Status must already hold the
    /// new state in Power State Change (§6.4.5.1).
    pub const POWER_STATE_CHANGE: Self = Self(Alert((1 << 31) | 1));

    /// Normally static contents of the messages in Table 7.9 changed. Do not
    /// use this for what Source_Capabilities can say itself (§6.4.5.6).
    pub const UPDATE_POWER_CAPABILITIES: Self = Self(Alert(1 << 15));
    /// Country, manufacturer or security information changed (§6.4.5.7).
    pub const UPDATE_INFORMATIONAL_CAPABILITIES: Self = Self(Alert(1 << 14));
    /// The supported PD revision changed, within Revision 3.x (§6.4.5.8).
    pub const UPDATE_REVISION: Self = Self(Alert(1 << 13));
    /// The Discover Identity, SVIDs or Modes response changed (§6.4.5.9).
    pub const UPDATE_DISCOVERY: Self = Self(Alert(1 << 12));

    /// OVP, input change, operating condition change, OTP and OCP (B30…26).
    const EVENTS: u32 = 0b1_1111 << 26;
    /// The four Update events (B15…12). Status does not cover them.
    const UPDATES: u32 = 0b1111 << 12;
    /// Extended Alert Event and its type. The type is reserved without B31.
    const EXTENDED: u32 = (1 << 31) | 0b1111;

    /// Capture Status-related events, optionally alongside battery changes and
    /// the other source events: several bits may share one Alert (§7.14.1).
    pub fn new(alert: Alert, status: Status) -> Option<Self> {
        let (extended, permitted) = match alert.extended() {
            None => (0, true),
            // The partner reads the new state from Status (§6.4.5.1).
            Some(ExtendedAlert::PowerStateChange) => {
                (Self::EXTENDED, status.power_state() != Some(0))
            }
            Some(ExtendedAlert::SourceReducingCapabilities) => (Self::EXTENDED, true),
            // UFP only, or a reserved type.
            Some(_) => return None,
        };
        let known =
            Self::EVENTS | Alert::BATTERY_EVENT | Alert::BATTERY_SLOTS | Self::UPDATES | extended;
        // An operating condition change can also be a PPS source returning from
        // CL to CV. Status then has no flag that could confirm it.
        (alert.0 != 0
            && alert.0 & !known == 0
            && permitted
            && alert.battery_slots_consistent()
            && status.valid_for_source()
            && (!alert.ovp() || status.ovp())
            && (!alert.otp() || status.otp())
            && (!alert.ocp() || status.ocp()))
        .then_some(Self(alert))
    }

    /// Report a charging-state change or slot insertion/removal (Table 6.25).
    pub fn battery_change(slot: BatteryRef) -> Self {
        Self(Alert::battery_change(slot))
    }

    pub const fn alert(self) -> Alert {
        self.0
    }
}

/// Source_Info Data Objects SIDO1 and SIDO2 (Tables 6.29, 6.30).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SourceInfo {
    /// SIDO1.
    pub sido1: u32,
    /// Older 3.x sources may omit SIDO2. Absence is not a zero PDP.
    pub sido2: Option<u32>,
}

/// 500 mW: SIDO2 PDP unit (Table 6.30).
const SIDO2_PDP_UNIT_MW: u32 = 500;

/// RoundDown to `step_mw`, saturating at a field of all ones.
const fn pdp_steps(power: Milliwatts, step_mw: u32, max: u32) -> u32 {
    let steps = power.0 / step_mw;
    if steps < max { steps } else { max }
}

impl SourceInfo {
    /// Builds both objects. PDPs round down: a source reports what it can
    /// deliver (note under Table 6.30). Values beyond a field saturate.
    /// A DPS port is always a Managed Capability Port (Table 6.30, bit 30), so
    /// `dynamic_power` overrides `guaranteed_port`.
    pub const fn new(
        guaranteed_port: bool,
        dynamic_power: bool,
        maximum: Milliwatts,
        guaranteed: Milliwatts,
        present: Milliwatts,
        reported: Milliwatts,
    ) -> Self {
        let port_type = set_flag(0, 31, guaranteed_port && !dynamic_power);
        let maximum = pdp_steps(maximum, SIDO2_PDP_UNIT_MW, 0x1ff);
        // Table 6.29: SIDO1 holds the SIDO2 maximum, rounded down to 1 W.
        let sido1 = set(port_type, 23, 16, maximum / 2);
        let sido1 = set(sido1, 15, 8, pdp_steps(present, 1000, 0xff));
        let sido1 = set(sido1, 7, 0, pdp_steps(reported, 1000, 0xff));
        let sido2 = set_flag(port_type, 30, dynamic_power);
        let sido2 = set(sido2, 17, 9, maximum);
        let sido2 = set(sido2, 8, 0, pdp_steps(guaranteed, SIDO2_PDP_UNIT_MW, 0x1ff));
        Self {
            sido1,
            sido2: Some(sido2),
        }
    }

    /// Port Type (bit 31): true for a Guaranteed Capability Port.
    pub const fn guaranteed(self) -> bool {
        flag(self.sido1, 31)
    }
    /// Port Maximum PDP in watts (SIDO1 bits 23..16).
    pub const fn max_pdp_w(self) -> u8 {
        get(self.sido1, 23, 16) as u8
    }
    /// Port Present PDP in watts (SIDO1 bits 15..8).
    pub const fn present_pdp_w(self) -> u8 {
        get(self.sido1, 15, 8) as u8
    }
    /// Port Reported PDP in watts (SIDO1 bits 7..0).
    pub const fn reported_pdp_w(self) -> u8 {
        get(self.sido1, 7, 0) as u8
    }
    /// DPS Port (SIDO2 bit 30).
    pub fn dps(self) -> Option<bool> {
        self.sido2.map(|word| flag(word, 30))
    }
    /// Port Maximum PDP in milliwatts, 0.5 W steps (SIDO2 bits 17..9).
    pub fn max_pdp_mw(self) -> Option<u32> {
        self.sido2.map(|word| get(word, 17, 9) * SIDO2_PDP_UNIT_MW)
    }
    /// Port Guaranteed PDP in milliwatts, 0.5 W steps (SIDO2 bits 8..0).
    pub fn guaranteed_pdp_mw(self) -> Option<u32> {
        self.sido2.map(|word| get(word, 8, 0) * SIDO2_PDP_UNIT_MW)
    }
}

/// Revision Message Data Object (Table 6.31).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Revision(pub u32);

impl Revision {
    /// RMDO for USB PD Revision 3.3, Version 1.0: 33100000h (Table 6.31 example).
    pub const R3_3_V1_0: Self = Self(0x3310_0000);

    /// (Revision Major, Revision Minor, Version Major, Version Minor).
    pub const fn parts(self) -> (u8, u8, u8, u8) {
        (
            get(self.0, 31, 28) as u8,
            get(self.0, 27, 24) as u8,
            get(self.0, 23, 20) as u8,
            get(self.0, 19, 16) as u8,
        )
    }
}

/// Returns byte `i` of `data`, or 0 when the block is shorter than this revision
/// defines (section 6.5: extra or missing trailing fields are tolerated).
const fn byte(data: &[u8], i: usize) -> u8 {
    if i < data.len() { data[i] } else { 0 }
}

const fn le16(data: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([byte(data, i), byte(data, i + 1)])
}

const fn le32(data: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([
        byte(data, i),
        byte(data, i + 1),
        byte(data, i + 2),
        byte(data, i + 3),
    ])
}

/// Present Temperature / Temperature Status (Tables 6.60 byte 4, 6.67 byte 3 bits 2..1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Temperature {
    /// 00b - Not Supported.
    NotSupported,
    /// 01b - Normal.
    Normal,
    /// 10b - Warning.
    Warning,
    /// 11b - Over-temperature.
    OverTemperature,
}

impl Temperature {
    const fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            0b00 => Self::NotSupported,
            0b01 => Self::Normal,
            0b10 => Self::Warning,
            _ => Self::OverTemperature,
        }
    }

    const fn bits(self) -> u8 {
        match self {
            Self::NotSupported => 0b00,
            Self::Normal => 0b01,
            Self::Warning => 0b10,
            Self::OverTemperature => 0b11,
        }
    }
}

/// 20 mV: PPS_Status Output Voltage unit (Table 6.67).
const PPS_STATUS_VOLTAGE_UNIT_MV: u32 = 20;
/// 50 mA: PPS_Status Output Current unit (Table 6.67).
const PPS_STATUS_CURRENT_UNIT_MA: u32 = 50;
/// FFFFh: PPS_Status Output Voltage not supported (Table 6.67).
const PPS_VOLTAGE_UNSUPPORTED: u16 = 0xffff;
/// FFh: PPS_Status Output Current not supported (Table 6.67).
const PPS_CURRENT_UNSUPPORTED: u8 = 0xff;
/// PPS Status Data Block length in bytes (Table 6.67).
pub const PPS_STATUS_LEN: usize = 4;

/// PPS Status Data Block (Table 6.67).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PpsStatus(pub [u8; PPS_STATUS_LEN]);

impl PpsStatus {
    /// Output voltage and current not measured (FFFFh, FFh), no flags.
    pub const UNSUPPORTED: Self = Self([0xff, 0xff, 0xff, 0]);

    /// Builds a PPS Status Data Block from a measurement (Table 6.67). `None`
    /// means not measured. Measurements round to the nearest step and saturate
    /// at the largest code, below the one for "not supported".
    /// `current_limit` must be false outside PPS and match Status
    /// ([`Status::current_limit`]).
    pub fn new(
        voltage: Option<Millivolts>,
        current: Option<Milliamps>,
        temperature: Temperature,
        current_limit: bool,
    ) -> Self {
        // §2.1.4: the nearest multiple, halves up.
        let nearest = |value: u32, unit: u32| value.saturating_add(unit / 2) / unit;
        let voltage = voltage.map_or(PPS_VOLTAGE_UNSUPPORTED, |v| {
            nearest(v.0, PPS_STATUS_VOLTAGE_UNIT_MV).min(PPS_VOLTAGE_UNSUPPORTED as u32 - 1) as u16
        });
        let current = current.map_or(PPS_CURRENT_UNSUPPORTED, |c| {
            nearest(c.0, PPS_STATUS_CURRENT_UNIT_MA).min(PPS_CURRENT_UNSUPPORTED as u32 - 1) as u8
        });
        let [low, high] = voltage.to_le_bytes();
        let flags = (temperature.bits() << 1) | (u8::from(current_limit) << 3);
        Self([low, high, current, flags])
    }
    /// Require all of Table 6.67, ignoring any future appended fields.
    pub fn from_block(data: &[u8]) -> Option<Self> {
        data.first_chunk().copied().map(Self)
    }
    /// Output Voltage; `None` when not supported.
    pub const fn output_voltage(self) -> Option<Millivolts> {
        match u16::from_le_bytes([self.0[0], self.0[1]]) {
            PPS_VOLTAGE_UNSUPPORTED => None,
            v => Some(Millivolts(v as u32 * PPS_STATUS_VOLTAGE_UNIT_MV)),
        }
    }
    /// Output Current; `None` when not supported.
    pub const fn output_current(self) -> Option<Milliamps> {
        match self.0[2] {
            PPS_CURRENT_UNSUPPORTED => None,
            c => Some(Milliamps(c as u32 * PPS_STATUS_CURRENT_UNIT_MA)),
        }
    }
    /// Present Temperature Flag (byte 3, bits 2..1).
    pub const fn temperature(self) -> Temperature {
        Temperature::from_bits(self.0[3] >> 1)
    }
    /// Operating Mode Flag (byte 3, bit 3): true in Current Limit mode.
    pub const fn current_limit(self) -> bool {
        self.0[3] & (1 << 3) != 0
    }
}

/// SOP′/SOP″ Status is a different block from the port SDB (Table 6.61).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CableStatus {
    /// None if unsupported; 1 denotes a temperature below 2 °C.
    pub internal_temp_c: Option<u8>,
    pub thermal_shutdown: bool,
}

impl CableStatus {
    pub fn from_block(data: &[u8]) -> Option<Self> {
        let &[temp, flags, ..] = data else {
            return None;
        };
        Some(Self {
            internal_temp_c: (temp != 0).then_some(temp),
            thermal_shutdown: flags & 1 != 0,
        })
    }
}

/// Original SOP Status fields through Temperature Status; the two Power
/// fields were added in later revisions of Table 6.60.
const STATUS_MIN_LEN: usize = 5;
/// SOP Status Data Block length in bytes (Table 6.60).
pub const STATUS_LEN: usize = 7;

/// SOP Status Data Block (Table 6.60).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Status {
    bytes: [u8; STATUS_LEN],
    len: u8,
}

impl Status {
    /// A full local snapshot. The engine checks it before transmission.
    pub const fn new(bytes: [u8; STATUS_LEN]) -> Self {
        Self {
            bytes,
            len: STATUS_LEN as u8,
        }
    }

    /// Older 3.x sources may omit one or both trailing Power fields.
    pub fn from_block(data: &[u8]) -> Option<Self> {
        let len = data.len().min(STATUS_LEN);
        if len < STATUS_MIN_LEN {
            return None;
        }
        let mut bytes = [0; STATUS_LEN];
        bytes[..len].copy_from_slice(&data[..len]);
        Some(Self {
            bytes,
            len: len as u8,
        })
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }

    /// Check a local source Status against Table 6.60 before transmitting it.
    pub fn valid_for_source(self) -> bool {
        let power = self.bytes[5];
        self.valid_common()
            // Limitations B5…1. B4 blames an event flag, which must be set.
            && power & !0b0011_1110 == 0
            && (power & (1 << 4) == 0 || self.ocp() || self.otp() || self.ovp())
    }

    /// Check a local sink Status against Table 6.60 before transmitting it.
    pub fn valid_for_sink(self) -> bool {
        // Sinks shall set Power Status to 0.
        self.valid_common() && self.bytes[5] == 0
    }

    /// Encoding rules shared by both power roles.
    fn valid_common(self) -> bool {
        let [_, input, batteries, events, temp, _, state] = self.bytes;
        // Present Input B5…1, B2…1 = 10 invalid; B3 enables battery flags.
        self.len as usize == STATUS_LEN
            && input & !0b0011_1110 == 0
            && input & 0b110 != 0b100
            && (input & (1 << 3) != 0 || batteries == 0)
            // Event flags B4…1 and Temperature Status B2…1.
            && events & !0b11110 == 0
            && temp & !0b110 == 0
            && self.otp() == (self.temperature() == Temperature::OverTemperature)
            // Power state 0…6, indicator 0…3; high bits reserved.
            && state & 0b111 != 7
            && state >> 3 <= 3
    }

    /// Internal Temp in °C; `None` when not supported (byte 0 = 0). Value 1 means below 2 °C.
    pub const fn internal_temp_c(self) -> Option<u8> {
        match self.bytes[0] {
            0 => None,
            t => Some(t),
        }
    }
    /// External power code (byte 1, B2…1): 0 internal, 1 DC, 3 AC.
    /// Ignore the invalid encoding 2.
    pub const fn external_power(self) -> u8 {
        match (self.bytes[1] >> 1) & 3 {
            2 => 0,
            code => code,
        }
    }
    pub const fn battery_powered(self) -> bool {
        self.bytes[1] & (1 << 3) != 0
    }
    pub const fn non_battery_powered(self) -> bool {
        self.bytes[1] & (1 << 4) != 0
    }
    pub const fn vconn_powered(self) -> bool {
        self.bytes[1] & (1 << 5) != 0
    }
    /// Slot mask in BatteryRef order, reserved unless a battery powers the port.
    pub const fn present_battery_input(self) -> u8 {
        if self.battery_powered() {
            self.bytes[2]
        } else {
            0
        }
    }
    /// OCP event (byte 3, bit 1).
    pub const fn ocp(self) -> bool {
        self.bytes[3] & (1 << 1) != 0
    }
    /// OTP event (byte 3, bit 2).
    pub const fn otp(self) -> bool {
        self.bytes[3] & (1 << 2) != 0
    }
    /// OVP event (byte 3, bit 3).
    pub const fn ovp(self) -> bool {
        self.bytes[3] & (1 << 3) != 0
    }
    /// PPS Current Limit mode (byte 3, bit 4). Ignore outside PPS.
    pub const fn current_limit(self) -> bool {
        self.bytes[3] & (1 << 4) != 0
    }
    /// Temperature Status (byte 4, bits 2..1).
    pub const fn temperature(self) -> Temperature {
        Temperature::from_bits(self.bytes[4] >> 1)
    }
    /// Source limitations (B5…1 shifted down): cable, other ports,
    /// external power, event flags and temperature, from least significant.
    pub fn power_limited(self) -> Option<u8> {
        self.as_bytes().get(5).map(|b| (b >> 1) & 0x1f)
    }
    /// Power State Change B2…0. Invalid 7 means 0 (not supported).
    pub fn power_state(self) -> Option<u8> {
        self.as_bytes().get(6).map(|b| match b & 7 {
            7 => 0,
            state => state,
        })
    }
    /// Requested LED behavior (B5…3): off, on, blinking or breathing.
    pub fn power_indicator(self) -> Option<u8> {
        self.as_bytes()
            .get(6)
            .map(|b| (b >> 3) & 7)
            .filter(|&code| code <= 3)
    }
}

/// Source overload capability (Table 6.59, bytes 14–19). Unused entries
/// are zero. A nonzero droop flag allows an additional 5% VBUS drop.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PeakCurrent {
    pub overload_percent: u16,
    pub period_ms: u16,
    pub duty_percent: u8,
    pub droop: bool,
}

/// Highest Percent Overload code, in 10% steps (Table 6.59).
const MAX_OVERLOAD: u16 = 25;

impl PeakCurrent {
    fn decode(raw: u16) -> Self {
        // Table 6.59: 10% steps capped at code 25, 20 ms and 5% steps.
        Self {
            overload_percent: (raw & 0x1f).min(MAX_OVERLOAD) * 10,
            period_ms: ((raw >> 5) & 0x3f) * 20,
            duty_percent: ((raw >> 11) & 0xf) as u8 * 5,
            droop: raw & (1 << 15) != 0,
        }
    }
}

/// Source Capabilities Extended Data Block length in bytes (Table 6.59).
pub const SOURCE_CAPS_EXTENDED_LEN: usize = 25;

/// Source Capabilities Extended Data Block (Table 6.59). Owned so that it can
/// cross the policy channel after the next frame reuses the receive buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SourceCapsExtended {
    bytes: [u8; SOURCE_CAPS_EXTENDED_LEN],
    len: u8,
}

impl SourceCapsExtended {
    /// R3.0 omitted the final EPR rating. Ignore future appended fields.
    pub fn from_block(data: &[u8]) -> Option<Self> {
        let len = data.len().min(SOURCE_CAPS_EXTENDED_LEN);
        if len < SOURCE_CAPS_EXTENDED_LEN - 1 {
            return None;
        }
        let mut bytes = [0; SOURCE_CAPS_EXTENDED_LEN];
        bytes[..len].copy_from_slice(&data[..len]);
        Some(Self {
            bytes,
            len: len as u8,
        })
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }

    /// Battery slots advertised in byte 22. Invalid counts are zero per Table 6.59.
    pub fn batteries(self) -> impl Iterator<Item = BatteryRef> {
        batteries(self.bytes[22])
    }

    /// VID (bytes 1..0).
    pub const fn vid(self) -> u16 {
        le16(&self.bytes, 0)
    }
    /// PID (bytes 3..2).
    pub const fn pid(self) -> u16 {
        le16(&self.bytes, 2)
    }
    /// XID (bytes 7..4).
    pub const fn xid(self) -> u32 {
        le32(&self.bytes, 4)
    }
    /// FW Version (byte 8).
    pub const fn fw_version(self) -> u8 {
        byte(&self.bytes, 8)
    }
    /// HW Version (byte 9).
    pub const fn hw_version(self) -> u8 {
        byte(&self.bytes, 9)
    }
    /// Holdup Time in ms; 0 when not supported (byte 11).
    pub const fn holdup_time_ms(self) -> u8 {
        byte(&self.bytes, 11)
    }
    /// Voltage Regulation B1…0: invalid step codes default to 150 mA/µs.
    pub const fn load_step_ma_per_us(self) -> u16 {
        if self.bytes[10] & 3 == 1 { 500 } else { 150 }
    }
    /// Voltage Regulation B2: 25% or 90% of IoC.
    pub const fn ioc_percent(self) -> u8 {
        if self.bytes[10] & 4 != 0 { 90 } else { 25 }
    }
    /// Compliance flags in byte 12.
    pub const fn lps(self) -> bool {
        self.bytes[12] & 1 != 0
    }
    pub const fn ps1(self) -> bool {
        self.bytes[12] & 2 != 0
    }
    pub const fn ps2(self) -> bool {
        self.bytes[12] & 4 != 0
    }
    /// Touch Current flags in byte 13.
    pub const fn low_touch_current(self) -> bool {
        self.bytes[13] & 1 != 0
    }
    pub const fn ground_pin(self) -> bool {
        self.bytes[13] & 2 != 0
    }
    pub const fn protective_earth(self) -> bool {
        self.bytes[13] & 4 != 0
    }
    pub fn peak_currents(self) -> [PeakCurrent; 3] {
        [14, 16, 18].map(|i| PeakCurrent::decode(le16(&self.bytes, i)))
    }
    /// Touch temperature standard: 0 = IEC 60950-1 (default),
    /// 1 or 2 = IEC 62368-1 TS1 or TS2 (byte 20).
    pub const fn touch_temp(self) -> u8 {
        match self.bytes[20] {
            n @ (1 | 2) => n,
            _ => 0,
        }
    }
    /// Source Inputs B1 is reserved without an external supply (B0).
    pub const fn external_unconstrained(self) -> Option<bool> {
        if self.bytes[21] & 1 == 0 {
            None
        } else {
            Some(self.bytes[21] & 2 != 0)
        }
    }
    pub const fn internal_battery(self) -> bool {
        self.bytes[21] & 4 != 0
    }
    /// SPR PDP in watts; Table 6.59 limits byte 23 to 100 W.
    pub fn spr_pdp_w(self) -> Option<u8> {
        let watts = self.bytes[23];
        (watts <= 100).then_some(watts)
    }
    /// EPR PDP in watts; Table 6.59 limits byte 24 to 240 W.
    /// None for R3.0, distinct from an explicit zero from an SPR source.
    pub fn epr_pdp_w(self) -> Option<u8> {
        self.as_bytes().get(24).copied().filter(|&w| w <= 240)
    }
}

/// Four fixed and four hot-swappable battery slots (Tables 6.62–63).
const SLOTS_PER_KIND: u8 = 4;

// Tables 6.59 and 6.70 use identical counts. Each invalid nibble means zero.
fn batteries(info: u8) -> impl Iterator<Item = BatteryRef> {
    let count = |n| if n <= SLOTS_PER_KIND { n } else { 0 };
    let fixed = count(info & 0xf);
    let swappable = count(info >> 4);
    (0..fixed)
        .chain(SLOTS_PER_KIND..SLOTS_PER_KIND + swappable)
        .map(BatteryRef)
}

/// Battery reference on SOP: 0–3 fixed, 4–7 hot-swappable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BatteryRef(u8);

impl BatteryRef {
    pub const fn new(index: u8) -> Option<Self> {
        if index < 2 * SLOTS_PER_KIND {
            Some(Self(index))
        } else {
            None
        }
    }

    pub const fn get(self) -> u8 {
        self.0
    }

    pub const fn hot_swappable(self) -> bool {
        self.0 >= SLOTS_PER_KIND
    }
}

/// Battery Capability Data Block capacity (Table 6.64). Unlike a state of
/// charge of zero in Battery_Status, zero here means no battery is present.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryCapacity {
    Absent,
    Unknown,
    DeciWattHours(u16),
}

impl BatteryCapacity {
    fn decode(raw: u16) -> Self {
        match raw {
            0 => Self::Absent,
            u16::MAX => Self::Unknown,
            value => Self::DeciWattHours(value),
        }
    }
}

/// Battery Capability Data Block (Table 6.64).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatteryCapabilities {
    pub vid: u16,
    pub pid: u16,
    pub design_capacity: BatteryCapacity,
    pub last_full_capacity: BatteryCapacity,
    pub invalid_reference: bool,
}

impl BatteryCapabilities {
    /// Table 6.64: no vendor or battery, Battery Type bit 0 set.
    pub const INVALID_REFERENCE: [u8; 9] = [0xff, 0xff, 0, 0, 0, 0, 0, 0, 1];

    pub fn from_block(data: &[u8]) -> Option<Self> {
        Some(Self {
            vid: le16(data, 0),
            pid: le16(data, 2),
            design_capacity: BatteryCapacity::decode(le16(data, 4)),
            last_full_capacity: BatteryCapacity::decode(le16(data, 6)),
            invalid_reference: data.get(8)? & 1 != 0,
        })
    }
}

/// Battery Charging Status (Table 6.24, B11…10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChargeState {
    Charging,
    Discharging,
    Idle,
}

/// Battery Status Data Object (Table 6.24).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatteryStatus(pub u32);

impl BatteryStatus {
    /// Table 6.24: invalid reference (B8), absent and unknown charge.
    pub const INVALID_REFERENCE: Self = Self(0xffff_0100);

    pub const fn invalid_reference(self) -> bool {
        flag(self.0, 8)
    }
    pub const fn present(self) -> bool {
        flag(self.0, 9)
    }
    /// Reserved for an absent battery or unknown state of charge.
    pub fn charge_state(self) -> Option<ChargeState> {
        self.capacity_dwh()?;
        match get(self.0, 11, 10) {
            0 => Some(ChargeState::Charging),
            1 => Some(ChargeState::Discharging),
            2 => Some(ChargeState::Idle),
            _ => None,
        }
    }
    /// State of charge in 0.1 Wh; FFFFh denotes unknown.
    pub const fn capacity_dwh(self) -> Option<u16> {
        let capacity = get(self.0, 31, 16) as u16;
        if !self.present() || self.invalid_reference() || capacity == u16::MAX {
            None
        } else {
            Some(capacity)
        }
    }
}

/// Maximum characters before the terminating NUL (Table 6.66).
const MANUFACTURER_LEN: usize = 21;

/// Manufacturer information for a port, cable plug or battery. The vendor string need not be UTF-8.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ManufacturerInfo {
    pub vid: u16,
    pub pid: u16,
    name: [u8; MANUFACTURER_LEN],
}

impl ManufacturerInfo {
    /// Tables 6.65–6.66 require this exact string for an unknown target or
    /// reference. No assigned VID/PID (§6.1.5).
    pub const NOT_SUPPORTED: &[u8] = b"\xff\xff\0\0Not Supported\0";

    /// Supply the name without the terminating NUL.
    pub fn new(vid: u16, pid: u16, name: &[u8]) -> Option<Self> {
        if (vid == u16::MAX && pid != 0) || name.contains(&0) {
            return None;
        }
        let mut bytes = [0; MANUFACTURER_LEN];
        bytes.get_mut(..name.len())?.copy_from_slice(name);
        Some(Self {
            vid,
            pid,
            name: bytes,
        })
    }

    /// Data Block and used length, including exactly one NUL terminator.
    pub fn to_block(self) -> ([u8; 4 + MANUFACTURER_LEN + 1], usize) {
        let mut block = [0; 4 + MANUFACTURER_LEN + 1];
        block[..2].copy_from_slice(&self.vid.to_le_bytes());
        block[2..4].copy_from_slice(&self.pid.to_le_bytes());
        block[4..4 + MANUFACTURER_LEN].copy_from_slice(&self.name);
        (block, 4 + self.name().len() + 1)
    }

    pub fn from_block(data: &[u8]) -> Option<Self> {
        let string = data.get(4..)?;
        let len = string.iter().position(|&b| b == 0)?;
        let mut name = [0; MANUFACTURER_LEN];
        name.get_mut(..len)?.copy_from_slice(&string[..len]);
        Some(Self {
            vid: le16(data, 0),
            pid: le16(data, 2),
            name,
        })
    }

    pub fn name(&self) -> &[u8] {
        self.name.split(|&b| b == 0).next().unwrap_or_default()
    }
}

/// Consistent local replies for one advertised slot (Tables 6.24, 6.64–6.66).
/// The port distinguishes an empty slot from an out-of-range reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatterySnapshot {
    manufacturer: ManufacturerInfo,
    design_dwh: u16,
    last_full_dwh: u16,
    status: BatteryStatus,
}

impl BatterySnapshot {
    /// An empty hot-swappable slot: zero capacities, no Battery Present
    /// bit, unknown state of charge and no manufacturer.
    pub const EMPTY: Self = Self {
        manufacturer: ManufacturerInfo {
            vid: u16::MAX,
            pid: 0,
            name: [0; MANUFACTURER_LEN],
        },
        design_dwh: 0,
        last_full_dwh: 0,
        status: BatteryStatus(0xffff_0000),
    };

    /// All capacities are in 0.1 Wh. None means unknown (FFFFh). Zero is a
    /// valid remaining charge but reserved for absent batteries in the BCDB.
    pub fn present(
        manufacturer: ManufacturerInfo,
        design_dwh: Option<u16>,
        last_full_dwh: Option<u16>,
        charge: Option<(u16, ChargeState)>,
    ) -> Option<Self> {
        if (manufacturer.vid == u16::MAX && manufacturer.pid != 0)
            || matches!(design_dwh, Some(0 | u16::MAX))
            || matches!(last_full_dwh, Some(0 | u16::MAX))
        {
            return None;
        }
        // BSDO: charge B31…16, charging state B11…10 (reserved for
        // unknown charge), Battery Present B9.
        let (remaining, state) = match charge {
            None => (u16::MAX, 0),
            Some((u16::MAX, _)) => return None,
            Some((remaining, state)) => (
                remaining,
                match state {
                    ChargeState::Charging => 0,
                    ChargeState::Discharging => 1,
                    ChargeState::Idle => 2,
                },
            ),
        };
        Some(Self {
            manufacturer,
            design_dwh: design_dwh.unwrap_or(u16::MAX),
            last_full_dwh: last_full_dwh.unwrap_or(u16::MAX),
            status: BatteryStatus((u32::from(remaining) << 16) | (state << 10) | (1 << 9)),
        })
    }

    pub const fn status(self) -> BatteryStatus {
        self.status
    }

    pub fn manufacturer(self) -> Option<ManufacturerInfo> {
        self.status.present().then_some(self.manufacturer)
    }

    pub fn capabilities(self) -> [u8; 9] {
        let mut block = [0; 9];
        block[..2].copy_from_slice(&self.manufacturer.vid.to_le_bytes());
        block[2..4].copy_from_slice(&self.manufacturer.pid.to_le_bytes());
        block[4..6].copy_from_slice(&self.design_dwh.to_le_bytes());
        block[6..8].copy_from_slice(&self.last_full_dwh.to_le_bytes());
        block
    }
}

/// Sink Capabilities Extended Data Block length in bytes (Table 6.70).
pub const SINK_CAPS_EXTENDED_LEN: usize = 24;
/// SKEDB Version 1.0 (Table 6.70, byte 10).
const SKEDB_VERSION_1_0: u8 = 1;

/// A partner's Sink Capabilities Extended Data Block (Table 6.70).
/// Keep received data separate from the local advertisement: missing or
/// out-of-range PDP fields are not zero-watt requirements.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PartnerSinkCaps {
    bytes: [u8; SINK_CAPS_EXTENDED_LEN],
    len: u8,
}

impl PartnerSinkCaps {
    /// Ignore an unknown SKEDB format (byte 10), not just its trailing fields.
    pub fn unsupported_version(data: &[u8]) -> bool {
        data.get(10).is_some_and(|&v| v != SKEDB_VERSION_1_0)
    }

    pub fn from_block(data: &[u8]) -> Option<Self> {
        // The pre-EPR layout ends after SPR Maximum PDP (byte 20).
        let len = data.len().min(SINK_CAPS_EXTENDED_LEN);
        if len < 21 || Self::unsupported_version(data) {
            return None;
        }
        let mut bytes = [0; SINK_CAPS_EXTENDED_LEN];
        bytes[..len].copy_from_slice(&data[..len]);
        Some(Self {
            bytes,
            len: len as u8,
        })
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }

    pub const fn vid(self) -> u16 {
        le16(&self.bytes, 0)
    }
    pub const fn pid(self) -> u16 {
        le16(&self.bytes, 2)
    }
    pub const fn xid(self) -> u32 {
        le32(&self.bytes, 4)
    }
    pub const fn fw_version(self) -> u8 {
        self.bytes[8]
    }
    pub const fn hw_version(self) -> u8 {
        self.bytes[9]
    }
    /// Byte 11 B1…0: invalid codes default to 150 mA/µs.
    pub const fn load_step_ma_per_us(self) -> u16 {
        if self.bytes[11] & 3 == 1 { 500 } else { 150 }
    }
    /// Preferred overload, not permission to exceed the source's limits.
    pub fn load_characteristics(self) -> PeakCurrent {
        PeakCurrent::decode(le16(&self.bytes, 12))
    }
    /// Byte 14 B2…0: PS2, PS1 and LPS.
    pub const fn compliance(self) -> u8 {
        self.bytes[14] & 7
    }
    /// 0 = none, 1 = IEC 60950-1 (default), 2 / 3 = IEC 62368-1 TS1 / TS2.
    pub const fn touch_temp(self) -> u8 {
        match self.bytes[15] {
            n @ 0..=3 => n,
            _ => 1,
        }
    }
    pub fn batteries(self) -> impl Iterator<Item = BatteryRef> {
        batteries(self.bytes[16])
    }
    /// See [`sink_modes`]. Byte 17 B7 is reserved.
    pub const fn sink_modes(self) -> u8 {
        self.bytes[17] & 0x7f
    }
    /// Minimum, operational and maximum SPR PDP, each limited to 100 W.
    pub fn spr_pdp_w(self) -> [Option<u8>; 3] {
        [18, 19, 20].map(|i| Some(self.bytes[i]).filter(|&w| w <= 100))
    }
    /// Minimum, operational and maximum EPR PDP, each limited to 240 W.
    pub fn epr_pdp_w(self) -> [Option<u8>; 3] {
        [21, 22, 23].map(|i| self.as_bytes().get(i).copied().filter(|&w| w <= 240))
    }
}

/// Sink Modes bits (Table 6.70, byte 17).
pub mod sink_modes {
    /// PPS charging supported.
    pub const PPS_CHARGING: u8 = 1 << 0;
    /// VBUS powered.
    pub const VBUS_POWERED: u8 = 1 << 1;
    /// AC Supply powered.
    pub const AC_POWERED: u8 = 1 << 2;
    /// Battery powered.
    pub const BATTERY_POWERED: u8 = 1 << 3;
    /// Battery essentially unlimited.
    pub const BATTERY_UNLIMITED: u8 = 1 << 4;
    /// AVS supported.
    pub const AVS: u8 = 1 << 5;
    /// VCONN powered accessory.
    pub const VCONN_POWERED_ACCESSORY: u8 = 1 << 6;
}

/// Content of the Sink Capabilities Extended Data Block a Sink sends (Table 6.70).
/// PDP fields are in watts, rounded up (note under Table 6.70).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SinkCapsExtended {
    /// VID; FFFFh when the vendor has none (section 6.1.5).
    pub vid: u16,
    /// PID; 0000h when VID is FFFFh (section 6.1.5).
    pub pid: u16,
    /// XID; 0 when none.
    pub xid: u32,
    /// FW Version.
    pub fw_version: u8,
    /// HW Version.
    pub hw_version: u8,
    /// Load Step (byte 11).
    pub load_step: u8,
    /// Sink Load Characteristics (bytes 13..12).
    pub load_characteristics: u16,
    /// Compliance (byte 14).
    pub compliance: u8,
    /// Touch Temp (byte 15).
    pub touch_temp: u8,
    /// Battery Info (byte 16): fixed count in B3…0, hot-swappable slot count in B7…4.
    pub battery_info: u8,
    /// Sink Modes (byte 17), see [`sink_modes`].
    pub sink_modes: u8,
    /// SPR Sink Minimum, Operational and Maximum PDP (bytes 18..20), 0..=100 W.
    pub spr_pdp_w: [u8; 3],
    /// EPR Sink Minimum, Operational and Maximum PDP (bytes 21..23), 0..=240 W.
    pub epr_pdp_w: [u8; 3],
}

impl Default for SinkCapsExtended {
    fn default() -> Self {
        Self {
            // §6.1.5: a product without an assigned VID uses FFFFh:0000h.
            vid: u16::MAX,
            pid: 0,
            xid: 0,
            fw_version: 0,
            hw_version: 0,
            load_step: 0,
            load_characteristics: 0,
            compliance: 0,
            touch_temp: 0,
            battery_info: 0,
            sink_modes: 0,
            spr_pdp_w: [0; 3],
            epr_pdp_w: [0; 3],
        }
    }
}

impl SinkCapsExtended {
    /// Advertised slots in reference order, including empty hot-swappable slots.
    pub fn batteries(&self) -> impl Iterator<Item = BatteryRef> + use<> {
        batteries(self.battery_info)
    }

    /// Allowed field encodings for a local advertisement (§6.1.5, Table 6.70).
    /// The port must additionally check its actual capabilities and PDPs.
    pub const fn valid_encoding(&self) -> bool {
        (self.vid != u16::MAX || self.pid == 0)
            && self.load_step <= 1
            && self.load_characteristics & 0x1f <= MAX_OVERLOAD
            && self.compliance <= 0b111
            && self.touch_temp <= 3
            && self.battery_info & 0xf <= SLOTS_PER_KIND
            && self.battery_info >> 4 <= SLOTS_PER_KIND
            && self.sink_modes <= 0x7f
    }

    /// Encodes the Data Block with SKEDB Version 1.0.
    pub const fn to_bytes(&self) -> [u8; SINK_CAPS_EXTENDED_LEN] {
        let vid = self.vid.to_le_bytes();
        let pid = self.pid.to_le_bytes();
        let xid = self.xid.to_le_bytes();
        let load = self.load_characteristics.to_le_bytes();
        [
            vid[0],
            vid[1],
            pid[0],
            pid[1],
            xid[0],
            xid[1],
            xid[2],
            xid[3],
            self.fw_version,
            self.hw_version,
            SKEDB_VERSION_1_0,
            self.load_step,
            load[0],
            load[1],
            self.compliance,
            self.touch_temp,
            self.battery_info,
            self.sink_modes,
            self.spr_pdp_w[0],
            self.spr_pdp_w[1],
            self.spr_pdp_w[2],
            self.epr_pdp_w[0],
            self.epr_pdp_w[1],
            self.epr_pdp_w[2],
        ]
    }
}

/// Content of the Source Capabilities Extended Data Block a source sends
/// (Table 6.59). The port supplies its PDP ratings when encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LocalSourceCaps {
    /// VID; FFFFh when the vendor has none (section 6.1.5).
    pub vid: u16,
    /// PID; 0000h when VID is FFFFh (section 6.1.5).
    pub pid: u16,
    /// XID; 0 when none.
    pub xid: u32,
    /// FW Version, assigned by the vendor (byte 8).
    pub fw_version: u8,
    /// HW Version, assigned by the vendor (byte 9).
    pub hw_version: u8,
    /// Voltage Regulation (byte 10): tolerated load step rate in B1…0 (0 =
    /// 150 mA/µs, 1 = 500 mA/µs) and size in B2 (0 = 25%, 1 = 90% of IoC).
    pub voltage_regulation: u8,
    /// Holdup Time (byte 11): how long the output stays in regulation after AC
    /// is removed, in ms. At least 3 ms is recommended; 0 when not supported.
    pub holdup_time_ms: u8,
    /// Compliance (byte 12): B0 LPS, B1 PS1, B2 PS2.
    pub compliance: u8,
    /// Touch Current (byte 13): B0 low touch current (§6.5.2.1), B1 ground pin
    /// supported, B2 ground pin intended for protective earth.
    pub touch_current: u8,
    /// Peak Current 1 to 3 (bytes 14..19): overload in 10% steps in B4…0 (up to
    /// 25), period in 20 ms steps in B10…5, duty cycle in 5% steps in B14…11
    /// and an extra 5% VBUS droop in B15. 0 for an unused entry (§6.5.2.2).
    pub peak_currents: [u16; 3],
    /// Touch Temp (byte 20): 0 = IEC 60950-1, 1 or 2 = IEC 62368-1 TS1 or TS2.
    pub touch_temp: u8,
    /// Source Inputs (byte 21): B0 external supply present, B1 that supply is
    /// unconstrained (only with B0), B2 internal battery present.
    pub source_inputs: u8,
    /// Battery Info (byte 22): fixed count in B3…0, hot-swappable slot count in B7…4.
    pub battery_info: u8,
}

impl Default for LocalSourceCaps {
    fn default() -> Self {
        Self {
            // §6.1.5: a product without an assigned VID uses FFFFh:0000h.
            vid: u16::MAX,
            pid: 0,
            xid: 0,
            fw_version: 0,
            hw_version: 0,
            voltage_regulation: 0,
            holdup_time_ms: 0,
            compliance: 0,
            touch_current: 0,
            peak_currents: [0; 3],
            touch_temp: 0,
            source_inputs: 0,
            battery_info: 0,
        }
    }
}

impl LocalSourceCaps {
    /// Advertised slots in reference order, including empty hot-swappable slots.
    pub fn batteries(&self) -> impl Iterator<Item = BatteryRef> + use<> {
        batteries(self.battery_info)
    }

    /// Allowed field encodings for a local advertisement (§6.1.5, Table 6.59).
    /// The port must additionally check its actual capabilities.
    pub const fn valid_encoding(&self) -> bool {
        // Overload of at most 250%. An entry without overload is unused, and
        // unused entries are all zero (§6.5.2.2).
        const fn peak(raw: u16) -> bool {
            raw & 0x1f <= MAX_OVERLOAD && (raw & 0x1f != 0 || raw == 0)
        }
        let [peak1, peak2, peak3] = self.peak_currents;
        (self.vid != u16::MAX || self.pid == 0)
            && self.voltage_regulation & !0b101 == 0 // load step codes 2 and 3 are invalid
            && self.compliance <= 0b111
            && self.touch_current <= 0b111
            && peak(peak1)
            && peak(peak2)
            && peak(peak3)
            && self.touch_temp <= 2
            && self.source_inputs <= 0b111
            && self.source_inputs & 0b11 != 0b10 // B1 is reserved without B0
            && self.battery_info & 0xf <= SLOTS_PER_KIND
            && self.battery_info >> 4 <= SLOTS_PER_KIND
    }

    /// Encodes the Data Block. The PDP Ratings are in watts, rounded down (note
    /// under Table 6.59) and limited here to the valid 100 W and 240 W. Pass an
    /// EPR rating of 0 for an SPR source.
    pub const fn to_bytes(&self, spr_pdp_w: u8, epr_pdp_w: u8) -> [u8; SOURCE_CAPS_EXTENDED_LEN] {
        let vid = self.vid.to_le_bytes();
        let pid = self.pid.to_le_bytes();
        let xid = self.xid.to_le_bytes();
        let [peak1, peak2, peak3] = self.peak_currents;
        let (peak1, peak2, peak3) = (
            peak1.to_le_bytes(),
            peak2.to_le_bytes(),
            peak3.to_le_bytes(),
        );
        [
            vid[0],
            vid[1],
            pid[0],
            pid[1],
            xid[0],
            xid[1],
            xid[2],
            xid[3],
            self.fw_version,
            self.hw_version,
            self.voltage_regulation,
            self.holdup_time_ms,
            self.compliance,
            self.touch_current,
            peak1[0],
            peak1[1],
            peak2[0],
            peak2[1],
            peak3[0],
            peak3[1],
            self.touch_temp,
            self.source_inputs,
            self.battery_info,
            if spr_pdp_w < 100 { spr_pdp_w } else { 100 },
            if epr_pdp_w < 240 { epr_pdp_w } else { 240 },
        ]
    }
}
