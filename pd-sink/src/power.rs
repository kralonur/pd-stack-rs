//! Capability lists and checked construction of Request and EPR_Request.

use core::ops::RangeInclusive;
use pd_message::message::Objects;
use pd_message::pdo::{FrsCurrent, SinkFixed, SinkPdo, SourceFixed, SourcePdo, SprAvs};
use pd_message::rdo::{
    APDO_CURRENT_UNIT_MA, FIXED_CURRENT_UNIT_MA, ObjectPosition, Rdo, RequestFlags,
};
use pd_message::status::{SINK_CAPS_EXTENDED_LEN, SinkCapsExtended, sink_modes};
use pd_message::units::{Milliamps, Millivolts, Milliwatts};
use pd_message::{MAX_DATA_OBJECTS, OBJECT_LEN, SpecRevision};
use pd_protocol::{EprBlock, MAX_PDOS, Mode};

/// Required first fixed supply (Tables 6.8 and 6.9).
const DEFAULT_VOLTAGE: Millivolts = Millivolts(5_000);
/// Upper limit of fixed SPR supplies and the second SPR AVS range (Table 6.15).
const SPR_MAX: Millivolts = Millivolts(20_000);
/// SPR AVS starts at 9 V and changes current range above 15 V (Table 6.15).
const AVS_START: Millivolts = Millivolts(9_000);
const AVS_SPLIT: Millivolts = Millivolts(15_000);
/// EPR fixed voltages and EPR AVS maximum voltages (Table 6.16, §6.5.18).
const EPR_VOLTAGES: [u32; 3] = [28_000, 36_000, 48_000];
/// Table 6.12 minimum source variable voltage and §3.2.5.1 fixed tolerance,
/// expressed as percentages of the corresponding maximum/nominal voltage.
const VARIABLE_MIN_PERCENT: u32 = 80;
const FIXED_MAX_PERCENT: u32 = 105;
/// Maximum permitted cable current, in mA (§3.2.5).
const MAX_CURRENT: Milliamps = Milliamps(5_000);
/// iPpsCLMin, Table 4.7. The source must reject a lower set point.
const PPS_MIN_CURRENT: Milliamps = Milliamps(1_000);
/// iPpsCLLoadStep (§4.2.7, Table 4.8).
const PPS_MAX_STEP: Milliamps = Milliamps(500);
/// Positive vAvsSmallStep and vPpsSmallStep limits (Table 4.7).
const AVS_SMALL_STEP: Millivolts = Millivolts(1_000);
const PPS_SMALL_STEP: Millivolts = Millivolts(500);
/// iSnkStdby (Table 4.8) and the PD 2.0 pSnkStdby limit (§7.2.3).
const STANDBY_CURRENT: Milliamps = Milliamps(500);
const LEGACY_STANDBY_POWER: Milliwatts = Milliwatts(2_500);
/// The deprecated 3.3 V source minimum is still recognizable (Table 6.13).
/// New sink requests are limited to 5 V and up (Table 6.14), unless the
/// application insists with [`Demand::LegacyPps`].
const LEGACY_PPS_MIN: Millivolts = Millivolts(3_300);
/// Permitted PPS maximum voltages in mV (Table 6.13).
const PPS_MAXIMA: [u32; 3] = [11_000, 16_000, 21_000];
/// Maximum SPR and EPR sink PDP in watts (Table 6.70).
const SPR_WATTS: u8 = 100;
const EPR_WATTS: u8 = 240;

/// Local, static descriptions. `spr` starts with the required 5 V fixed PDO.
/// Supply only the actual EPR objects in `epr`; padding is automatic. Leave it
/// empty to disable EPR. PDP arrays are `[minimum, operational, maximum]` in W.
/// Advertise fixed batteries and hot-swappable slots in `extended.battery_info`.
///
/// A source may withhold PPS and AVS from a sink that does not claim them in
/// `extended.sink_modes` (§§3.2.4, 3.2.5.2). PPS in `spr` and AVS in `epr`
/// claim support automatically. SPR AVS has no sink PDO: a sink that uses it
/// without EPR must set [`sink_modes::AVS`] itself.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    pub spr: &'a [SinkPdo],
    pub epr: &'a [SinkPdo],
    pub extended: SinkCapsExtended,
    pub no_usb_suspend: bool,
}

// Compare in microwatts: a 50 mV × 10 mA step can be less than one mW.
fn within_power(v: Millivolts, i: Milliamps, limit: Milliwatts) -> bool {
    u64::from(v.0) * u64::from(i.0) <= u64::from(limit.0) * 1_000
}

// A range contract accepts every voltage in the PDO, including the
// minimum. Never treat 0 V (no supply) as an operating point.
fn valid_range(min: Millivolts, max: Millivolts) -> bool {
    min.0 != 0 && min <= max
}

fn spr_avs_limit(pdo: SprAvs, voltage: Millivolts) -> Milliamps {
    if voltage <= AVS_SPLIT {
        pdo.max_current_15v()
    } else {
        pdo.max_current_20v()
    }
}

impl Config<'_> {
    fn max_pdp(&self, mode: Mode) -> Milliwatts {
        let watts = match mode {
            Mode::Spr => self.extended.spr_pdp_w[2],
            Mode::Epr => self.extended.epr_pdp_w[2],
        };
        Milliwatts(u32::from(watts) * 1_000)
    }

    /// The first object, if everything fits together. `dual` allows what only a
    /// dual-role port may claim.
    pub(crate) fn validate(&self, dual: bool) -> Option<SinkFixed> {
        let SinkPdo::Fixed(first) = *self.spr.first()? else {
            return None;
        };
        if self.spr.len() > MAX_DATA_OBJECTS
            || self.epr.len() > MAX_PDOS - MAX_DATA_OBJECTS
            || self
                .spr
                .iter()
                .chain(self.epr)
                .enumerate()
                .any(|(i, p)| !p.valid_encoding(i == 0))
            || first.voltage() != DEFAULT_VOLTAGE
            || first.dual_role_power() != dual
            || first.frs_current() != FrsCurrent::NotSupported && !dual
            || !self.extended.valid_encoding()
            || !self.extended.spr_pdp_w.is_sorted()
            || self.extended.spr_pdp_w[2] > SPR_WATTS
            || !self.extended.epr_pdp_w.is_sorted()
            || self.extended.epr_pdp_w[2] > EPR_WATTS
            || self.epr.is_empty() != (self.extended.epr_pdp_w[2] == 0)
        {
            return None;
        }
        let spr = self.max_pdp(Mode::Spr);
        let epr = self.max_pdp(Mode::Epr);
        // The SPR fixed PDOs are also advertised in EPR Mode (§§3.4, 6.5.19).
        let fixed_limit = if self.epr.is_empty() {
            spr
        } else {
            spr.min(epr)
        };
        let mut previous = None;
        for pdo in self.spr {
            // Strictly increasing type and voltage keys (§§6.4.1.1–2).
            let key = match *pdo {
                SinkPdo::Fixed(p)
                    if p.is_valid()
                        && (DEFAULT_VOLTAGE..=SPR_MAX).contains(&p.voltage())
                        && within_power(p.voltage(), p.operational_current(), fixed_limit) =>
                {
                    (0, p.voltage())
                }
                SinkPdo::Battery(p)
                    if p.is_valid()
                        && valid_range(p.min_voltage(), p.max_voltage())
                        && p.max_voltage() <= SPR_MAX
                        && p.max_power() <= spr =>
                {
                    (1, p.min_voltage())
                }
                SinkPdo::Variable(p)
                    if p.is_valid()
                        && valid_range(p.min_voltage(), p.max_voltage())
                        && p.max_voltage() <= SPR_MAX =>
                {
                    (2, p.min_voltage())
                }
                SinkPdo::Pps(p)
                    if p.is_valid()
                        && p.min_voltage() >= DEFAULT_VOLTAGE
                        && p.min_voltage() <= p.max_voltage()
                        && p.max_voltage().0 <= PPS_MAXIMA[2] =>
                {
                    (3, p.max_voltage())
                }
                _ => return None,
            };
            if previous.is_some_and(|last| last >= key) {
                return None;
            }
            previous = Some(key);
        }
        // Exactly one trailing AVS APDO after any fixed supplies (§§6.5.18–19).
        if let Some((last, fixed)) = self.epr.split_last() {
            let SinkPdo::EprAvs(p) = *last else {
                return None;
            };
            if !p.is_valid()
                || p.sink_min_voltage() < AVS_SPLIT
                || p.sink_min_voltage() > p.max_voltage()
                || p.max_voltage().0 > EPR_VOLTAGES[2]
                || p.power() > epr
            {
                return None;
            }
            let mut previous = SPR_MAX;
            for pdo in fixed {
                let SinkPdo::Fixed(p) = *pdo else { return None };
                if !p.is_valid()
                    || !EPR_VOLTAGES.contains(&p.voltage().0)
                    || p.voltage() <= previous
                    || !within_power(p.voltage(), p.operational_current(), epr)
                {
                    return None;
                }
                previous = p.voltage();
            }
        }
        Some(first)
    }

    /// Sink_Capabilities. PD 2.0 has no PPS.
    pub(crate) fn capabilities(&self, revision: SpecRevision) -> Objects {
        let mut words = [0; MAX_DATA_OBJECTS];
        let usable =
            |pdo: &&SinkPdo| revision == SpecRevision::Rev3 || !matches!(pdo, SinkPdo::Pps(_));
        let mut count = 0;
        for (word, pdo) in words.iter_mut().zip(self.spr.iter().filter(usable)) {
            *word = pdo.raw();
            count += 1;
        }
        Objects::new(&words[..count]).unwrap_or_default()
    }

    /// Sink_Capabilities_Extended, with Sink Modes B0 and B5 (Table 6.70)
    /// never contradicting the advertised APDOs.
    pub(crate) fn extended_block(&self) -> [u8; SINK_CAPS_EXTENDED_LEN] {
        let mut extended = self.extended;
        if self.spr.iter().any(|pdo| matches!(pdo, SinkPdo::Pps(_))) {
            extended.sink_modes |= sink_modes::PPS_CHARGING;
        }
        // Every EPR list ends in an AVS APDO, see `validate`.
        if !self.epr.is_empty() {
            extended.sink_modes |= sink_modes::AVS;
        }
        extended.to_bytes()
    }

    pub(crate) fn epr_block(&self) -> EprBlock {
        let mut bytes = [0; MAX_PDOS * OBJECT_LEN];
        let objects = bytes.as_chunks_mut::<OBJECT_LEN>().0;
        for (slots, pdos) in [(0, self.spr), (MAX_DATA_OBJECTS, self.epr)] {
            for (slot, pdo) in objects[slots..].iter_mut().zip(pdos) {
                *slot = pdo.raw().to_le_bytes();
            }
        }
        (bytes, (MAX_DATA_OBJECTS + self.epr.len()) * OBJECT_LEN)
    }
}

/// The requested operating point. Variable and battery requests accept the
/// *entire* voltage range of their PDO, not a selected output voltage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Demand {
    Fixed(Milliamps),
    Variable(Milliamps),
    Battery(Milliwatts),
    Pps(Millivolts, Milliamps),
    /// Like [`Self::Pps`], but takes the range of an older source as it is: below
    /// 5 V, or up to a maximum that PD 3.3 does not know, such as 5.9 V. A new
    /// sink should not depend on that (Tables 6.13–14).
    LegacyPps(Millivolts, Milliamps),
    Avs(Millivolts, Milliamps),
}

/// Additional load ceiling during a voltage transition. The old contract
/// still applies; standby never authorizes increasing the load.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Standby {
    /// PD 3.x limits current (Table 4.8).
    Current(Milliamps),
    /// PD 2.0 limits power, including for downward transitions (§7.2.3).
    Power(Milliwatts),
}

/// An RDO bound to its source offer. Only [`Capabilities`] can create it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    mode: Mode,
    pdo: SourcePdo,
    rdo: Rdo,
}

impl Request {
    pub fn mode(self) -> Mode {
        self.mode
    }
    pub fn pdo(self) -> SourcePdo {
        self.pdo
    }
    pub fn rdo(self) -> Rdo {
        self.rdo
    }

    /// Requested nominal voltage, not a measurement. Variable and battery
    /// contracts accept a range rather than selecting a voltage.
    pub fn voltage(self) -> Option<Millivolts> {
        match self.pdo {
            SourcePdo::Fixed(p) => Some(p.voltage()),
            SourcePdo::Pps(_) => Some(self.rdo.pps_voltage()),
            SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => Some(self.rdo.avs_voltage()),
            _ => None,
        }
    }

    /// Operating current in the RDO. Battery contracts specify power instead.
    pub fn current(self) -> Option<Milliamps> {
        match self.pdo {
            SourcePdo::Fixed(_) | SourcePdo::Variable(_) => Some(self.rdo.fixed_current()),
            SourcePdo::Pps(_) | SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => {
                Some(self.rdo.apdo_current())
            }
            _ => None,
        }
    }

    /// Table 4.6 is asymmetric: when leaving AVS or PPS, the *old*
    /// supply determines the small-step threshold. Start at default 5 V.
    pub(crate) fn standby_from(
        self,
        previous: Option<Self>,
        revision: SpecRevision,
    ) -> Option<Standby> {
        let limit = match revision {
            SpecRevision::Rev2 => Standby::Power(LEGACY_STANDBY_POWER),
            SpecRevision::Rev3 => Standby::Current(STANDBY_CURRENT),
        };
        let old = previous.map_or(Some(DEFAULT_VOLTAGE), Self::voltage);
        let (Some(old), Some(new)) = (old, self.voltage()) else {
            // A range supply can change voltage without changing the RDO.
            return Some(limit);
        };
        if revision == SpecRevision::Rev2 {
            return (old != new).then_some(limit);
        }
        // The PPS exception requires the same APDO, not just the same slot.
        if matches!(self.pdo, SourcePdo::Pps(_))
            && previous
                .is_some_and(|p| p.pdo == self.pdo && p.rdo.position() == self.rdo.position())
        {
            return None;
        }
        let supply = match previous.map(Self::pdo) {
            None | Some(SourcePdo::Fixed(_)) => self.pdo,
            Some(pdo) => pdo,
        };
        let step = match supply {
            SourcePdo::Pps(_) => PPS_SMALL_STEP,
            SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => AVS_SMALL_STEP,
            _ => Millivolts(0),
        };
        (new.0 > old.0 + step.0).then_some(limit)
    }

    /// Check the PPS current step against the active contract. Conservatively
    /// assume current limiting even without PPS status (§4.2.7).
    pub fn valid_step_from(self, previous: Self) -> bool {
        !matches!(
            (self.pdo, previous.pdo),
            (SourcePdo::Pps(_), SourcePdo::Pps(_))
        ) || self
            .rdo
            .apdo_current()
            .0
            .abs_diff(previous.rdo.apdo_current().0)
            <= PPS_MAX_STEP.0
    }

    /// EPR exit retains the SPR operating point, not an EPR contract that
    /// could satisfy a later entry (§§7.30.7.1, 9.2.4.5).
    pub(crate) fn after_epr_exit(self) -> Self {
        debug_assert!(self.spr_object());
        Self {
            mode: Mode::Spr,
            ..self
        }
    }

    pub(crate) fn spr_object(self) -> bool {
        self.rdo.position().is_some_and(|pos| !pos.is_epr())
    }
}

/// Latest source offer. Iteration skips EPR padding without renumbering PDOs.
#[derive(Debug, Clone, Copy)]
pub struct Capabilities {
    mode: Mode,
    revision: SpecRevision,
    raw: [u32; MAX_PDOS],
    flags: RequestFlags,
    max_pdp: Milliwatts,
}

impl Capabilities {
    pub(crate) const NONE: Self = Self {
        mode: Mode::Spr,
        revision: SpecRevision::Rev2,
        raw: [0; MAX_PDOS],
        flags: RequestFlags {
            capability_mismatch: false,
            usb_communications_capable: false,
            no_usb_suspend: false,
            unchunked_extended_messages: false,
            epr_capable: false,
        },
        max_pdp: Milliwatts(0),
    };

    pub(crate) fn new(
        mode: Mode,
        revision: SpecRevision,
        raw: [u32; MAX_PDOS],
        config: &Config<'_>,
        first: SinkFixed,
        supports_unchunked: bool,
    ) -> Option<Self> {
        let SourcePdo::Fixed(default) = SourcePdo::from_raw(raw[0]) else {
            return None;
        };
        if !default.is_vsafe5v() || !default.is_valid() {
            return None;
        }
        let flags = RequestFlags {
            epr_capable: !config.epr.is_empty() && revision == SpecRevision::Rev3,
            usb_communications_capable: first.usb_communications_capable(),
            unchunked_extended_messages: supports_unchunked && revision == SpecRevision::Rev3,
            no_usb_suspend: config.no_usb_suspend,
            ..RequestFlags::default()
        };
        Some(Self {
            mode,
            revision,
            raw,
            flags,
            max_pdp: config.max_pdp(mode),
        })
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }
    pub fn revision(&self) -> SpecRevision {
        self.revision
    }
    pub fn epr_capable(&self) -> bool {
        self.flags.epr_capable && SourceFixed(self.raw[0]).epr_capable()
    }

    /// The source could also be a sink (Table 6.8, bit 29).
    pub(crate) fn dual_role_power(&self) -> bool {
        SourceFixed(self.raw[0]).dual_role_power()
    }

    /// Both endpoints must advertise support in the initial exchange (Table 6.58).
    pub(crate) fn unchunked(&self) -> bool {
        self.flags.unchunked_extended_messages
            && SourceFixed(self.raw[0]).unchunked_extended_messages()
    }

    pub fn offers(&self) -> impl Iterator<Item = (ObjectPosition, SourcePdo)> + '_ {
        SourcePdo::list(&self.raw)
    }

    // §3.2.5.1 restricts what a 3.3 source may advertise. The wire revision
    // does not distinguish earlier 3.x sources, which can offer e.g. 12 V.
    fn valid_spr_fixed(v: Millivolts) -> bool {
        (DEFAULT_VOLTAGE..=SPR_MAX).contains(&v)
    }

    fn spr_fixed(&self) -> impl Iterator<Item = SourceFixed> + '_ {
        self.raw[..MAX_DATA_OBJECTS]
            .iter()
            .filter_map(|&word| match SourcePdo::from_raw(word) {
                SourcePdo::Fixed(p) if p.is_valid() && Self::valid_spr_fixed(p.voltage()) => {
                    Some(p)
                }
                _ => None,
            })
    }

    // Variable and battery offers may include fixed supply tolerance (§3.2.5.1).
    fn valid_range_max(&self, max: Millivolts) -> bool {
        self.spr_fixed()
            .any(|p| max.0 * 100 <= p.voltage().0 * FIXED_MAX_PERCENT)
    }

    /// Select the highest fixed voltage in the inclusive range that can
    /// supply exactly `current` within the sink PDP. Never reduce current
    /// or substitute an adjustable supply. The load must tolerate every
    /// voltage in the range, including any legacy or EPR rails.
    pub fn highest_fixed(
        &self,
        voltages: RangeInclusive<Millivolts>,
        current: Milliamps,
        mismatch: bool,
    ) -> Option<Request> {
        self.offers()
            .filter(
                |(_, pdo)| matches!(pdo, SourcePdo::Fixed(p) if voltages.contains(&p.voltage())),
            )
            .filter_map(|(pos, _)| self.request(pos, Demand::Fixed(current), mismatch))
            .max_by_key(|request| request.voltage())
    }

    /// Select a positive current at exactly `voltage` for a fixed, PPS or AVS
    /// object. Round down to an RDO step within the caller's ceiling, the
    /// advertised supply and the sink PDP. Never round voltage or change slots.
    /// A power-limited PPS source may deliver less than the requested current.
    /// For a change, also check [`Request::valid_step_from`] before submitting.
    pub fn request_up_to(
        &self,
        position: ObjectPosition,
        voltage: Millivolts,
        ceiling: Milliamps,
        mismatch: bool,
    ) -> Option<Request> {
        // PDPs are at most 240 W; convert mW to µW before dividing by mV.
        let by_power = |p: Milliwatts| (p.0 * 1_000).checked_div(voltage.0).map(Milliamps);
        let budget = ceiling.min(by_power(self.max_pdp)?);
        let round = |limit: Milliamps, step| Milliamps(budget.min(limit).0 / step * step);
        let demand = match SourcePdo::from_raw(self.raw[position.index()]) {
            SourcePdo::Fixed(p) if p.voltage() == voltage => {
                let current = round(p.max_current(), FIXED_CURRENT_UNIT_MA);
                // Zero means self-powered and must be explicitly requested.
                if current.0 == 0 {
                    return None;
                }
                Demand::Fixed(current)
            }
            SourcePdo::Pps(p) => Demand::Pps(voltage, round(p.max_current(), APDO_CURRENT_UNIT_MA)),
            SourcePdo::SprAvs(p) => Demand::Avs(
                voltage,
                round(spr_avs_limit(p, voltage), APDO_CURRENT_UNIT_MA),
            ),
            SourcePdo::EprAvs(p) => Demand::Avs(
                voltage,
                round(MAX_CURRENT.min(by_power(p.power())?), APDO_CURRENT_UNIT_MA),
            ),
            _ => return None,
        };
        self.request(position, demand, mismatch)
    }

    /// Rejects incompatible layouts, unavailable positions, invalid voltages,
    /// over-current, excess sink power (§3.4) and values that would truncate
    /// in the RDO (Tables 6.19–22).
    /// The caller still decides what is safe for its own hardware and load.
    pub fn request(
        &self,
        position: ObjectPosition,
        demand: Demand,
        mismatch: bool,
    ) -> Option<Request> {
        let raw = *self.raw.get(position.index())?;
        if raw == 0 || (position.is_epr() && self.mode != Mode::Epr) {
            return None;
        }
        // A self-powered sink requests zero current on the first 5 V PDO,
        // not an arbitrary higher-voltage supply (§3.4.2).
        if position.index() != 0
            && matches!(
                demand,
                Demand::Fixed(Milliamps(0))
                    | Demand::Variable(Milliamps(0))
                    | Demand::Battery(Milliwatts(0))
                    | Demand::Avs(_, Milliamps(0))
            )
        {
            return None;
        }
        let pdo = SourcePdo::from_raw(raw);
        let flags = RequestFlags {
            capability_mismatch: mismatch,
            ..self.flags
        };
        let rev3 = self.revision == SpecRevision::Rev3;
        let rdo = match (pdo, demand) {
            (SourcePdo::Fixed(p), Demand::Fixed(i)) if p.is_valid() && i <= p.max_current() => {
                let valid = if position.is_epr() {
                    EPR_VOLTAGES.contains(&p.voltage().0)
                } else {
                    Self::valid_spr_fixed(p.voltage())
                };
                if !valid || !within_power(p.voltage(), i, self.max_pdp) {
                    return None;
                }
                let rdo = Rdo::fixed(position, i, flags);
                (rdo.fixed_current() == i).then_some(rdo)?
            }
            (SourcePdo::Variable(p), Demand::Variable(i))
                if !position.is_epr()
                    && p.is_valid()
                    && valid_range(p.min_voltage(), p.max_voltage())
                    && (!rev3
                        || p.min_voltage().0 * 100 >= p.max_voltage().0 * VARIABLE_MIN_PERCENT)
                    && self.valid_range_max(p.max_voltage())
                    && i <= p.max_current()
                    && within_power(p.max_voltage(), i, self.max_pdp) =>
            {
                let rdo = Rdo::fixed(position, i, flags);
                (rdo.fixed_current() == i).then_some(rdo)?
            }
            (SourcePdo::Battery(p), Demand::Battery(w))
                if !position.is_epr()
                    && p.is_valid()
                    && valid_range(p.min_voltage(), p.max_voltage())
                    && self.valid_range_max(p.max_voltage())
                    // The Battery RDO sets watts, not amps. The same power
                    // requires the most current at the low end (§7.9.1.1).
                    && w <= p.min_voltage().power(MAX_CURRENT)
                    && w <= p.max_power()
                    && w <= self.max_pdp =>
            {
                let rdo = Rdo::battery(position, w, flags);
                (rdo.battery_power() == w).then_some(rdo)?
            }
            (SourcePdo::Pps(p), Demand::Pps(v, i) | Demand::LegacyPps(v, i))
                if rev3
                    && !position.is_epr()
                    && p.is_valid()
                    && valid_range(p.min_voltage(), p.max_voltage())
                    && (matches!(demand, Demand::LegacyPps(..))
                        || matches!(p.min_voltage(), LEGACY_PPS_MIN | DEFAULT_VOLTAGE)
                            && PPS_MAXIMA.contains(&p.max_voltage().0)
                            && v >= DEFAULT_VOLTAGE)
                    && (p.min_voltage()..=p.max_voltage()).contains(&v)
                    && (PPS_MIN_CURRENT..=p.max_current()).contains(&i)
                    && within_power(v, i, self.max_pdp) =>
            {
                let rdo = Rdo::pps(position, v, i, flags);
                (rdo.pps_voltage() == v && rdo.apdo_current() == i).then_some(rdo)?
            }
            (_, Demand::Avs(v, i))
                if rev3 && i <= MAX_CURRENT && within_power(v, i, self.max_pdp) =>
            {
                let valid = match pdo {
                    SourcePdo::SprAvs(p)
                        if !position.is_epr()
                            && p.is_valid()
                            && (AVS_START..=SPR_MAX).contains(&v) =>
                    {
                        let limit = spr_avs_limit(p, v);
                        // Both ranges must match the fixed PDOs (Table 6.15).
                        let fixed_current = |voltage| {
                            self.spr_fixed()
                                .find(|f| f.voltage() == voltage)
                                .map(|f| f.max_current())
                        };
                        limit.0 != 0
                            && i <= limit
                            && fixed_current(AVS_SPLIT) == Some(p.max_current_15v())
                            && fixed_current(SPR_MAX).unwrap_or_default() == p.max_current_20v()
                    }
                    SourcePdo::EprAvs(p) if position.is_epr() && p.is_valid() => {
                        p.source_min_voltage() == AVS_SPLIT
                            && EPR_VOLTAGES.contains(&p.max_voltage().0)
                            && (AVS_SPLIT..=p.max_voltage()).contains(&v)
                            && within_power(v, i, p.power())
                    }
                    _ => false,
                };
                if !valid {
                    return None;
                }
                let rdo = Rdo::avs(position, v, i, flags);
                (rdo.avs_voltage() == v && rdo.apdo_current() == i).then_some(rdo)?
            }
            _ => return None,
        };
        Some(Request {
            mode: self.mode,
            pdo,
            rdo,
        })
    }

    pub(crate) fn contains(&self, request: Request) -> bool {
        // A cached selection can outlive a change to local PDP or other fixed offers.
        let rdo = request.rdo;
        let demand = match request.pdo {
            SourcePdo::Fixed(_) => Demand::Fixed(rdo.fixed_current()),
            SourcePdo::Variable(_) => Demand::Variable(rdo.fixed_current()),
            SourcePdo::Battery(_) => Demand::Battery(rdo.battery_power()),
            // Whoever built the request has decided about voltages below 5 V.
            SourcePdo::Pps(_) => Demand::LegacyPps(rdo.pps_voltage(), rdo.apdo_current()),
            SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => {
                Demand::Avs(rdo.avs_voltage(), rdo.apdo_current())
            }
            SourcePdo::Invalid(_) => return false,
        };
        rdo.position().is_some_and(|pos| {
            self.request(pos, demand, rdo.flags().capability_mismatch) == Some(request)
        })
    }

    pub(crate) fn fallback(&self, first: SinkFixed) -> Option<Request> {
        let current = first
            .operational_current()
            .min(SourceFixed(self.raw[0]).max_current());
        self.request(ObjectPosition::from_index(0)?, Demand::Fixed(current), true)
    }
}
