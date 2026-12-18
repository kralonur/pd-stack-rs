//! What a source may advertise and which requests fit it
//! (R3.3 V1.0, §§3.2, 3.3, 6.4.1, 6.4.2, 6.5.18 and 7.9).

use core::cmp::Ordering;
use embassy_time::Duration;
use pd_message::pdo::{
    Battery, EprAvs, PeakCurrent, Pps, SourceFixed, SourcePdo, SprAvs, Variable,
};
use pd_message::rdo::{AVS_VOLTAGE_STEP_MV, FIXED_CURRENT_UNIT_MA, Rdo};
use pd_message::status::{LocalSourceCaps, SourceInfo};
use pd_message::units::{Milliamps, Millivolts, Milliwatts};
use pd_message::{MAX_DATA_OBJECTS, OBJECT_LEN, SpecRevision};
use pd_protocol::{MAX_PDOS, Mode};

/// Required first fixed supply (Table 6.8).
const DEFAULT_VOLTAGE: Millivolts = Millivolts(5_000);
/// Highest optional fixed voltage (§3.2.5.1) and the start of SPR AVS (Table 4.3).
const NINE_VOLTS: Millivolts = Millivolts(9_000);
/// SPR AVS changes current range here and EPR AVS starts here (Tables 6.15, 6.16).
const AVS_SPLIT: Millivolts = Millivolts(15_000);
/// Upper limit of fixed SPR supplies and SPR AVS.
const SPR_MAX: Millivolts = Millivolts(20_000);
/// Table 6.12 minimum variable voltage and §3.2.5.1 fixed tolerance, as
/// percentages of the maximum and nominal voltage.
const VARIABLE_MIN_PERCENT: u32 = 80;
const FIXED_MAX_PERCENT: u32 = 105;
/// Every cable carries 3 A, and none more than 5 A (§8.6.1.2.2).
const BASE_CURRENT: Milliamps = Milliamps(3_000);
const MAX_CURRENT: Milliamps = Milliamps(5_000);
/// iPpsCLMin, Table 4.7. A lower set point must be rejected (§4.1.3.2.2), and a
/// PPS supply that cannot reach it is not offered (Table 3.5, note 1).
const PPS_MIN_CURRENT: Milliamps = Milliamps(1_000);
/// Smallest PDP in Tables 3.1 and 3.2.
const MIN_PDP: Milliwatts = Milliwatts(500);
/// Table 3.7 has no EPR supplies for this present PDP and below.
const NO_EPR_PDP: Milliwatts = Milliwatts(7_500);
/// Largest PDP in SPR and EPR Mode. An EPR port starts where SPR ends (§3.2.5.3).
const SPR_PDP: Milliwatts = Milliwatts(100_000);
const EPR_PDP: Milliwatts = Milliwatts(240_000);
/// Resolution of the PDPs in SIDO2 (Table 6.30).
const PDP_STEP_MW: u32 = 500;

/// vAvsSmallStep and vPpsSmallStep (Table 4.7), in either direction.
const AVS_SMALL_STEP: Millivolts = Millivolts(1_000);
const PPS_SMALL_STEP: Millivolts = Millivolts(500);
/// tSrcTransition: at least 25 ms, and at most 35 ms in PD 2.0. One more
/// millisecond than the minimum covers the resolution of the time driver.
const SRC_TRANSITION: Duration = Duration::from_millis(26);
/// tSrcTransReq (Table 4.7).
const SPR_TRANSITION: Duration = Duration::from_millis(325);
const EPR_TRANSITION: Duration = Duration::from_millis(760);
/// tAvsSrcTransSmall, tPpsSrcTransSmall, tPpsSrcTransLarge, tPpsCLProgramSettle.
const AVS_SMALL: Duration = Duration::from_millis(50);
const PPS_SMALL: Duration = Duration::from_millis(25);
const PPS_LARGE: Duration = Duration::from_millis(275);
const PPS_CURRENT: Duration = Duration::from_millis(250);

/// A fixed supply of Tables 3.1 and 3.6.
struct Level {
    voltage: Millivolts,
    /// Needs a port with a larger maximum PDP than this.
    above: Milliwatts,
    /// The required current is PDP / voltage up to this limit.
    cap: Milliamps,
}

const fn level(volts: u32, above_w: u32, cap: Milliamps) -> Level {
    Level {
        voltage: Millivolts(volts * 1_000),
        above: Milliwatts(above_w * 1_000),
        cap,
    }
}

const SPR_LEVELS: [Level; 4] = [
    level(5, 0, BASE_CURRENT),
    level(9, 15, BASE_CURRENT),
    level(15, 27, BASE_CURRENT),
    level(20, 45, MAX_CURRENT),
];
const EPR_LEVELS: [Level; 3] = [
    level(28, 100, MAX_CURRENT),
    level(36, 140, MAX_CURRENT),
    level(48, 180, MAX_CURRENT),
];

/// A PPS supply of Tables 3.4, 3.5 and 4.2.
struct Prog {
    max_voltage: Millivolts,
    /// `voltage` divides the PDP ("Prog Voltage"). In Table 3.4, 9 V and 15 V
    /// Prog require 3 A, and note 5 of Table 3.5 permits that limit.
    level: Level,
    /// Not allowed from this guaranteed PDP on.
    below: Milliwatts,
}

const PROGS: [Prog; 3] = [
    Prog {
        max_voltage: Millivolts(11_000),
        level: level(9, 15, BASE_CURRENT),
        below: Milliwatts(45_000),
    },
    Prog {
        max_voltage: Millivolts(16_000),
        level: level(15, 27, BASE_CURRENT),
        below: Milliwatts(60_000),
    },
    Prog {
        max_voltage: Millivolts(21_000),
        level: level(20, 45, MAX_CURRENT),
        below: Milliwatts(u32::MAX),
    },
];

impl Prog {
    fn of(pdo: Pps) -> Option<&'static Self> {
        PROGS.iter().find(|p| p.max_voltage == pdo.max_voltage())
    }

    /// Table 3.4 keeps 9 V Prog at 45 W, where Table 3.5 drops it.
    fn allowed(&self, maximum: Milliwatts, guaranteed: Milliwatts) -> bool {
        maximum > self.level.above && (guaranteed < self.below || maximum <= Milliwatts(45_000))
    }

    /// The most current that `power` in µW allows, before rounding to 50 mA.
    fn current(&self, power: u64) -> Milliamps {
        let current = power / u64::from(self.level.voltage.0);
        Milliamps(u32::try_from(current).unwrap_or(u32::MAX))
    }
}

// Compare in microwatts: a 50 mV × 10 mA step can be less than one mW.
fn microwatts(v: Millivolts, i: Milliamps) -> u64 {
    u64::from(v.0) * u64::from(i.0)
}

fn fixed(words: &[u32]) -> impl Iterator<Item = SourceFixed> + '_ {
    SourcePdo::list(words).filter_map(|(_, pdo)| match pdo {
        SourcePdo::Fixed(p) => Some(p),
        _ => None,
    })
}

/// Port Reported PDP in µW, before rounding: the largest power of a fixed
/// supply (Table 6.29).
fn reported(words: &[u32]) -> u64 {
    fixed(words)
        .map(|p| microwatts(p.voltage(), p.max_current()))
        .max()
        .unwrap_or(0)
}

/// A fixed supply must not offer more power than one with a higher voltage.
/// Both currents may be off by less than 10 mA, as in Table 3.3 (§3.2.1).
fn power_in_order(low: SourceFixed, high: SourceFixed) -> bool {
    let less = low.max_current().0.saturating_sub(FIXED_CURRENT_UNIT_MA);
    let more = high.max_current().0 + FIXED_CURRENT_UNIT_MA;
    microwatts(low.voltage(), Milliamps(less)) < microwatts(high.voltage(), Milliamps(more))
}

/// Limits of a Variable or Battery supply: 1.05 times the voltage and power of
/// the next higher fixed supply, or of the highest (§3.2.5.1).
fn within_fixed(words: &[u32], voltage: Millivolts, power: u64) -> bool {
    fixed(words)
        .find(|p| p.voltage() >= voltage)
        .or_else(|| fixed(words).last())
        .is_some_and(|p| {
            voltage.0 * 100 <= p.voltage().0 * FIXED_MAX_PERCENT
                && power * 100
                    <= microwatts(p.voltage(), p.max_current()) * u64::from(FIXED_MAX_PERCENT)
        })
}

/// Object type and voltages in the order of §6.4.1.1.
fn order(pdo: &SourcePdo) -> (u8, Millivolts, Millivolts) {
    match pdo {
        SourcePdo::Fixed(p) => (0, p.voltage(), p.voltage()),
        SourcePdo::Battery(p) => (1, p.min_voltage(), p.max_voltage()),
        SourcePdo::Variable(p) => (2, p.min_voltage(), p.max_voltage()),
        SourcePdo::SprAvs(_) => (3, NINE_VOLTS, SPR_MAX),
        SourcePdo::Pps(p) => (4, p.max_voltage(), p.max_voltage()),
        SourcePdo::EprAvs(p) => (5, p.source_min_voltage(), p.max_voltage()),
        SourcePdo::Invalid(_) => (6, Millivolts(0), Millivolts(0)),
    }
}

/// Strictly increasing: one object per type and voltage.
fn ordered(pdos: &[SourcePdo]) -> bool {
    pdos.is_sorted_by(|a, b| order(a) < order(b))
}

/// Use the first free slot. No caller has more objects than slots.
fn push(slots: &mut [u32], pdo: SourcePdo) {
    if let Some(slot) = slots.iter_mut().find(|slot| **slot == 0) {
        *slot = pdo.raw();
    }
}

/// Does the operating point lie within this supply? Capability Mismatch does
/// not widen it. GiveBack, the maximum operating current or power and reserved
/// bits are ignored (Tables 6.19 to 6.22).
fn fits(pdo: SourcePdo, rdo: Rdo) -> bool {
    match pdo {
        SourcePdo::Fixed(p) => rdo.fixed_current() <= p.max_current(),
        SourcePdo::Variable(p) => rdo.fixed_current() <= p.max_current(),
        SourcePdo::Battery(p) => rdo.battery_power() <= p.max_power(),
        SourcePdo::Pps(p) => {
            (p.min_voltage()..=p.max_voltage()).contains(&rdo.pps_voltage())
                && (PPS_MIN_CURRENT..=p.max_current()).contains(&rdo.apdo_current())
        }
        SourcePdo::SprAvs(p) => {
            let (low, high) = (p.max_current_15v(), p.max_current_20v());
            // Table 3.1, note 2: 15.0 V belongs to both ranges.
            let limit = match rdo.avs_voltage().cmp(&AVS_SPLIT) {
                Ordering::Less => low,
                Ordering::Equal => low.max(high),
                Ordering::Greater => high,
            };
            avs_voltage(rdo, NINE_VOLTS, SPR_MAX) && limit.0 != 0 && rdo.apdo_current() <= limit
        }
        SourcePdo::EprAvs(p) => {
            avs_voltage(rdo, p.source_min_voltage(), p.max_voltage())
                && rdo.apdo_current() <= MAX_CURRENT
                && microwatts(rdo.avs_voltage(), rdo.apdo_current())
                    <= u64::from(p.power().0) * 1_000
        }
        SourcePdo::Invalid(_) => false,
    }
}

/// AVS voltages are multiples of vAvsStep (Table 6.22).
fn avs_voltage(rdo: Rdo, min: Millivolts, max: Millivolts) -> bool {
    let voltage = rdo.avs_voltage();
    (min..=max).contains(&voltage) && voltage.0.is_multiple_of(AVS_VOLTAGE_STEP_MV)
}

/// How the cable behind this attachment is rated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableConnection {
    /// Ra was detected: supply VCONN and ask the plug for its rating. Until it
    /// answers, the offer stays within 3 A.
    Marked,
    /// No Ra: a cable without electronics, limited to 3 A and SPR.
    Unmarked,
    /// The cable is part of this product; its rating needs no discovery.
    Captive { max_current: Milliamps, epr: bool },
}

/// Static description of the port for one attachment.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Port Maximum PDP: the most this port ever provides.
    pub maximum_pdp: Milliwatts,
    /// Port Guaranteed PDP. Equal to the maximum for a Guaranteed Capability
    /// Port, lower for a Managed Capability Port that shares power (§3.2).
    pub guaranteed_pdp: Milliwatts,
    /// Dynamic Power Source (Table 6.30). Requires a Managed Capability Port.
    pub dynamic_power: bool,
    /// Support EPR Mode. Requires a maximum PDP of at least 100 W and either a
    /// PHY that can source VCONN or a captive EPR cable.
    pub epr: bool,
    pub cable: CableConnection,
    pub usb_communications: bool,
    /// The port can change between DFP and UFP. Requires a PHY with
    /// `DATA_ROLE_SWAP`; see also `Policy::accept_data_role_swap`.
    pub dual_role_data: bool,
    /// The port can also be a sink. Run it with `pd-drp`; [`run`](crate::run)
    /// is for ports that are always the source.
    pub dual_role_power: bool,
    pub usb_suspend: bool,
    pub extended: LocalSourceCaps,
}

/// Input to [`Offer::standard`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rating {
    /// Port Maximum PDP. Selects the voltages.
    pub maximum: Milliwatts,
    /// Port Guaranteed PDP. Selects the PPS ranges (Table 3.5).
    pub guaranteed: Milliwatts,
    /// Port Present PDP. Selects the currents.
    pub present: Milliwatts,
    /// Include SPR AVS. Always implied by `pps` (§3.2.5.2). External power
    /// supplies above 27 W have to set it.
    pub avs: bool,
    pub pps: bool,
    /// Include the EPR fixed supplies and EPR AVS.
    pub epr: bool,
}

/// A checked set of supplies. The engine adds the device flags of the first
/// PDO, except Unconstrained Power, which may change with the offer.
///
/// The engine lowers the offer to what the cable carries. It raises one value:
/// in EPR Mode, a port with a present PDP of at least 100 W must offer 5 A at
/// 20 V, also if it stays below that in SPR Mode for safety standards
/// (§3.2.5.3). PPS and SPR AVS follow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Offer {
    spr: [u32; MAX_DATA_OBJECTS],
    epr: [u32; MAX_PDOS - MAX_DATA_OBJECTS],
    present: Milliwatts,
    unconstrained: bool,
}

impl Offer {
    /// Checks encoding, order and voltages. `spr` starts with fixed 5 V and
    /// holds up to seven supplies. `epr` holds the EPR fixed supplies followed
    /// by one EPR AVS supply, without padding, or is empty. Leave the device
    /// flags of the first PDO clear.
    ///
    /// Refuses whatever §§3.2 and 6.4.1 forbid in every offer, such as fixed
    /// 12 V, or more PPS or AVS power than the fixed supplies have. Supplies and
    /// currents that a port of a given PDP has to offer are not checked: they
    /// are up to the caller, or to [`Self::standard`]. A PPS offer with fixed
    /// 15 V needs SPR AVS as well (§3.2.5.2).
    ///
    /// Fixed 5 V at 0 mA alone offers no power. It is only permitted while the
    /// sink has a contract for 0 A at 5 V (§7.9.1.5).
    pub fn new(spr: &[SourcePdo], epr: &[SourcePdo]) -> Option<Self> {
        let Some(SourcePdo::Fixed(first)) = spr.first() else {
            return None;
        };
        if first.voltage() != DEFAULT_VOLTAGE
            || spr.len() > MAX_DATA_OBJECTS
            || epr.len() > MAX_PDOS - MAX_DATA_OBJECTS
            || spr.iter().chain(epr).any(|pdo| !pdo.valid_encoding(false))
            || !ordered(spr)
            || !Self::valid_epr(epr)
        {
            return None;
        }
        let mut offer = Self {
            spr: [0; _],
            epr: [0; _],
            present: Milliwatts(0),
            unconstrained: false,
        };
        spr.iter().for_each(|pdo| push(&mut offer.spr, *pdo));
        epr.iter().for_each(|pdo| push(&mut offer.epr, *pdo));

        let no_power = spr.len() == 1 && epr.is_empty();
        let supplies = || fixed(&offer.spr).chain(fixed(&offer.epr));
        if !spr.iter().all(|pdo| offer.valid_spr(*pdo, no_power))
            || supplies().enumerate().any(|(i, low)| {
                supplies()
                    .skip(i + 1)
                    .any(|high| !power_in_order(low, high))
            })
        {
            return None;
        }
        let avs = match epr.last() {
            Some(SourcePdo::EprAvs(p)) => p.power().0,
            _ => 0,
        };
        // Rounding a current up adds less than half a watt.
        let power = reported(&offer.spr).max(reported(&offer.epr)) / 1_000;
        let power = u32::try_from(power).unwrap_or(u32::MAX).max(avs);
        offer.present = Milliwatts(power / PDP_STEP_MW * PDP_STEP_MW);
        Some(offer)
    }

    /// One SPR supply next to the others. `no_power` allows 0 mA.
    fn valid_spr(&self, pdo: SourcePdo, no_power: bool) -> bool {
        let current_at = |voltage| {
            fixed(&self.spr)
                .find(|p| p.voltage() == voltage)
                .map_or(Milliamps(0), |p| p.max_current())
        };
        match pdo {
            SourcePdo::Fixed(p) => {
                let v = p.voltage();
                let required = SPR_LEVELS.iter().any(|level| level.voltage == v);
                // An EPR port has no optional voltages, others up to 9 V.
                p.is_valid()
                    && (required || v < NINE_VOLTS && self.epr[0] == 0)
                    && (p.max_current().0 != 0 || no_power)
            }
            SourcePdo::Battery(p) => {
                p.is_valid()
                    && p.max_power().0 != 0
                    && p.min_voltage() <= p.max_voltage()
                    // The sink draws the most at the low end (§7.9.1.1).
                    && p.max_power() <= p.min_voltage().power(MAX_CURRENT)
                    && within_fixed(
                        &self.spr,
                        p.max_voltage(),
                        u64::from(p.max_power().0) * 1_000,
                    )
            }
            SourcePdo::Variable(p) => {
                p.is_valid()
                    && p.max_current().0 != 0
                    && p.min_voltage().0 != 0
                    && p.min_voltage() <= p.max_voltage()
                    && p.min_voltage().0 * 100 >= p.max_voltage().0 * VARIABLE_MIN_PERCENT
                    && within_fixed(
                        &self.spr,
                        p.max_voltage(),
                        microwatts(p.max_voltage(), p.max_current()),
                    )
            }
            // Both ranges repeat the fixed currents (Table 6.15).
            SourcePdo::SprAvs(p) => {
                p.max_current_15v().0 != 0
                    && p.max_current_15v() == current_at(AVS_SPLIT)
                    && p.max_current_20v() == current_at(SPR_MAX)
            }
            SourcePdo::Pps(p) => {
                p.min_voltage() == DEFAULT_VOLTAGE
                    && (PPS_MIN_CURRENT..=MAX_CURRENT).contains(&p.max_current())
                    && Prog::of(p)
                        .is_some_and(|prog| p.max_current() <= prog.current(reported(&self.spr)))
                    // Up to 27 W there is PPS but no 15 V, and so no AVS
                    // (Tables 3.1 and 3.4).
                    && (current_at(AVS_SPLIT).0 == 0
                        || SourcePdo::list(&self.spr)
                            .any(|(_, pdo)| matches!(pdo, SourcePdo::SprAvs(_))))
            }
            SourcePdo::EprAvs(_) | SourcePdo::Invalid(_) => false,
        }
    }

    /// Nothing, or 28, 36 and 48 V followed by one AVS up to the highest of
    /// them (§§3.2.5.3 and 6.5.18, Table 6.16).
    fn valid_epr(epr: &[SourcePdo]) -> bool {
        let Some((avs, supplies)) = epr.split_last() else {
            return true;
        };
        let (SourcePdo::EprAvs(avs), Some(SourcePdo::Fixed(highest))) = (avs, supplies.last())
        else {
            return false;
        };
        // The PDP can exceed voltage × current if that current is rounded down.
        let current = Milliamps(highest.max_current().0 + FIXED_CURRENT_UNIT_MA);
        ordered(supplies)
            && supplies.iter().all(|pdo| {
                matches!(pdo, SourcePdo::Fixed(p) if p.is_valid()
                    && p.max_current().0 != 0
                    && EPR_LEVELS.iter().any(|level| level.voltage == p.voltage()))
            })
            && avs.is_valid()
            && avs.power().0 != 0
            && avs.source_min_voltage() == AVS_SPLIT
            && avs.max_voltage() == highest.voltage()
            && u64::from(avs.power().0) * 1_000 < microwatts(highest.voltage(), current)
    }

    /// The offer the power rules require for a rating (Tables 3.1 to 3.7).
    ///
    /// Includes the supplies that are optional at a low present PDP, and leaves
    /// out AVS, PPS and EPR supplies that the rating does not allow. Fixed
    /// currents are rounded up to 10 mA (§3.2.1), so that the reported PDP is
    /// not below the present PDP. `None` if `present` is below 0.5 W, if it or
    /// `guaranteed` is above `maximum`, or if `maximum` is above 100 W without
    /// `epr`, below 100 W with it, or above 240 W.
    pub fn standard(rating: Rating) -> Option<Self> {
        let Rating {
            maximum,
            guaranteed,
            present,
            ..
        } = rating;
        let ports = if rating.epr {
            SPR_PDP..=EPR_PDP
        } else {
            MIN_PDP..=SPR_PDP
        };
        if !ports.contains(&maximum)
            || guaranteed > maximum
            || !(MIN_PDP..=maximum).contains(&present)
        {
            return None;
        }
        let mut offer = Self {
            spr: [0; _],
            epr: [0; _],
            present,
            unconstrained: false,
        };
        let supply = |level: &Level| {
            let current = (present.0 * 1_000).div_ceil(level.voltage.0);
            let current = current.next_multiple_of(FIXED_CURRENT_UNIT_MA);
            SourceFixed::new(level.voltage, level.cap.min(Milliamps(current)))
        };
        let offered = |level: &&Level| maximum > level.above;
        for level in SPR_LEVELS.iter().filter(offered) {
            push(&mut offer.spr, SourcePdo::Fixed(supply(level)));
        }
        if (rating.avs || rating.pps) && maximum > SPR_LEVELS[2].above {
            let current = |level: &Level| {
                if maximum > level.above {
                    supply(level).max_current()
                } else {
                    Milliamps(0)
                }
            };
            let avs = SprAvs::new(current(&SPR_LEVELS[2]), current(&SPR_LEVELS[3]));
            push(&mut offer.spr, SourcePdo::SprAvs(avs));
        }
        if rating.pps {
            // Divide the reported PDP in whole watts (Table 6.29).
            let power = reported(&offer.spr) / 1_000_000 * 1_000_000;
            // As in `Config::permits`.
            let low = guaranteed.min(present);
            for prog in PROGS.iter().filter(|prog| prog.allowed(maximum, low)) {
                // Table 3.5, note 2: with 9 V and 20 V Prog, 15 V Prog is
                // optional, and no slot is left after four fixed supplies and AVS.
                let full = maximum > SPR_LEVELS[3].above && low < PROGS[0].below;
                let current = prog.current(power).min(prog.level.cap);
                if current < PPS_MIN_CURRENT || full && prog.level.voltage == AVS_SPLIT {
                    continue;
                }
                let pps = Pps::new(DEFAULT_VOLTAGE, prog.max_voltage, current);
                push(&mut offer.spr, SourcePdo::Pps(pps));
            }
        }
        if rating.epr && present > NO_EPR_PDP {
            for level in EPR_LEVELS.iter().filter(offered) {
                push(&mut offer.epr, SourcePdo::Fixed(supply(level)));
            }
            if let Some(highest) = fixed(&offer.epr).last() {
                let avs = EprAvs::new(AVS_SPLIT, highest.voltage(), present);
                push(&mut offer.epr, SourcePdo::EprAvs(avs));
            }
        }
        Some(offer)
    }

    /// Set Unconstrained Power (Table 6.8, B27).
    pub fn with_unconstrained_power(self, value: bool) -> Self {
        Self {
            unconstrained: value,
            ..self
        }
    }

    /// Declare that the port could supply `present` although the offer holds
    /// some of it back (Port Present PDP, Table 6.29). Without this the offer
    /// is all there is. Never less than what is offered.
    pub fn with_present_pdp(self, present: Milliwatts) -> Self {
        Self {
            present: self.present.max(present),
            ..self
        }
    }

    /// 5 V at 0 mA, which is only legal during a contract for that (§7.9.1.5).
    pub(crate) fn no_power(&self) -> bool {
        self.spr[1] == 0 && SourceFixed(self.spr[0]).max_current().0 == 0
    }

    /// Port Present PDP before cable limits.
    pub fn present_pdp(&self) -> Milliwatts {
        self.present
    }

    /// Holds an SPR PPS supply, before cable limits and deferral.
    pub(crate) fn pps(&self) -> bool {
        SourcePdo::list(&self.spr).any(|(_, pdo)| matches!(pdo, SourcePdo::Pps(_)))
    }

    /// Holds SPR PPS or SPR AVS, which a source may first leave out
    /// (§§3.2.4 and 3.2.5.2).
    pub(crate) fn programmable(&self) -> bool {
        SourcePdo::list(&self.spr)
            .any(|(_, pdo)| matches!(pdo, SourcePdo::Pps(_) | SourcePdo::SprAvs(_)))
    }

    /// §3.2.5.3, rule 4: 5 A at 20 V in EPR Mode. An offer that holds back EPR
    /// power as well keeps its current, or 20 V would exceed the EPR supplies.
    fn raises_20v(&self) -> bool {
        let raised = SourceFixed::new(SPR_MAX, MAX_CURRENT);
        self.present >= SPR_PDP && fixed(&self.epr).all(|p| power_in_order(raised, p))
    }
}

/// A sink's Request that fits the offer it answers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    mode: Mode,
    pdo: SourcePdo,
    rdo: Rdo,
}

impl Request {
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// The supply as advertised, including device flags in position 1.
    pub fn pdo(&self) -> SourcePdo {
        self.pdo
    }

    pub fn rdo(&self) -> Rdo {
        self.rdo
    }

    /// The voltage to regulate. For a Battery or Variable supply, its maximum.
    pub fn voltage(&self) -> Millivolts {
        match self.pdo {
            SourcePdo::Fixed(p) => p.voltage(),
            SourcePdo::Battery(p) => p.max_voltage(),
            SourcePdo::Variable(p) => p.max_voltage(),
            SourcePdo::Pps(_) => self.rdo.pps_voltage(),
            SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => self.rdo.avs_voltage(),
            SourcePdo::Invalid(_) => DEFAULT_VOLTAGE, // never requested, see `fits`
        }
    }

    /// The current the sink may draw. For PPS, the current limit to apply. For
    /// a Battery supply, the most its power allows at the minimum voltage.
    pub fn current(&self) -> Milliamps {
        match self.pdo {
            SourcePdo::Fixed(_) | SourcePdo::Variable(_) => self.rdo.fixed_current(),
            SourcePdo::Battery(p) => {
                let power = self.rdo.battery_power().0 * 1_000;
                Milliamps(power.checked_div(p.min_voltage().0).unwrap_or(0))
            }
            SourcePdo::Pps(_) | SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => {
                self.rdo.apdo_current()
            }
            SourcePdo::Invalid(_) => Milliamps(0),
        }
    }

    /// The sink runs on this but wants more power than was offered (§7.9.2.1).
    pub fn capability_mismatch(&self) -> bool {
        self.rdo.flags().capability_mismatch
    }

    /// The object is one of positions 1 to 7 (§7.30.5).
    pub(crate) fn spr_object(&self) -> bool {
        self.rdo.position().is_some_and(|pos| !pos.is_epr())
    }

    /// Timing of the change from `previous`, or from default 5 V.
    pub(crate) fn transition(&self, previous: Option<&Self>) -> Transition {
        let old = previous.map_or(DEFAULT_VOLTAGE, Self::voltage);
        let step = Millivolts(old.0.abs_diff(self.voltage().0));
        match (self.pdo, previous) {
            // Within one APDO the sink needs no standby (Table 4.6, note 1), and
            // the source may start at once (§4.5.2).
            (SourcePdo::Pps(_), Some(old))
                if old.pdo == self.pdo && old.rdo.position() == self.rdo.position() =>
            {
                let limit = if step > PPS_SMALL_STEP {
                    PPS_LARGE
                } else if old.current() != self.current() {
                    PPS_CURRENT
                } else {
                    PPS_SMALL
                };
                Transition {
                    lead: Duration::MIN,
                    limit,
                }
            }
            // Leave the sink time to reduce its load, if it has to (§4.5.1.2).
            // From fixed to AVS the same step is small (Table 4.6).
            (SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_), Some(old))
                if step <= AVS_SMALL_STEP
                    && matches!(
                        old.pdo,
                        SourcePdo::Fixed(_) | SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_)
                    ) =>
            {
                Transition {
                    lead: if self.current() < old.current() {
                        SRC_TRANSITION
                    } else {
                        Duration::MIN
                    },
                    limit: AVS_SMALL,
                }
            }
            // R3.3 lets some of these start at once as well (§4.5.1.3), but PD 2.0
            // always waits (V1.3, §7.3), and there is time for it.
            _ => Transition {
                lead: SRC_TRANSITION,
                limit: match self.mode {
                    Mode::Spr => SPR_TRANSITION,
                    Mode::Epr => EPR_TRANSITION,
                },
            },
        }
    }
}

/// When to move the supply after the GoodCRC of Accept, and by when PS_RDY
/// must start (Table 4.7). `limit` is the specified maximum without a margin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Transition {
    pub lead: Duration,
    pub limit: Duration,
}

/// What the cable is known to carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CableLimit {
    pub max_current: Milliamps,
    pub epr: bool,
}

impl CableLimit {
    /// As much as any cable carries.
    pub const NONE: Self = Self {
        max_current: MAX_CURRENT,
        epr: true,
    };
}

/// Everything besides the offer that shapes an advertisement.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Terms {
    pub mode: Mode,
    pub revision: SpecRevision,
    pub cable: CableLimit,
    pub unchunked: bool,
    /// The sink can use SPR AVS / PPS (deferral rules, §§3.2.4 and 3.2.5.2).
    pub avs: bool,
    pub pps: bool,
    /// False withdraws the EPR supplies ahead of leaving EPR Mode (§7.30.5).
    pub epr_supplies: bool,
}

/// Why a Request cannot be granted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Refusal {
    Reject,
    HardReset,
}

/// The exact objects sent to the sink. Requests are checked against these.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Advertisement {
    mode: Mode,
    words: [u32; MAX_PDOS],
    len: usize,
}

impl Advertisement {
    pub fn new(offer: &Offer, config: &Config, terms: Terms) -> Self {
        let rev3 = terms.revision == SpecRevision::Rev3;
        let cable = terms.cable.max_current;
        let raise = terms.mode == Mode::Epr && offer.raises_20v();
        let mut words = [0; MAX_PDOS];
        let (spr, epr) = words.split_at_mut(MAX_DATA_OBJECTS);
        // Fixed supplies come first. AVS and PPS follow from what is left of them.
        for (_, pdo) in SourcePdo::list(&offer.spr) {
            let pdo = match pdo {
                SourcePdo::Fixed(p) => {
                    let current = if raise && p.voltage() == SPR_MAX {
                        MAX_CURRENT
                    } else {
                        p.max_current()
                    };
                    let limited = SourceFixed::new(p.voltage(), current.min(cable));
                    SourcePdo::Fixed(limited.with_peak_current(p.peak_current()))
                }
                SourcePdo::Battery(p) => SourcePdo::Battery(Battery::new(
                    p.min_voltage(),
                    p.max_voltage(),
                    p.max_power().min(p.min_voltage().power(cable)),
                )),
                SourcePdo::Variable(p) => SourcePdo::Variable(Variable::new(
                    p.min_voltage(),
                    p.max_voltage(),
                    p.max_current().min(cable),
                )),
                // PD 2.0 has no APDOs (V1.3, Table 6-4).
                SourcePdo::SprAvs(p) if rev3 && terms.avs => {
                    let current_at = |voltage| {
                        fixed(spr)
                            .find(|p| p.voltage() == voltage)
                            .map_or(Milliamps(0), |p| p.max_current())
                    };
                    let limited = SprAvs::new(current_at(AVS_SPLIT), current_at(SPR_MAX));
                    SourcePdo::SprAvs(limited.with_peak_current(p.peak_current()))
                }
                SourcePdo::Pps(p) if rev3 && terms.pps => {
                    let Some(prog) = Prog::of(p) else { continue };
                    let current = if raise && prog.level.voltage == SPR_MAX {
                        MAX_CURRENT
                    } else {
                        p.max_current()
                    };
                    let current = current.min(cable).min(prog.current(reported(spr)));
                    if current < PPS_MIN_CURRENT {
                        continue;
                    }
                    let limited = Pps::new(p.min_voltage(), p.max_voltage(), current);
                    SourcePdo::Pps(limited.with_power_limited(p.power_limited()))
                }
                _ => continue,
            };
            push(spr, pdo);
        }
        let len = match terms.mode {
            Mode::Spr => spr.iter().take_while(|word| **word != 0).count(),
            Mode::Epr => {
                // Only an EPR cable carries them, and it carries 5 A (§7.30.1.2).
                if terms.epr_supplies && terms.cable.epr && cable >= MAX_CURRENT {
                    epr.copy_from_slice(&offer.epr);
                }
                // Padding is optional without EPR supplies (§6.5.18). Keep it:
                // §7.30.2 counts seven objects ahead of leaving EPR Mode.
                MAX_DATA_OBJECTS + epr.iter().take_while(|word| **word != 0).count()
            }
        };
        // EPR Capable is static (Table 6.8): it describes the port. A sink that
        // asks for EPR Mode learns about the cable from Enter Failed (Figure 7.3).
        // PD 2.0 reserves the last two flags (V1.3, Table 6-6).
        words[0] = SourceFixed(words[0])
            .with_usb_suspend_supported(config.usb_suspend)
            .with_unconstrained_power(offer.unconstrained)
            .with_usb_communications_capable(config.usb_communications)
            .with_dual_role_data(config.dual_role_data)
            .with_dual_role_power(config.dual_role_power)
            .with_unchunked_extended_messages(rev3 && terms.unchunked)
            .with_epr_capable(rev3 && config.epr)
            .0;
        Self {
            mode: terms.mode,
            words,
            len,
        }
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Objects in wire order, including EPR padding.
    pub fn words(&self) -> &[u32] {
        &self.words[..self.len]
    }

    /// EPR_Source_Capabilities data block and its length.
    pub fn block(&self) -> ([u8; MAX_PDOS * OBJECT_LEN], usize) {
        let mut bytes = [0; MAX_PDOS * OBJECT_LEN];
        let objects = bytes.as_chunks_mut::<OBJECT_LEN>().0;
        for (object, word) in objects.iter_mut().zip(self.words()) {
            *object = word.to_le_bytes();
        }
        (bytes, self.len * OBJECT_LEN)
    }

    /// `echo` is the PDO copy of an EPR_Request (§7.30.7.3).
    pub fn request(&self, rdo: Rdo, echo: Option<u32>) -> Result<Request, Refusal> {
        let position = (rdo.0 >> 28) as usize;
        // Zero for padding and for positions outside the list.
        let word = position
            .checked_sub(1)
            .and_then(|index| self.words.get(index))
            .copied()
            .unwrap_or(0);
        let reset = match (self.mode, echo) {
            // §6.4.2.1.5: only an EPR_Request may refer to positions above 7.
            (Mode::Spr, None) => position > MAX_DATA_OBJECTS,
            (Mode::Epr, Some(echo)) => echo != word,
            // The wrong message for this mode (§9.2.3.9).
            _ => true,
        };
        if reset {
            return Err(Refusal::HardReset);
        }
        let pdo = SourcePdo::from_raw(word);
        if word == 0 || !fits(pdo, rdo) {
            return Err(Refusal::Reject);
        }
        Ok(Request {
            mode: self.mode,
            pdo,
            rdo,
        })
    }

    /// Can a contract made under an earlier advertisement stay in force?
    ///
    /// Its voltage and current must still be offered (§9.2.3, note 3 under
    /// Figure 9.17) by the same type of supply, in any position.
    pub fn honours(&self, active: &Request) -> bool {
        SourcePdo::list(self.words()).any(|(_, pdo)| {
            let same = match (pdo, active.pdo) {
                (SourcePdo::Fixed(new), SourcePdo::Fixed(old)) => new.voltage() == old.voltage(),
                // The sink accepted a range, not a voltage.
                (SourcePdo::Battery(_), SourcePdo::Battery(_))
                | (SourcePdo::Variable(_), SourcePdo::Variable(_)) => {
                    order(&pdo) == order(&active.pdo)
                }
                // `fits` checks the voltage.
                (SourcePdo::Pps(_), SourcePdo::Pps(_))
                | (SourcePdo::SprAvs(_), SourcePdo::SprAvs(_))
                | (SourcePdo::EprAvs(_), SourcePdo::EprAvs(_)) => true,
                _ => false,
            };
            same && fits(pdo, active.rdo)
        })
    }

    /// EPR Capable as sent in the first object (Table 6.8, B23).
    pub(crate) fn epr_capable(&self) -> bool {
        SourceFixed(self.words[0]).epr_capable()
    }

    /// Port Reported PDP (Table 6.29), in whole watts.
    pub fn reported_pdp(&self) -> Milliwatts {
        let watts = reported(self.words()) / 1_000_000;
        Milliwatts(
            u32::try_from(watts)
                .unwrap_or(u32::MAX)
                .saturating_mul(1_000),
        )
    }
}

impl Config {
    pub(crate) fn validate(&self, can_source_vconn: bool) -> bool {
        let ports = if self.epr {
            SPR_PDP..=EPR_PDP
        } else {
            MIN_PDP..=SPR_PDP
        };
        let cable = match self.cable {
            // Neither the plug nor its rating is reachable without VCONN.
            CableConnection::Marked => can_source_vconn,
            // An EPR port refuses entry with this cable, but stays EPR capable.
            CableConnection::Unmarked => !self.epr || can_source_vconn,
            CableConnection::Captive { max_current, epr } => {
                (BASE_CURRENT..=MAX_CURRENT).contains(&max_current)
                    && (!epr || max_current == MAX_CURRENT)
                    && (!self.epr || epr)
            }
        };
        cable
            && ports.contains(&self.maximum_pdp)
            && self.guaranteed_pdp <= self.maximum_pdp
            && !(self.dynamic_power && self.is_guaranteed())
            && self.extended.valid_encoding()
    }

    /// Guaranteed Capability Port (§3.2.2).
    fn is_guaranteed(&self) -> bool {
        self.guaranteed_pdp == self.maximum_pdp
    }

    /// Does this offer stay within the static description of the port?
    ///
    /// Tables 3.1 and 3.4 to 3.6 allow a supply only if the port's maximum PDP
    /// calls for it, and PPS ranges depend on the guaranteed PDP as well. A
    /// present PDP below the guaranteed one is a fault, not an invalid offer.
    /// Overload is described either in the PDOs or in the extended capabilities
    /// (§6.4.1.3.13).
    pub(crate) fn permits(&self, offer: &Offer) -> bool {
        let low = self.guaranteed_pdp.min(offer.present);
        let extended = self.extended.peak_currents != [0; 3];
        let overload = |pdo: &SourcePdo| {
            let peak = match pdo {
                SourcePdo::Fixed(p) => p.peak_current(),
                SourcePdo::SprAvs(p) => p.peak_current(),
                SourcePdo::EprAvs(p) => p.peak_current(),
                _ => return false,
            };
            peak != PeakCurrent::Ioc
        };
        let allowed = |voltage| {
            SPR_LEVELS
                .iter()
                .chain(&EPR_LEVELS)
                .any(|level| level.voltage >= voltage && self.maximum_pdp > level.above)
        };
        offer.present <= self.maximum_pdp
            && (self.epr || offer.epr[0] == 0)
            && SourcePdo::list(&offer.spr)
                .chain(SourcePdo::list(&offer.epr))
                .all(|(_, pdo)| {
                    !(extended && overload(&pdo))
                        && match pdo {
                            // An EPR port has no optional voltages (§3.2.5.1).
                            SourcePdo::Fixed(p) => {
                                allowed(p.voltage())
                                    && (!self.epr
                                        || p.voltage() >= NINE_VOLTS
                                        || p.voltage() == DEFAULT_VOLTAGE)
                            }
                            SourcePdo::Battery(p) => p.max_power() <= self.maximum_pdp,
                            SourcePdo::Pps(p) => {
                                Prog::of(p).is_some_and(|prog| prog.allowed(self.maximum_pdp, low))
                            }
                            _ => true,
                        }
                })
    }

    /// The largest limit for a cable that was not discovered.
    pub(crate) fn initial_cable(&self) -> CableLimit {
        match self.cable {
            CableConnection::Marked | CableConnection::Unmarked => CableLimit {
                max_current: BASE_CURRENT,
                epr: false,
            },
            CableConnection::Captive { max_current, epr } => CableLimit { max_current, epr },
        }
    }

    /// Source_Info (Tables 6.29 and 6.30). Present PDP includes cable limits.
    pub(crate) fn source_info(
        &self,
        offer: &Offer,
        cable: CableLimit,
        advertised: &Advertisement,
    ) -> SourceInfo {
        // §§3.2.2 and 3.2.3: 60 W with a 3 A cable, 100 W without an EPR cable.
        let cable = if cable.epr && cable.max_current >= MAX_CURRENT {
            EPR_PDP
        } else {
            SPR_MAX.power(cable.max_current)
        };
        // A Guaranteed Capability Port always reports its maximum (§7.26.2.2).
        let present = if self.is_guaranteed() {
            self.maximum_pdp
        } else {
            offer.present
        };
        SourceInfo::new(
            self.is_guaranteed(),
            self.dynamic_power,
            self.maximum_pdp,
            self.guaranteed_pdp,
            present.min(cable),
            advertised.reported_pdp(),
        )
    }

    /// SPR and EPR Source PDP Rating for Source_Capabilities_Extended, in W.
    pub(crate) fn pdp_ratings(&self) -> (u8, u8) {
        let watts = |limit: Milliwatts| {
            u8::try_from(self.maximum_pdp.min(limit).0 / 1_000).unwrap_or(u8::MAX)
        };
        let epr = if self.epr { watts(EPR_PDP) } else { 0 };
        (watts(SPR_PDP), epr)
    }
}

#[cfg(test)]
mod tests;
