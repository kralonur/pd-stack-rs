extern crate std;

use super::*;
use pd_message::pdo::PeakCurrent;
use pd_message::rdo::{ObjectPosition, RequestFlags};
use std::vec::Vec;

const EPR_CABLE: CableLimit = CableLimit {
    max_current: MAX_CURRENT,
    epr: true,
};
const CABLE_5A: CableLimit = CableLimit {
    max_current: MAX_CURRENT,
    epr: false,
};
const CABLE_3A: CableLimit = CableLimit {
    max_current: BASE_CURRENT,
    epr: false,
};
const FLAGS: RequestFlags = RequestFlags {
    capability_mismatch: false,
    usb_communications_capable: false,
    no_usb_suspend: false,
    unchunked_extended_messages: false,
    epr_capable: false,
};
const POWER_LIMITED: bool = true;

fn fix(mv: u32, ma: u32) -> SourcePdo {
    SourcePdo::Fixed(SourceFixed::new(Millivolts(mv), Milliamps(ma)))
}

fn avs(ma_15v: u32, ma_20v: u32) -> SourcePdo {
    SourcePdo::SprAvs(SprAvs::new(Milliamps(ma_15v), Milliamps(ma_20v)))
}

fn pps(max_mv: u32, ma: u32) -> SourcePdo {
    SourcePdo::Pps(Pps::new(
        Millivolts(5_000),
        Millivolts(max_mv),
        Milliamps(ma),
    ))
}

fn epr_avs(max_mv: u32, w: u32) -> SourcePdo {
    SourcePdo::EprAvs(EprAvs::new(
        Millivolts(15_000),
        Millivolts(max_mv),
        Milliwatts(w * 1_000),
    ))
}

fn variable(min_mv: u32, max_mv: u32, ma: u32) -> SourcePdo {
    SourcePdo::Variable(Variable::new(
        Millivolts(min_mv),
        Millivolts(max_mv),
        Milliamps(ma),
    ))
}

fn battery(min_mv: u32, max_mv: u32, mw: u32) -> SourcePdo {
    SourcePdo::Battery(Battery::new(
        Millivolts(min_mv),
        Millivolts(max_mv),
        Milliwatts(mw),
    ))
}

fn rating(maximum: u32, present: u32) -> Rating {
    Rating {
        maximum: Milliwatts(maximum),
        guaranteed: Milliwatts(present),
        present: Milliwatts(present),
        avs: false,
        pps: false,
        epr: maximum > 100_000,
    }
}

fn config(maximum: u32, guaranteed: u32) -> Config {
    Config {
        maximum_pdp: Milliwatts(maximum),
        guaranteed_pdp: Milliwatts(guaranteed),
        dynamic_power: false,
        epr: maximum > 100_000,
        cable: CableConnection::Marked,
        usb_communications: false,
        dual_role_data: false,
        dual_role_power: false,
        usb_suspend: false,
        extended: LocalSourceCaps::default(),
    }
}

fn terms(mode: Mode, cable: CableLimit) -> Terms {
    Terms {
        mode,
        revision: SpecRevision::Rev3,
        cable,
        unchunked: false,
        avs: true,
        pps: true,
        epr_supplies: true,
    }
}

fn spr(offer: &Offer, cable: CableLimit) -> Advertisement {
    Advertisement::new(offer, &config(100_000, 100_000), terms(Mode::Spr, cable))
}

fn epr(offer: &Offer) -> Advertisement {
    Advertisement::new(
        offer,
        &config(240_000, 240_000),
        terms(Mode::Epr, EPR_CABLE),
    )
}

fn pdos(words: &[u32]) -> Vec<SourcePdo> {
    SourcePdo::list(words).map(|(_, pdo)| pdo).collect()
}

fn currents(words: &[u32]) -> Vec<(u32, u32)> {
    fixed(words)
        .map(|p| (p.voltage().0 / 1_000, p.max_current().0))
        .collect()
}

/// PPS objects as (maximum V, mA).
fn progs(words: &[u32]) -> Vec<(u32, u32)> {
    pdos(words)
        .into_iter()
        .filter_map(|pdo| match pdo {
            SourcePdo::Pps(p) => Some((p.max_voltage().0 / 1_000, p.max_current().0)),
            _ => None,
        })
        .collect()
}

fn position(n: usize) -> ObjectPosition {
    ObjectPosition::from_index(n - 1).unwrap()
}

fn rdo_fixed(n: usize, ma: u32) -> Rdo {
    Rdo::fixed(position(n), Milliamps(ma), FLAGS)
}

fn rdo_pps(n: usize, mv: u32, ma: u32) -> Rdo {
    Rdo::pps(position(n), Millivolts(mv), Milliamps(ma), FLAGS)
}

fn rdo_avs(n: usize, mv: u32, ma: u32) -> Rdo {
    Rdo::avs(position(n), Millivolts(mv), Milliamps(ma), FLAGS)
}

/// Send the RDO as the present mode requires, with a correct PDO copy.
fn ask(adv: &Advertisement, rdo: Rdo) -> Result<Request, Refusal> {
    let echo = match adv.mode() {
        Mode::Spr => None,
        Mode::Epr => rdo
            .position()
            .map(|pos| adv.words().get(pos.index()).copied().unwrap_or(0)),
    };
    adv.request(rdo, echo)
}

struct Random(u64);

impl Random {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }

    fn below(&mut self, limit: u32) -> u32 {
        self.next() % limit
    }
}

// Table 3.1, one row at each end of every class.
#[test]
fn standard_spr_fixed_supplies() {
    for (w10, expected) in [
        (5, &[(5, 100)][..]),
        (75, &[(5, 1_500)]),
        (150, &[(5, 3_000)]),
        (155, &[(5, 3_000), (9, 1_730)]),
        (180, &[(5, 3_000), (9, 2_000)]),
        (270, &[(5, 3_000), (9, 3_000)]),
        (275, &[(5, 3_000), (9, 3_000), (15, 1_840)]),
        (450, &[(5, 3_000), (9, 3_000), (15, 3_000)]),
        (455, &[(5, 3_000), (9, 3_000), (15, 3_000), (20, 2_280)]),
        (600, &[(5, 3_000), (9, 3_000), (15, 3_000), (20, 3_000)]),
        (650, &[(5, 3_000), (9, 3_000), (15, 3_000), (20, 3_250)]),
        (1_000, &[(5, 3_000), (9, 3_000), (15, 3_000), (20, 5_000)]),
    ] {
        let offer = Offer::standard(rating(w10 * 100, w10 * 100)).unwrap();
        assert_eq!(currents(&offer.spr), expected, "{w10}");
        assert_eq!(offer.epr, [0; 4]);
        assert_eq!(offer.present_pdp(), Milliwatts(w10 * 100));
    }
}

// Table 3.3. It shows currents to 10 mA, some rounded up and some down, where
// §3.2.1 permits either. Row: maximum, cable, present, then mA at 5, 9, 15, 20 V.
#[test]
fn table_3_3_examples() {
    for (maximum, cable, present, expected) in [
        (80, CABLE_5A, 65, &[3_000, 3_000, 3_000, 3_250][..]),
        (80, CABLE_5A, 40, &[3_000, 3_000, 2_670, 2_000]),
        (80, CABLE_3A, 40, &[3_000, 3_000, 2_670, 2_000]),
        (80, CABLE_5A, 20, &[3_000, 2_220, 1_330, 1_000]),
        (80, CABLE_3A, 20, &[3_000, 2_220, 1_330, 1_000]),
        (40, CABLE_5A, 20, &[3_000, 2_220, 1_330]),
        (40, CABLE_3A, 20, &[3_000, 2_220, 1_330]),
        (80, CABLE_3A, 15, &[3_000, 1_670, 1_000, 750]),
        (40, CABLE_3A, 15, &[3_000, 1_670, 1_000]),
        // Table 3.2, note 2, and §3.2.3: 3 A leaves 60 W.
        (80, CABLE_3A, 65, &[3_000, 3_000, 3_000, 3_000]),
    ] {
        let offer = Offer::standard(Rating {
            avs: true,
            ..rating(maximum * 1_000, present * 1_000)
        })
        .unwrap();
        let adv = spr(&offer, cable);
        let got = currents(adv.words());
        assert_eq!(got.len(), expected.len());
        for ((_, got), expected) in got.iter().zip(expected) {
            assert!([0, 10].contains(&(got - expected)), "{maximum} {present}");
        }
        // SPR AVS repeats the 15 V and 20 V currents.
        let at = |v| got.iter().find(|p| p.0 == v).map_or(0, |p| p.1);
        assert_eq!(pdos(adv.words()).last(), Some(&avs(at(15), at(20))));
    }
}

// Table 3.6 with present = maximum.
#[test]
fn standard_epr_supplies() {
    for (maximum, expected, avs) in [
        (100_500, &[(28, 3_590)][..], epr_avs(28_000, 100)),
        (140_000, &[(28, 5_000)], epr_avs(28_000, 140)),
        (140_500, &[(28, 5_000), (36, 3_910)], epr_avs(36_000, 140)),
        (180_000, &[(28, 5_000), (36, 5_000)], epr_avs(36_000, 180)),
        (
            180_500,
            &[(28, 5_000), (36, 5_000), (48, 3_770)],
            epr_avs(48_000, 180),
        ),
        (
            240_000,
            &[(28, 5_000), (36, 5_000), (48, 5_000)],
            epr_avs(48_000, 240),
        ),
    ] {
        let offer = Offer::standard(rating(maximum, maximum)).unwrap();
        assert_eq!(currents(&offer.epr), expected);
        assert_eq!(pdos(&offer.epr).last(), Some(&avs));
        // §3.2.5.3, rule 4.
        assert_eq!(currents(&offer.spr)[3], (20, 5_000));
    }
    // A 100 W port may use EPR Mode, but has nothing above 20 V (Table 3.6).
    let offer = Offer::standard(Rating {
        epr: true,
        ..rating(100_000, 100_000)
    })
    .unwrap();
    assert_eq!(offer.epr, [0; 4]);
    assert_eq!(currents(&offer.spr)[3], (20, 5_000));
}

// Table 3.8, rounded as in Table 3.3.
#[test]
fn table_3_8_examples() {
    for (maximum, present, expected) in [
        (200, 108, &[3_860, 3_000, 2_250][..]),
        (160, 108, &[3_860, 3_000]),
        (120, 108, &[3_860]),
        (200, 72, &[2_570, 2_000, 1_500]),
        (160, 72, &[2_570, 2_000]),
        (120, 72, &[2_570]),
        (200, 36, &[1_290, 1_000, 750]),
        (160, 36, &[1_290, 1_000]),
        (120, 36, &[1_290]),
    ] {
        let offer = Offer::standard(rating(maximum * 1_000, present * 1_000)).unwrap();
        let got = currents(&offer.epr);
        assert_eq!(got.len(), expected.len());
        for ((_, got), expected) in got.iter().zip(expected) {
            assert!([0, 10].contains(&(got - expected)), "{maximum} {present}");
        }
        let highest = got.last().unwrap().0 * 1_000;
        assert_eq!(pdos(&offer.epr).last(), Some(&epr_avs(highest, present)));
    }
    // Table 3.7 starts above 7.5 W.
    let at = |present| Offer::standard(rating(240_000, present)).unwrap().epr;
    assert_eq!(at(7_500), [0; 4]);
    assert_eq!(pdos(&at(8_000)).last(), Some(&epr_avs(48_000, 8)));
}

#[test]
fn standard_pps_ranges() {
    let progs = |maximum: u32, present: u32| {
        let offer = Offer::standard(Rating {
            pps: true,
            ..rating(maximum, present)
        });
        progs(&offer.unwrap().spr)
    };
    // Table 3.4.
    assert_eq!(progs(15_000, 15_000), []);
    assert_eq!(progs(15_500, 15_500), [(11, 1_650)]);
    assert_eq!(progs(18_000, 18_000), [(11, 2_000)]);
    assert_eq!(progs(20_000, 20_000), [(11, 2_200)]);
    assert_eq!(progs(27_000, 27_000), [(11, 3_000)]);
    assert_eq!(progs(30_000, 30_000), [(11, 3_000), (16, 2_000)]);
    assert_eq!(progs(45_000, 45_000), [(11, 3_000), (16, 3_000)]);
    assert_eq!(progs(46_000, 46_000), [(16, 3_000), (21, 2_300)]);
    assert_eq!(progs(59_500, 59_500), [(16, 3_000), (21, 2_950)]);
    assert_eq!(progs(60_000, 60_000), [(21, 3_000)]);
    assert_eq!(progs(65_000, 65_000), [(21, 3_250)]);
    assert_eq!(progs(100_000, 100_000), [(21, 5_000)]);
    assert_eq!(progs(240_000, 240_000), [(21, 5_000)]);
    // Table 3.5, with the present PDP as the guaranteed one.
    assert_eq!(progs(27_000, 18_000), [(11, 2_000)]);
    assert_eq!(progs(45_000, 30_000), [(11, 3_000), (16, 2_000)]);
    assert_eq!(progs(60_000, 45_000), [(16, 3_000), (21, 2_250)]);
    assert_eq!(progs(100_000, 59_000), [(16, 3_000), (21, 2_950)]);
    assert_eq!(progs(100_000, 60_000), [(21, 3_000)]);
    // Note 2: the optional 15 V Prog finds no open slot.
    assert_eq!(progs(100_000, 44_000), [(11, 3_000), (21, 2_200)]);
    // Note 1: no supply below 1 A.
    assert_eq!(progs(100_000, 20_000), [(11, 2_200), (21, 1_000)]);
    assert_eq!(progs(100_000, 19_500), [(11, 2_100)]);
    assert_eq!(progs(27_000, 9_000), [(11, 1_000)]);
    assert_eq!(progs(27_000, 8_500), []);
}

// Table 3.5 selects the ranges by what the port guarantees, not by what it can
// supply right now.
#[test]
fn guaranteed_pdp_selects_the_pps_ranges() {
    let rate = |guaranteed| {
        let offer = Offer::standard(Rating {
            pps: true,
            guaranteed: Milliwatts(guaranteed),
            ..rating(100_000, 65_000)
        })?;
        let port = config(100_000, guaranteed);
        assert!(port.permits(&offer), "guaranteed {guaranteed}");
        Some(progs(&offer.spr))
    };
    assert_eq!(rate(30_000).unwrap(), [(11, 3_000), (21, 3_250)]);
    assert_eq!(rate(45_000).unwrap(), [(16, 3_000), (21, 3_250)]);
    assert_eq!(rate(60_000).unwrap(), [(21, 3_250)]);
    assert_eq!(rate(100_500), None);
}

// §3.2.5.2, rule 2, against Table 3.1: SPR AVS needs a 15 V supply.
#[test]
fn pps_implies_avs_where_allowed() {
    let has_avs = |maximum| {
        let offer = Offer::standard(Rating {
            pps: true,
            ..rating(maximum, maximum)
        });
        pdos(&offer.unwrap().spr)
            .iter()
            .any(|pdo| matches!(pdo, SourcePdo::SprAvs(_)))
    };
    assert!(!has_avs(27_000));
    assert!(has_avs(27_500));
    assert_eq!(
        pdos(&Offer::standard(rating(45_000, 45_000)).unwrap().spr).len(),
        3
    );
}

#[test]
fn standard_refuses_other_ratings() {
    let standard = |maximum: u32, present: u32, epr| {
        Offer::standard(Rating {
            epr,
            ..rating(maximum, present)
        })
        .is_some()
    };
    assert!(standard(500, 500, false));
    assert!(!standard(499, 499, false));
    assert!(!standard(15_000, 499, false));
    assert!(standard(15_000, 500, false));
    assert!(!standard(15_000, 15_001, false));
    assert!(standard(100_000, 100_000, false));
    assert!(!standard(100_001, 100_001, false));
    assert!(!standard(99_999, 99_999, true));
    assert!(standard(100_000, 500, true));
    assert!(standard(240_000, 240_000, true));
    assert!(!standard(240_001, 240_000, true));
    assert!(!standard(u32::MAX, u32::MAX, true));
    assert!(!standard(0, 0, false));
}

fn all_ratings(mut check: impl FnMut(Rating)) {
    for maximum in (500..=240_000).step_by(500) {
        // Every class of the tables, and all of the port's own range.
        let presents = (500..=maximum).step_by(if maximum % 5_000 == 0 { 500 } else { 7_500 });
        for present in presents.chain([maximum]) {
            for options in 0..4 {
                check(Rating {
                    avs: options & 1 != 0,
                    pps: options & 2 != 0,
                    ..rating(maximum, present)
                });
            }
        }
    }
}

/// One step more current, power or voltage than the supply has.
fn beyond(n: usize, pdo: SourcePdo) -> Vec<Rdo> {
    match pdo {
        SourcePdo::Fixed(p) => [rdo_fixed(n, p.max_current().0 + 10)].into(),
        SourcePdo::Variable(p) => [rdo_fixed(n, p.max_current().0 + 10)].into(),
        SourcePdo::Battery(p) => {
            let more = Milliwatts(p.max_power().0 + 250);
            [Rdo::battery(position(n), more, FLAGS)].into()
        }
        SourcePdo::Pps(p) => {
            let (max, current) = (p.max_voltage().0, p.max_current().0);
            [
                rdo_pps(n, max, current + 50),
                rdo_pps(n, max + 20, current),
                rdo_pps(n, 4_980, current),
                rdo_pps(n, 5_000, 950),
            ]
            .into()
        }
        SourcePdo::SprAvs(p) => {
            let (low, high) = (p.max_current_15v().0, p.max_current_20v().0);
            let step = |i: u32| i / 50 * 50 + 50;
            [
                rdo_avs(n, 8_900, 0),
                rdo_avs(n, 14_900, step(low)),
                rdo_avs(n, 15_000, step(low.max(high))),
                rdo_avs(n, 15_100, step(high)),
                rdo_avs(n, 20_100, 0),
            ]
            .into()
        }
        SourcePdo::EprAvs(p) => {
            let max = p.max_voltage().0;
            let limit = |mv: u32| (p.power().0 * 1_000 / mv).min(5_000) / 50 * 50;
            [
                rdo_avs(n, 14_900, 0),
                rdo_avs(n, 15_000, limit(15_000) + 50),
                rdo_avs(n, max, limit(max) + 50),
                rdo_avs(n, max + 100, 0),
            ]
            .into()
        }
        SourcePdo::Invalid(_) => Vec::new(),
    }
}

/// Requests at the limits of the supply.
fn limits(n: usize, pdo: SourcePdo) -> Vec<Rdo> {
    match pdo {
        SourcePdo::Fixed(p) => [rdo_fixed(n, 0), rdo_fixed(n, p.max_current().0)].into(),
        SourcePdo::Variable(p) => [rdo_fixed(n, p.max_current().0)].into(),
        SourcePdo::Battery(p) => [Rdo::battery(position(n), p.max_power(), FLAGS)].into(),
        SourcePdo::Pps(p) => [
            rdo_pps(n, p.max_voltage().0, p.max_current().0),
            rdo_pps(n, 5_000, 1_000),
        ]
        .into(),
        SourcePdo::SprAvs(p) => {
            let (low, high) = (p.max_current_15v().0, p.max_current_20v().0);
            let mut rdos = Vec::from([
                rdo_avs(n, 9_000, low),
                rdo_avs(n, 14_900, low),
                rdo_avs(n, 15_000, low.max(high)),
            ]);
            if high != 0 {
                rdos.extend([rdo_avs(n, 15_100, high), rdo_avs(n, 20_000, high)]);
            }
            rdos
        }
        SourcePdo::EprAvs(p) => [15_000, p.max_voltage().0]
            .map(|mv| rdo_avs(n, mv, (p.power().0 * 1_000 / mv).min(5_000)))
            .into(),
        SourcePdo::Invalid(_) => Vec::new(),
    }
}

/// The objects without the device flags, as an application would pass them.
fn as_offer(adv: &Advertisement) -> Option<Offer> {
    let mut words = adv.words().to_vec();
    words[0] &= !(0xff << 22);
    let split = words.len().min(7);
    Offer::new(&pdos(&words[..split]), &pdos(&words[split..]))
}

#[test]
fn every_standard_offer_is_consistent() {
    all_ratings(|rating| {
        let offer = Offer::standard(rating).unwrap();
        // The checks of `new` agree with the tables.
        let checked = Offer::new(&pdos(&offer.spr), &pdos(&offer.epr)).unwrap();
        assert_eq!((checked.spr, checked.epr), (offer.spr, offer.epr));
        // Table 6.29: rounding never makes the offer look smaller than it is.
        let watts = rating.present.0 / 1_000;
        assert_eq!(reported(&offer.spr) / 1_000_000, u64::from(watts.min(100)));
        for guaranteed in [500, rating.present.0] {
            let config = config(rating.maximum.0, guaranteed);
            assert!(config.permits(&offer), "{rating:?} {guaranteed}");
        }
        assert!(config(rating.maximum.0, rating.maximum.0).permits(&offer));

        let mut advertised = Vec::from([spr(&offer, CABLE_3A), spr(&offer, CABLE_5A)]);
        if rating.epr {
            advertised.push(epr(&offer));
        }
        for adv in advertised {
            // What is left after the cable limit is a valid offer again.
            assert!(as_offer(&adv).is_some(), "{rating:?} {adv:?}");
            for (pos, pdo) in SourcePdo::list(adv.words()) {
                let n = usize::from(pos.get());
                for rdo in limits(n, pdo) {
                    let request = ask(&adv, rdo).unwrap();
                    assert_eq!((request.pdo(), request.rdo()), (pdo, rdo));
                    assert!(adv.honours(&request));
                }
                for rdo in beyond(n, pdo) {
                    assert_eq!(ask(&adv, rdo), Err(Refusal::Reject), "{pdo:?} {rdo:?}");
                }
            }
        }
    });
}

#[test]
fn odd_ratings() {
    let mut random = Random(0x9e37_79b9_7f4a_7c15);
    for _ in 0..20_000 {
        let maximum = 500 + random.below(239_501);
        let present = 500 + random.below(maximum - 499);
        let options = random.next();
        let rating = Rating {
            avs: options & 1 != 0,
            pps: options & 2 != 0,
            ..rating(maximum, present)
        };
        let offer = Offer::standard(rating).unwrap();
        assert!(
            Offer::new(&pdos(&offer.spr), &pdos(&offer.epr)).is_some(),
            "{rating:?}"
        );
        assert!(config(maximum, present).permits(&offer), "{rating:?}");
    }
}

#[test]
fn new_accepts_legal_offers() {
    let ok = |spr: &[SourcePdo], epr: &[SourcePdo]| {
        Offer::new(spr, epr).unwrap_or_else(|| panic!("{spr:?} {epr:?}"))
    };
    let present = |spr: &[SourcePdo]| ok(spr, &[]).present_pdp().0;
    assert_eq!(present(&[fix(5_000, 900)]), 4_500);
    // §3.2.1: 15 W / 9 V rounded either way, and 20 W as in Table 3.3.
    assert_eq!(present(&[fix(5_000, 3_000), fix(9_000, 1_660)]), 15_000);
    assert_eq!(present(&[fix(5_000, 3_000), fix(9_000, 1_670)]), 15_000);
    ok(
        &[
            fix(5_000, 3_000),
            fix(9_000, 2_230),
            fix(15_000, 1_330),
            fix(20_000, 1_000),
        ],
        &[],
    );
    // §3.2.5.1: optional voltages up to 9 V, and more current than required.
    ok(
        &[fix(5_000, 5_000), fix(6_000, 5_000), fix(9_000, 5_000)],
        &[],
    );
    // 15 V is optional at 15 W, 20 V as well, independently (Table 3.2).
    ok(
        &[fix(5_000, 3_000), fix(9_000, 1_670), fix(20_000, 750)],
        &[],
    );
    // PPS without AVS where 15 V is not allowed (Tables 3.1 and 3.4).
    ok(
        &[fix(5_000, 3_000), fix(9_000, 2_220), pps(11_000, 2_200)],
        &[],
    );
    // Battery and Variable supplies up to 1.05 times the fixed voltage.
    ok(
        &[
            fix(5_000, 3_000),
            fix(9_000, 3_000),
            battery(3_300, 4_200, 15_000),
            battery(3_300, 9_450, 16_500),
            variable(4_400, 5_250, 3_000),
            variable(7_600, 9_450, 3_000),
        ],
        &[],
    );
    ok(
        &[
            fix(5_000, 3_000),
            fix(9_000, 3_000),
            fix(15_000, 3_000),
            fix(20_000, 4_750),
            avs(3_000, 4_750),
            pps(21_000, 4_750),
        ],
        &[
            fix(28_000, 5_000),
            fix(36_000, 5_000),
            fix(48_000, 5_000),
            epr_avs(48_000, 240),
        ],
    );
    // 28 V is optional up to 27 W (Table 3.7).
    ok(
        &[fix(5_000, 3_000)],
        &[fix(36_000, 750), epr_avs(36_000, 27)],
    );
    // Peak Current and PPS Power Limited are the application's business.
    let peak = SourceFixed::new(Millivolts(5_000), Milliamps(3_000))
        .with_peak_current(PeakCurrent::Overload1);
    ok(&[SourcePdo::Fixed(peak)], &[]);
}

#[test]
fn new_refuses_invalid_offers() {
    let refused = |spr: &[SourcePdo], epr: &[SourcePdo]| {
        assert_eq!(Offer::new(spr, epr), None, "{spr:?} {epr:?}");
    };
    let five = fix(5_000, 3_000);
    let nine = fix(9_000, 3_000);
    let full = [
        five,
        nine,
        fix(15_000, 3_000),
        fix(20_000, 5_000),
        avs(3_000, 5_000),
        pps(21_000, 5_000),
    ];
    assert!(Offer::new(&full, &[]).is_some());

    // §6.4.1.1: 5 V first, one object per voltage, in order.
    refused(&[], &[]);
    refused(&[nine], &[]);
    refused(&[variable(4_500, 5_000, 3_000)], &[]);
    refused(&[nine, five], &[]);
    refused(&[five, five], &[]);
    refused(&[five, fix(5_000, 2_000)], &[]);
    refused(&[five, fix(20_000, 5_000), fix(15_000, 3_000)], &[]);
    let (batt, var) = (battery(3_300, 5_000, 10_000), variable(4_500, 5_000, 2_000));
    assert!(Offer::new(&[five, batt, var], &[]).is_some());
    refused(&[five, var, batt], &[]);
    refused(&[five, batt, batt], &[]);
    refused(&[five, batt, battery(3_200, 5_000, 10_000)], &[]);
    let mut swapped = full;
    swapped.swap(4, 5);
    refused(&swapped, &[]);
    refused(&[five, SourcePdo::Fixed(SourceFixed(0))], &[]);
    refused(&[five, SourcePdo::Invalid(0xf000_0000)], &[]);
    let eight: Vec<_> = (0..8).map(|i| fix(5_000 + i * 500, 3_000)).collect();
    assert!(Offer::new(&eight[..7], &[]).is_some());
    refused(&eight, &[]);

    // The engine owns the device flags. Reserved bits stay clear.
    let flagged = SourceFixed::new(Millivolts(5_000), Milliamps(3_000));
    refused(&[SourcePdo::Fixed(flagged.with_dual_role_power(true))], &[]);
    refused(&[SourcePdo::Fixed(flagged.with_epr_capable(true))], &[]);
    refused(&[SourcePdo::Fixed(SourceFixed(flagged.0 | 1 << 22))], &[]);

    // Voltages and currents of §3.2.5.1 and Table 6.8.
    refused(&[five, fix(12_000, 3_000)], &[]);
    refused(&[five, fix(9_050, 3_000)], &[]);
    refused(&[five, fix(15_050, 3_000)], &[]);
    refused(&[five, fix(28_000, 3_000)], &[]);
    refused(&[fix(5_000, 5_010)], &[]);

    // §3.2.1, rule 2: more power at a lower voltage than rounding explains.
    refused(&[five, fix(9_000, 1_640)], &[]);
    refused(&[five, nine, fix(15_000, 1_000)], &[]);
    // Not only between neighbours.
    refused(
        &[fix(5_000, 5_000), fix(9_000, 2_780), fix(20_000, 1_200)],
        &[],
    );

    // Variable: at least 80 %, at most 1.05 times the fixed voltage and power.
    refused(&[five, nine, variable(7_550, 9_450, 3_000)], &[]);
    refused(&[five, nine, variable(9_000, 9_500, 1_000)], &[]);
    refused(&[five, variable(5_000, 4_900, 1_000)], &[]);
    refused(&[five, variable(0, 0, 1_000)], &[]);
    assert!(Offer::new(&[five, variable(4_500, 5_250, 3_000)], &[]).is_some());
    refused(&[five, variable(4_500, 5_250, 3_010)], &[]);
    // Battery: the same, and 5 A at its minimum voltage.
    assert!(Offer::new(&[five, battery(3_300, 5_250, 15_750)], &[]).is_some());
    refused(&[five, battery(3_300, 5_250, 16_000)], &[]);
    refused(&[five, battery(3_300, 5_300, 10_000)], &[]);
    refused(&[five, battery(3_000, 5_000, 15_250)], &[]);
    refused(&[five, battery(0, 5_000, 1_000)], &[]);
    refused(&[five, battery(4_500, 4_000, 1_000)], &[]);

    // SPR AVS repeats the fixed currents (Table 6.15).
    refused(&[five, nine, avs(3_000, 0)], &[]);
    let three = [five, nine, fix(15_000, 3_000)];
    let with = |more: &[SourcePdo]| [&three[..], more].concat();
    assert!(Offer::new(&with(&[avs(3_000, 0)]), &[]).is_some());
    refused(&with(&[avs(3_000, 2_250)]), &[]);
    refused(&with(&[avs(2_990, 0)]), &[]);
    refused(&with(&[avs(3_000, 0), avs(3_000, 0)]), &[]);
    let twenty = fix(20_000, 2_500);
    refused(&with(&[twenty, avs(3_000, 0)]), &[]);
    refused(&with(&[twenty, avs(3_000, 2_490)]), &[]);

    // PPS: ranges of Table 4.2, at least 1 A, no more than the reported PDP,
    // and SPR AVS next to it (§3.2.5.2).
    refused(&with(&[pps(16_000, 3_000)]), &[]);
    let with_pps = |pdo| with(&[avs(3_000, 0), pdo]);
    assert!(Offer::new(&with_pps(pps(16_000, 3_000)), &[]).is_some());
    assert!(Offer::new(&with_pps(pps(11_000, 1_000)), &[]).is_some());
    assert!(Offer::new(&with_pps(pps(11_000, 5_000)), &[]).is_some());
    refused(&with_pps(pps(16_000, 3_050)), &[]);
    refused(&with_pps(pps(11_000, 5_050)), &[]);
    refused(&with_pps(pps(11_000, 950)), &[]);
    refused(&with_pps(pps(5_900, 3_000)), &[]);
    refused(&with_pps(pps(12_000, 3_000)), &[]);
    let deprecated = Pps::new(Millivolts(3_300), Millivolts(11_000), Milliamps(3_000));
    refused(&with_pps(SourcePdo::Pps(deprecated)), &[]);
    refused(
        &with(&[avs(3_000, 0), pps(16_000, 2_000), pps(11_000, 2_000)]),
        &[],
    );
    refused(&with_pps(epr_avs(28_000, 45)), &[]);

    // The EPR list (§§3.2.5.3, 6.5.18, Table 6.16).
    let (v28, v36) = (fix(28_000, 5_000), fix(36_000, 5_000));
    assert!(Offer::new(&full, &[v28, v36, epr_avs(36_000, 180)]).is_some());
    refused(&full, &[v28]);
    refused(&full, &[epr_avs(28_000, 140)]);
    refused(&full, &[v28, v36]);
    refused(&full, &[epr_avs(28_000, 140), v28]);
    refused(&full, &[v36, v28, epr_avs(28_000, 140)]);
    refused(&full, &[v28, v28, epr_avs(28_000, 140)]);
    refused(&full, &[v28, v36, epr_avs(28_000, 140)]);
    refused(&full, &[v28, epr_avs(36_000, 140)]);
    refused(&full, &[v28, epr_avs(28_000, 141)]);
    refused(&full, &[v28, epr_avs(28_000, 0)]);
    refused(&full, &[fix(20_000, 5_000), epr_avs(20_000, 100)]);
    refused(&full, &[fix(28_000, 5_010), epr_avs(28_000, 140)]);
    refused(&full, &[fix(28_000, 0), epr_avs(28_000, 1)]);
    refused(
        &full,
        &[v28, v36, fix(48_000, 5_000), v36, epr_avs(48_000, 240)],
    );
    let low = EprAvs::new(Millivolts(14_900), Millivolts(28_000), Milliwatts(140_000));
    refused(&full, &[v28, SourcePdo::EprAvs(low)]);
    let SourcePdo::EprAvs(reserved) = epr_avs(28_000, 140) else {
        unreachable!()
    };
    refused(
        &full,
        &[v28, SourcePdo::EprAvs(EprAvs(reserved.0 | 1 << 16))],
    );
    // 100 W at 20 V needs as much above it.
    refused(&full, &[fix(28_000, 3_000), epr_avs(28_000, 84)]);
    // No optional voltages on an EPR port.
    refused(&[five, fix(6_000, 3_000)], &[v28, epr_avs(28_000, 140)]);
}

// §7.9.1.5
#[test]
fn zero_power_is_a_single_supply() {
    let none = fix(5_000, 0);
    let offer = Offer::new(&[none], &[]).unwrap();
    assert_eq!(offer.present_pdp(), Milliwatts(0));
    assert_eq!(Offer::new(&[none, fix(9_000, 3_000)], &[]), None);
    assert_eq!(Offer::new(&[fix(5_000, 10), fix(9_000, 0)], &[]), None);
    assert_eq!(
        Offer::new(&[none], &[fix(28_000, 1), epr_avs(28_000, 1)]),
        None
    );
    let adv = spr(&offer, CABLE_3A);
    assert_eq!(adv.reported_pdp(), Milliwatts(0));
    // It keeps the contract that it depends on, and no other.
    let five = spr(&Offer::new(&[fix(5_000, 3_000)], &[]).unwrap(), CABLE_3A);
    assert!(adv.honours(&ask(&five, rdo_fixed(1, 0)).unwrap()));
    assert!(!adv.honours(&ask(&five, rdo_fixed(1, 10)).unwrap()));
}

#[test]
fn present_pdp_never_falls_below_the_offer() {
    let offer = Offer::standard(rating(60_000, 45_000)).unwrap();
    let with = |mw| offer.with_present_pdp(Milliwatts(mw)).present_pdp().0;
    assert_eq!(with(60_000), 60_000);
    assert_eq!(with(30_000), 45_000);
    // EPR AVS carries the PDP exactly where the fixed currents round down.
    let offer = Offer::new(
        &[fix(5_000, 3_000)],
        &[fix(28_000, 5_000), fix(36_000, 4_020), epr_avs(36_000, 145)],
    );
    assert_eq!(offer.unwrap().present_pdp(), Milliwatts(145_000));
}

fn full_spr() -> Offer {
    Offer::new(
        &[
            fix(5_000, 3_000),
            fix(9_000, 3_000),
            fix(15_000, 5_000),
            fix(20_000, 5_000),
            avs(5_000, 5_000),
            pps(21_000, 5_000),
        ],
        &[],
    )
    .unwrap()
}

#[test]
fn cable_limits_every_supply() {
    let adv = spr(&full_spr(), CABLE_3A);
    assert_eq!(
        pdos(adv.words()),
        [
            fix(5_000, 3_000),
            fix(9_000, 3_000),
            fix(15_000, 3_000),
            fix(20_000, 3_000),
            avs(3_000, 3_000),
            pps(21_000, 3_000),
        ]
    );
    assert_eq!(adv.reported_pdp(), Milliwatts(60_000));
    assert_eq!(spr(&full_spr(), CABLE_5A).words(), &full_spr().spr[..6]);

    // Battery power at the lowest voltage, and flags of the other supplies.
    let peak = |mv, ma| {
        SourcePdo::Fixed(
            SourceFixed::new(Millivolts(mv), Milliamps(ma))
                .with_peak_current(PeakCurrent::Overload2),
        )
    };
    let offer = Offer::new(
        &[
            peak(5_000, 5_000),
            peak(9_000, 5_000),
            battery(5_550, 9_000, 27_750),
            variable(8_000, 9_000, 5_000),
        ],
        &[],
    );
    assert_eq!(
        pdos(spr(&offer.unwrap(), CABLE_3A).words()),
        [
            peak(5_000, 3_000),
            peak(9_000, 3_000),
            battery(5_550, 9_000, 16_500), // 16.65 W in steps of 250 mW
            variable(8_000, 9_000, 3_000),
        ]
    );

    // The reported PDP falls to 45 W, and 20 V Prog follows it, not the cable.
    let limited = Pps::new(Millivolts(5_000), Millivolts(21_000), Milliamps(3_750))
        .with_power_limited(POWER_LIMITED);
    let offer = Offer::new(
        &[
            fix(5_000, 3_000),
            fix(9_000, 3_000),
            fix(15_000, 5_000),
            avs(5_000, 0),
            SourcePdo::Pps(limited),
        ],
        &[],
    )
    .unwrap();
    let adv = spr(&offer, CABLE_3A);
    let Some(SourcePdo::Pps(p)) = pdos(adv.words()).last().copied() else {
        panic!()
    };
    assert_eq!(p.max_current(), Milliamps(2_250));
    assert!(p.power_limited());
}

#[test]
fn deferral_and_revision_remove_apdos() {
    let offer = full_spr();
    let words = |terms: Terms| {
        let adv = Advertisement::new(&offer, &config(100_000, 100_000), terms);
        pdos(adv.words())
    };
    let base = terms(Mode::Spr, CABLE_5A);
    let fixed = &pdos(&offer.spr)[..4];
    let (avs, pps) = (avs(5_000, 5_000), pps(21_000, 5_000));
    for (a, p, expected) in [
        (false, false, &[][..]),
        (true, false, &[avs]),
        (false, true, &[pps]),
        (true, true, &[avs, pps]),
    ] {
        let terms = Terms {
            avs: a,
            pps: p,
            ..base
        };
        assert_eq!(words(terms), [fixed, expected].concat());
    }
    let legacy = Terms {
        revision: SpecRevision::Rev2,
        ..base
    };
    assert_eq!(words(legacy), fixed);
}

#[test]
fn offer_with_pps() {
    let pps = |maximum, avs, pps| {
        let rating = Rating {
            avs,
            pps,
            ..rating(maximum, maximum)
        };
        Offer::standard(rating).unwrap().pps()
    };
    assert!(pps(27_000, false, true));
    assert!(pps(240_000, false, true));
    assert!(!pps(15_000, true, true)); // Table 3.4: none up to 15 W
    assert!(!pps(100_000, true, false));
    assert!(full_spr().pps());
}

#[test]
fn offer_with_programmable_supplies() {
    let programmable = |maximum, avs, pps| {
        let rating = Rating {
            avs,
            pps,
            ..rating(maximum, maximum)
        };
        Offer::standard(rating).unwrap().programmable()
    };
    assert!(programmable(100_000, true, false));
    assert!(programmable(27_000, false, true)); // PPS alone
    assert!(!programmable(27_000, true, false)); // Table 3.1: no AVS up to 27 W
    assert!(!programmable(100_000, false, false));
    // EPR AVS is never deferred.
    let offer = Offer::standard(rating(240_000, 240_000)).unwrap();
    assert!(matches!(
        pdos(&offer.epr).last(),
        Some(SourcePdo::EprAvs(_))
    ));
    assert!(!offer.programmable() && !offer.pps());
}

#[test]
fn epr_capable_as_sent() {
    let sent = |maximum, mode, revision| {
        let offer = Offer::standard(rating(15_000, 15_000)).unwrap();
        let terms = Terms {
            revision,
            ..terms(mode, CABLE_3A)
        };
        Advertisement::new(&offer, &config(maximum, maximum), terms).epr_capable()
    };
    // Whatever the cable, but not to a PD 2.0 sink.
    assert!(sent(140_000, Mode::Spr, SpecRevision::Rev3));
    assert!(sent(140_000, Mode::Epr, SpecRevision::Rev3));
    assert!(!sent(140_000, Mode::Spr, SpecRevision::Rev2));
    assert!(!sent(100_000, Mode::Spr, SpecRevision::Rev3));
}

#[test]
fn device_flags_of_the_first_supply() {
    let first = |config: &Config, unconstrained, revision, unchunked| {
        let offer = Offer::standard(rating(15_000, 15_000))
            .unwrap()
            .with_unconstrained_power(unconstrained);
        let terms = Terms {
            revision,
            unchunked,
            ..terms(Mode::Spr, CABLE_3A)
        };
        Advertisement::new(&offer, config, terms).words()[0] >> 20
    };
    let plain = config(15_000, 15_000);
    let all = Config {
        usb_communications: true,
        dual_role_data: false,
        dual_role_power: false,
        usb_suspend: true,
        // EPR Capable stays set with a cable that is not (Table 6.8).
        ..config(140_000, 140_000)
    };
    use SpecRevision::{Rev2, Rev3};
    assert_eq!(first(&plain, false, Rev3, false), 0);
    assert_eq!(first(&plain, true, Rev3, false), 1 << 7);
    assert_eq!(first(&plain, false, Rev3, true), 1 << 4);
    assert_eq!(first(&all, true, Rev3, true), 0b01_1101_1000);
    // PD 2.0 V1.3, Table 6-6: B24…22 are reserved.
    assert_eq!(first(&all, true, Rev2, true), 0b01_1100_0000);
}

#[test]
fn epr_list_is_padded() {
    let offer = Offer::standard(Rating {
        pps: true,
        ..rating(140_000, 140_000)
    })
    .unwrap();
    let port = config(140_000, 140_000);
    let adv = Advertisement::new(&offer, &port, terms(Mode::Epr, EPR_CABLE));
    // Four fixed supplies, AVS, PPS, one free slot, 28 V and AVS.
    assert_eq!(adv.words().len(), 9);
    assert_eq!(adv.words()[6], 0);
    assert_eq!(
        pdos(&adv.words()[7..]),
        [fix(28_000, 5_000), epr_avs(28_000, 140)]
    );
    assert!(SourceFixed(adv.words()[0]).epr_capable());
    assert_eq!(adv.reported_pdp(), Milliwatts(140_000));
    let (bytes, len) = adv.block();
    assert_eq!(len, 36); // Figure 6.8
    assert_eq!(bytes[28..32], fix(28_000, 5_000).raw().to_le_bytes());
    assert_eq!(bytes[36..], [0; 8]);

    // Without EPR supplies: seven objects (§7.30.2).
    let without = |terms| Advertisement::new(&offer, &port, terms);
    for terms in [
        Terms {
            epr_supplies: false,
            ..terms(Mode::Epr, EPR_CABLE)
        },
        terms(Mode::Epr, CABLE_5A),
        // An "EPR" cable must also carry 5 A (§7.30.1.2, step 10).
        terms(
            Mode::Epr,
            CableLimit {
                epr: true,
                ..CABLE_3A
            },
        ),
    ] {
        let adv = without(terms);
        assert_eq!((adv.words().len(), adv.block().1), (7, 28));
        assert_eq!(pdos(adv.words()).len(), 6);
    }
    assert_eq!(without(terms(Mode::Spr, EPR_CABLE)).words().len(), 6);
}

// §3.2.5.3, rules 3, 4 and 6.
#[test]
fn epr_mode_offers_5a_at_20v() {
    let sprs = [
        fix(5_000, 3_000),
        fix(9_000, 3_000),
        fix(15_000, 3_000),
        fix(20_000, 4_750),
        avs(3_000, 4_750),
        pps(21_000, 4_750),
    ];
    let raised = [fix(20_000, 5_000), avs(3_000, 5_000), pps(21_000, 5_000)];
    let offer = Offer::new(&sprs, &[fix(28_000, 5_000), epr_avs(28_000, 140)]).unwrap();
    assert_eq!(pdos(epr(&offer).words())[3..6], raised);
    assert_eq!(pdos(spr(&offer, EPR_CABLE).words())[3..], sprs[3..]);
    // A 100 W port without EPR supplies has to declare what it can do.
    let offer = Offer::new(&sprs, &[]).unwrap();
    assert_eq!(pdos(epr(&offer).words())[3..], sprs[3..]);
    let offer = offer.with_present_pdp(SPR_PDP);
    assert_eq!(pdos(epr(&offer).words())[3..], raised);
    // Holding back all power, or having less of it, leaves 20 V alone.
    let less = Offer::standard(rating(140_000, 90_000)).unwrap();
    let held = less.with_present_pdp(Milliwatts(140_000));
    for offer in [less, held] {
        assert_eq!(currents(epr(&offer).words())[3], (20, 4_500));
    }
}

#[test]
fn requests_for_fixed_supplies() {
    let adv = spr(&full_spr(), CABLE_3A);
    let request = ask(&adv, rdo_fixed(2, 3_000)).unwrap();
    assert_eq!(request.voltage(), Millivolts(9_000));
    assert_eq!(request.current(), Milliamps(3_000));
    assert_eq!(request.mode(), Mode::Spr);
    assert!(request.spr_object());
    assert!(!request.capability_mismatch());
    assert_eq!(ask(&adv, rdo_fixed(2, 3_010)), Err(Refusal::Reject));
    assert_eq!(ask(&adv, rdo_fixed(2, 10_230)), Err(Refusal::Reject));

    // Tables 6.19 to 6.22: ignore GiveBack, the deprecated maximum and the
    // reserved bits. A mismatch does not widen the limit.
    let noise = 1 << 27 | 0b11 << 20 | 0x3ff;
    let raw = rdo_fixed(2, 3_000).0 | noise;
    assert_eq!(ask(&adv, Rdo(raw)).unwrap().current(), Milliamps(3_000));
    let mismatch = Rdo(rdo_fixed(2, 3_000).0 | 1 << 26);
    assert!(ask(&adv, mismatch).unwrap().capability_mismatch());
    let mismatch = Rdo(rdo_fixed(2, 3_010).0 | 1 << 26);
    assert_eq!(ask(&adv, mismatch), Err(Refusal::Reject));
}

// §§6.4.2.1.5 and 7.9.2
#[test]
fn object_positions_in_spr() {
    let adv = spr(&full_spr(), CABLE_3A);
    for (position, expected) in [
        (0, Refusal::Reject),
        (7, Refusal::Reject), // not advertised
        (8, Refusal::HardReset),
        (11, Refusal::HardReset),
        (15, Refusal::HardReset),
    ] {
        assert_eq!(adv.request(Rdo(position << 28), None), Err(expected));
    }
    // An EPR_Request in SPR Mode (§9.2.3.9).
    assert_eq!(
        adv.request(rdo_fixed(1, 0), Some(adv.words()[0])),
        Err(Refusal::HardReset)
    );
}

// §§7.30.3, 7.30.5 and 7.30.7.3
#[test]
fn epr_requests_repeat_the_pdo() {
    let adv = epr(&Offer::standard(rating(240_000, 240_000)).unwrap());
    let words = adv.words();
    assert_eq!(words.len(), 11);
    let request = adv.request(rdo_fixed(10, 5_000), Some(words[9])).unwrap();
    assert_eq!(request.voltage(), Millivolts(48_000));
    assert!(!request.spr_object());
    assert_eq!(request.mode(), Mode::Epr);
    assert!(ask(&adv, rdo_fixed(1, 3_000)).unwrap().spr_object());
    let hard_reset = Err(Refusal::HardReset);
    assert_eq!(
        adv.request(rdo_fixed(10, 5_000), Some(words[9] ^ 1)),
        hard_reset
    );
    // The copy includes the device flags.
    assert_eq!(
        adv.request(rdo_fixed(1, 0), Some(words[0] ^ 1 << 23)),
        hard_reset
    );
    // A Request, even for an SPR object.
    assert_eq!(adv.request(rdo_fixed(1, 0), None), hard_reset);
    // Padding and positions outside the list match nothing but zero.
    for position in [0, 5, 12, 15] {
        let rdo = Rdo(position << 28);
        assert_eq!(adv.request(rdo, Some(0)), Err(Refusal::Reject));
        assert_eq!(adv.request(rdo, Some(words[0])), hard_reset);
    }
}

#[test]
fn requests_for_range_supplies() {
    let offer = Offer::new(
        &[
            fix(5_000, 3_000),
            fix(9_000, 3_000),
            battery(4_400, 8_400, 13_250),
            variable(8_000, 9_450, 2_000),
        ],
        &[],
    )
    .unwrap();
    let adv = spr(&offer, CABLE_3A);
    let battery = |mw| Rdo::battery(position(3), Milliwatts(mw), FLAGS);
    // 3 A at 4.4 V is 13.2 W, or 13 W in steps of 250 mW.
    assert_eq!(pdos(adv.words())[2], self::battery(4_400, 8_400, 13_000));
    let request = ask(&adv, battery(13_000)).unwrap();
    assert_eq!(request.voltage(), Millivolts(8_400));
    assert_eq!(request.current(), Milliamps(2_954));
    assert_eq!(ask(&adv, battery(13_250)), Err(Refusal::Reject));
    let request = ask(&adv, rdo_fixed(4, 2_000)).unwrap();
    assert_eq!(request.voltage(), Millivolts(9_450));
    assert_eq!(request.current(), Milliamps(2_000));
    assert_eq!(ask(&adv, rdo_fixed(4, 2_010)), Err(Refusal::Reject));
}

// Table 6.21 and §4.1.3.2.2 (iPpsCLMin)
#[test]
fn requests_for_pps() {
    let adv = spr(&full_spr(), CABLE_3A);
    let request = ask(&adv, rdo_pps(6, 5_020, 1_000)).unwrap();
    assert_eq!(request.voltage(), Millivolts(5_020));
    assert_eq!(request.current(), Milliamps(1_000));
    for (mv, ma, ok) in [
        (21_000, 3_000, true),
        (21_020, 3_000, false),
        (5_000, 3_000, true),
        (4_980, 3_000, false),
        (9_000, 3_050, false),
        (9_000, 950, false),
        (9_000, 0, false),
    ] {
        assert_eq!(ask(&adv, rdo_pps(6, mv, ma)).is_ok(), ok, "{mv} {ma}");
    }
}

// Tables 3.1 (note 2), 6.15 and 6.22
#[test]
fn requests_for_spr_avs() {
    let offer = |maximum, present| {
        Offer::standard(Rating {
            avs: true,
            ..rating(maximum, present)
        })
        .unwrap()
    };
    // 100 W: 3 A below 15 V, 5 A from exactly 15.0 V.
    let adv = spr(&offer(100_000, 100_000), CABLE_5A);
    for (mv, ma, ok) in [
        (9_000, 3_000, true),
        (8_900, 1_000, false),
        (14_900, 3_050, false),
        (15_000, 5_000, true),
        (15_000, 5_050, false),
        (20_000, 5_000, true),
        (20_100, 1_000, false),
        (12_000, 0, true),
    ] {
        assert_eq!(ask(&adv, rdo_avs(5, mv, ma)).is_ok(), ok, "{mv} {ma}");
    }
    // 20 W: 1.34 A up to 15.0 V, which still belongs to the lower range too.
    let adv = spr(&offer(80_000, 20_000), CABLE_5A);
    for (mv, ma, ok) in [
        (15_000, 1_300, true),
        (15_000, 1_350, false),
        (15_100, 1_000, true),
        (15_100, 1_050, false),
    ] {
        assert_eq!(ask(&adv, rdo_avs(5, mv, ma)).is_ok(), ok, "{mv} {ma}");
    }
    // Up to 45 W it stops at 15 V.
    let adv = spr(&offer(45_000, 45_000), CABLE_5A);
    assert!(ask(&adv, rdo_avs(4, 15_000, 3_000)).is_ok());
    assert_eq!(ask(&adv, rdo_avs(4, 15_100, 0)), Err(Refusal::Reject));
    // Bits 10…9 must be zero: 100 mV steps in units of 25 mV.
    for offset in 1..4 {
        let rdo = Rdo(rdo_avs(4, 12_000, 1_000).0 + (offset << 9));
        assert_eq!(ask(&adv, rdo), Err(Refusal::Reject));
    }
}

// §3.2.5.3, rule 7, and Figure 3.3
#[test]
fn requests_for_epr_avs() {
    let adv = epr(&Offer::standard(rating(140_000, 140_000)).unwrap());
    assert_eq!(adv.words()[4..7], [0; 3]);
    for (mv, ma, ok) in [
        (14_900, 1_000, false),
        (15_000, 5_000, true),
        (15_000, 5_050, false),
        (28_000, 5_000, true),
        (28_100, 1_000, false),
        (20_000, 5_000, true),
        (20_000, 6_350, false),
    ] {
        assert_eq!(ask(&adv, rdo_avs(9, mv, ma)).is_ok(), ok, "{mv} {ma}");
    }
    // 180 W and up to 48 V: the PDP limits the current above 36 V.
    let adv = epr(&Offer::standard(rating(240_000, 180_000)).unwrap());
    for (mv, ma, ok) in [
        (36_000, 5_000, true),
        (36_100, 5_000, false), // 180.5 W
        (36_100, 4_950, true),
        (48_000, 3_750, true),
        (48_000, 3_800, false),
    ] {
        assert_eq!(ask(&adv, rdo_avs(11, mv, ma)).is_ok(), ok, "{mv} {ma}");
    }
}

#[test]
fn any_request_from_the_wire() {
    let mut random = Random(0x2545_f491_4f6c_dd1d);
    let offers = [
        full_spr(),
        Offer::new(&[fix(5_000, 0)], &[]).unwrap(),
        Offer::new(
            &[
                fix(5_000, 5_000),
                battery(50, 5_250, 250),
                variable(4_200, 5_250, 5_000),
            ],
            &[],
        )
        .unwrap(),
        Offer::standard(Rating {
            pps: true,
            ..rating(240_000, 240_000)
        })
        .unwrap(),
    ];
    let mut accepted = 0;
    for _ in 0..400_000 {
        let offer = &offers[random.below(4) as usize];
        let adv = if random.below(2) == 0 {
            spr(offer, CABLE_5A)
        } else {
            epr(offer)
        };
        let rdo = Rdo(random.next());
        let echo = match random.below(8) {
            0 => None,
            1 => Some(random.next()),
            _ => (adv.mode() == Mode::Epr).then(|| {
                let index = (rdo.0 >> 28).wrapping_sub(1) as usize;
                adv.words().get(index).copied().unwrap_or(0)
            }),
        };
        let Ok(request) = adv.request(rdo, echo) else {
            continue;
        };
        accepted += 1;
        assert!(request.current() <= MAX_CURRENT);
        assert!(request.voltage() >= DEFAULT_VOLTAGE);
        assert!(microwatts(request.voltage(), request.current()) <= 252_000_000);
        assert_eq!(echo.is_some(), adv.mode() == Mode::Epr);
        assert!(adv.honours(&request));
        let _ = request.transition(Some(&request));
    }
    assert!(accepted > 1_000, "{accepted}");
}

// Figure 9.17, note 3: voltage and current are still included.
#[test]
fn contracts_that_stay_in_force() {
    let offer = |maximum, present| {
        Offer::standard(Rating {
            pps: true,
            ..rating(maximum, present)
        })
        .unwrap()
    };
    let full = spr(&offer(100_000, 100_000), CABLE_5A);
    let reduced = spr(&offer(100_000, 44_000), CABLE_5A);
    let honours = |adv: &Advertisement, rdo| adv.honours(&ask(&full, rdo).unwrap());
    // Fixed: 20 V falls from 5 A to 2.2 A.
    assert!(honours(&reduced, rdo_fixed(4, 2_200)));
    assert!(!honours(&reduced, rdo_fixed(4, 2_210)));
    assert!(honours(&reduced, rdo_fixed(2, 3_000)));
    // AVS and PPS, the latter in another position.
    assert!(honours(&reduced, rdo_avs(5, 9_000, 2_900)));
    assert!(!honours(&reduced, rdo_avs(5, 9_000, 3_000)));
    assert!(honours(&reduced, rdo_pps(6, 11_000, 3_000)));
    assert!(!honours(&reduced, rdo_pps(6, 11_020, 3_000)));
    assert!(honours(&reduced, rdo_pps(6, 21_000, 2_200)));
    // A fixed supply does not replace PPS, which has a current limit.
    let terms = Terms {
        pps: false,
        ..terms(Mode::Spr, CABLE_5A)
    };
    let port = config(100_000, 100_000);
    let without = Advertisement::new(&offer(100_000, 100_000), &port, terms);
    assert!(!honours(&without, rdo_pps(6, 9_000, 3_000)));

    // Device flags may change. A range must stay the same.
    let ranges = |min, unconstrained| {
        let pdos = [fix(5_000, 3_000), variable(min, 5_250, 2_000)];
        let offer = Offer::new(&pdos, &[]).unwrap();
        spr(&offer.with_unconstrained_power(unconstrained), CABLE_3A)
    };
    let old = ranges(4_500, false);
    for rdo in [rdo_fixed(1, 3_000), rdo_fixed(2, 2_000)] {
        let active = ask(&old, rdo).unwrap();
        assert!(ranges(4_500, true).honours(&active));
        assert_eq!(ranges(4_600, true).honours(&active), rdo.0 >> 28 == 1);
    }

    // Leaving EPR Mode: SPR objects can stay, EPR objects cannot (§7.30.5).
    let supplies = Offer::standard(rating(240_000, 240_000)).unwrap();
    let in_epr = epr(&supplies);
    let withdrawn = Advertisement::new(
        &supplies,
        &config(240_000, 240_000),
        Terms {
            epr_supplies: false,
            ..self::terms(Mode::Epr, EPR_CABLE)
        },
    );
    for (rdo, stays) in [
        (rdo_fixed(4, 5_000), true),
        (rdo_fixed(8, 1_000), false),
        (rdo_avs(11, 20_000, 1_000), false),
    ] {
        let active = ask(&in_epr, rdo).unwrap();
        assert_eq!(withdrawn.honours(&active), stays);
        assert_eq!(spr(&supplies, EPR_CABLE).honours(&active), stays);
    }
}

#[test]
fn transition_times() {
    let ms = Duration::from_millis;
    let supplies = Offer::standard(Rating {
        pps: true,
        ..rating(240_000, 50_000)
    })
    .unwrap();
    let (s, e) = (spr(&supplies, CABLE_3A), epr(&supplies));
    assert_eq!(progs(s.words()), [(16, 3_000), (21, 2_500)]);
    let time = |from: Option<(&Advertisement, Rdo)>, to: (&Advertisement, Rdo)| {
        let old = from.map(|(adv, rdo)| ask(adv, rdo).unwrap());
        let t = ask(to.0, to.1).unwrap().transition(old.as_ref());
        (t.lead, t.limit)
    };
    let (wait, now) = (SRC_TRANSITION, ms(0));
    assert!((ms(25)..=ms(35)).contains(&wait));

    // §§4.5.1.1 and 4.5.1.3: from default 5 V, up, down and unchanged.
    for (from, to) in [
        (None, rdo_fixed(1, 3_000)),
        (None, rdo_fixed(4, 2_500)),
        (Some((&s, rdo_fixed(1, 3_000))), rdo_fixed(3, 1_000)),
        (Some((&s, rdo_fixed(3, 3_000))), rdo_fixed(1, 3_000)),
        (Some((&s, rdo_fixed(3, 3_000))), rdo_fixed(3, 3_000)),
        // Large AVS steps, and AVS to fixed.
        (None, rdo_avs(5, 9_000, 1_000)),
        (
            Some((&s, rdo_avs(5, 9_000, 1_000))),
            rdo_avs(5, 10_100, 1_000),
        ),
        (
            Some((&s, rdo_avs(5, 10_100, 1_000))),
            rdo_avs(5, 9_000, 1_000),
        ),
        (Some((&s, rdo_avs(5, 9_000, 1_000))), rdo_fixed(2, 1_000)),
        // Entering PPS, changing the APDO and leaving PPS.
        (None, rdo_pps(6, 5_000, 1_000)),
        (Some((&s, rdo_fixed(1, 3_000))), rdo_pps(6, 5_000, 1_000)),
        (
            Some((&s, rdo_pps(6, 9_000, 1_000))),
            rdo_pps(7, 9_000, 1_000),
        ),
        (
            Some((&s, rdo_pps(6, 9_000, 1_000))),
            rdo_avs(5, 9_000, 1_000),
        ),
        (Some((&s, rdo_pps(6, 9_000, 1_000))), rdo_fixed(2, 1_000)),
    ] {
        assert_eq!(time(from, (&s, to)), (wait, ms(325)), "{from:?} {to:?}");
    }
    // Table 4.7: 760 ms in EPR Mode, also into it from an SPR contract.
    for (from, to) in [
        (Some((&e, rdo_fixed(4, 2_500))), rdo_fixed(8, 1_000)),
        (Some((&s, rdo_fixed(4, 2_500))), rdo_fixed(4, 2_500)),
        (Some((&e, rdo_fixed(10, 1_000))), rdo_pps(6, 5_000, 1_000)),
        (
            Some((&e, rdo_avs(11, 15_000, 1_000))),
            rdo_avs(11, 48_000, 1_000),
        ),
    ] {
        assert_eq!(time(from, (&e, to)), (wait, ms(760)), "{from:?} {to:?}");
    }
    // After leaving EPR Mode the sink is back to the SPR timeout.
    let back = time(Some((&e, rdo_fixed(4, 2_500))), (&s, rdo_fixed(1, 3_000)));
    assert_eq!(back, (wait, ms(325)));

    // §4.5.1.2: up to 1 V either way. Wait only if the current falls.
    for (from, to, lead) in [
        (rdo_avs(5, 9_000, 1_000), rdo_avs(5, 10_000, 1_000), now),
        (rdo_avs(5, 10_000, 1_000), rdo_avs(5, 9_000, 1_500), now),
        (rdo_avs(5, 9_000, 1_000), rdo_avs(5, 10_000, 950), wait),
        (rdo_avs(5, 9_000, 1_000), rdo_avs(5, 9_000, 1_000), now),
        // Table 4.6 uses the same step from a fixed supply.
        (rdo_fixed(2, 1_000), rdo_avs(5, 10_000, 1_000), now),
        (rdo_fixed(2, 1_010), rdo_avs(5, 10_000, 1_000), wait),
    ] {
        assert_eq!(time(Some((&s, from)), (&s, to)), (lead, ms(50)));
        assert_eq!(time(Some((&e, from)), (&e, to)), (lead, ms(50)));
    }
    let (from, to) = (rdo_avs(11, 48_000, 1_000), rdo_avs(11, 47_000, 1_000));
    assert_eq!(time(Some((&e, from)), (&e, to)), (now, ms(50)));

    // §4.5.2, within one APDO: up to 0.5 V, more, and the current limit.
    for (from, to, limit) in [
        ((9_000, 1_000), (9_500, 1_000), 25),
        ((9_500, 1_000), (9_000, 1_000), 25),
        ((9_000, 1_000), (9_000, 1_000), 25),
        ((9_000, 1_000), (9_520, 1_000), 275),
        ((9_520, 1_000), (9_000, 1_000), 275),
        ((9_000, 1_000), (9_000, 1_050), 250),
        ((9_000, 1_050), (9_020, 1_000), 250),
        ((9_000, 1_000), (16_000, 1_050), 275),
    ] {
        let (from, to) = (rdo_pps(6, from.0, from.1), rdo_pps(6, to.0, to.1));
        for adv in [&s, &e] {
            assert_eq!(time(Some((adv, from)), (adv, to)), (now, ms(limit)));
        }
    }
}

#[test]
fn config_validation() {
    let ok = |config: Config| config.validate(true);
    let captive = |ma, epr| CableConnection::Captive {
        max_current: Milliamps(ma),
        epr,
    };
    assert!(ok(config(500, 500)));
    assert!(!ok(config(499, 499)));
    assert!(ok(config(100_000, 100_000)));
    assert!(ok(config(240_000, 240_000)));
    assert!(!ok(config(240_500, 240_500)));
    assert!(ok(config(60_000, 15_000)));
    assert!(!ok(config(60_000, 60_500)));
    // Table 6.30: a DPS port is a Managed Capability Port.
    let dps = |guaranteed| Config {
        dynamic_power: true,
        ..config(60_000, guaranteed)
    };
    assert!(ok(dps(45_000)));
    assert!(!ok(dps(60_000)));
    // §3.2.5.3: EPR from 100 W, and nothing above it without EPR.
    let with_epr = |maximum, epr| Config {
        epr,
        ..config(maximum, maximum)
    };
    assert!(ok(with_epr(100_000, true)));
    assert!(!ok(with_epr(99_500, true)));
    assert!(!ok(with_epr(100_500, false)));

    let with_cable = |maximum, cable| Config {
        cable,
        ..config(maximum, maximum)
    };
    for (maximum, cable, vconn, expected) in [
        (100_000, CableConnection::Marked, false, false),
        (100_000, CableConnection::Unmarked, false, true),
        (140_000, CableConnection::Unmarked, false, false),
        (140_000, CableConnection::Unmarked, true, true),
        (100_000, captive(3_000, false), false, true),
        (100_000, captive(2_990, false), false, false),
        (100_000, captive(5_010, false), false, false),
        (140_000, captive(5_000, true), false, true),
        (140_000, captive(5_000, false), true, false),
        (140_000, captive(3_000, true), true, false),
    ] {
        let config = with_cable(maximum, cable);
        assert_eq!(config.validate(vconn), expected, "{cable:?} {vconn}");
    }
    let mut invalid = config(15_000, 15_000);
    invalid.extended.battery_info = 5;
    assert!(!ok(invalid));

    assert_eq!(config(60_000, 60_000).initial_cable(), CABLE_3A);
    let initial = |cable| with_cable(60_000, cable).initial_cable();
    assert_eq!(initial(CableConnection::Unmarked), CABLE_3A);
    assert_eq!(initial(captive(5_000, true)), EPR_CABLE);
}

#[test]
fn offers_within_the_port() {
    let permits = |maximum, guaranteed, spr: &[SourcePdo], epr: &[SourcePdo]| {
        let offer = Offer::new(spr, epr).unwrap();
        config(maximum, guaranteed).permits(&offer)
    };
    let (v5, v9, v15) = (fix(5_000, 3_000), fix(9_000, 3_000), fix(15_000, 3_000));
    // Tables 3.1 and 3.6: a voltage needs a large enough port.
    assert!(permits(15_000, 15_000, &[v5], &[]));
    assert!(!permits(14_500, 14_500, &[v5], &[]));
    let low9 = fix(9_000, 1_660);
    assert!(!permits(15_000, 15_000, &[v5, low9], &[]));
    assert!(permits(15_500, 15_500, &[v5, low9], &[]));
    assert!(!permits(15_000, 15_000, &[v5, fix(6_000, 2_500)], &[]));
    assert!(permits(15_500, 15_500, &[v5, fix(6_000, 2_500)], &[]));
    let low15 = fix(15_000, 1_800);
    assert!(!permits(27_000, 27_000, &[v5, v9, low15], &[]));
    assert!(permits(27_500, 27_500, &[v5, v9, low15], &[]));
    let all = [v5, v9, v15, fix(20_000, 2_250)];
    assert!(!permits(45_000, 45_000, &all, &[]));
    assert!(permits(45_500, 45_500, &all, &[]));
    let supplies = [fix(28_000, 3_000), fix(36_000, 2_500), epr_avs(36_000, 90)];
    assert!(!permits(140_000, 140_000, &all, &supplies));
    assert!(permits(140_500, 140_500, &all, &supplies));
    assert!(!permits(100_000, 100_000, &all, &supplies));
    // §3.2.5.1, rule 5.
    assert!(!permits(140_000, 140_000, &[v5, fix(6_000, 2_500)], &[]));

    // Tables 3.4 and 3.5.
    let with_pps = |max| [v5, v9, v15, avs(3_000, 0), pps(max, 2_000)];
    for (maximum, guaranteed, max, expected) in [
        (45_000, 45_000, 11_000, true),
        (45_000, 45_000, 21_000, false),
        (45_500, 45_500, 11_000, false),
        (100_000, 44_500, 11_000, true),
        (100_000, 45_000, 11_000, false),
        (100_000, 45_000, 16_000, true),
        (100_000, 45_000, 21_000, true),
    ] {
        let allowed = permits(maximum, guaranteed, &with_pps(max), &[]);
        assert_eq!(allowed, expected, "{maximum} {guaranteed} {max}");
    }
    let pps60 = [
        v5,
        v9,
        v15,
        fix(20_000, 3_000),
        avs(3_000, 3_000),
        pps(16_000, 3_000),
    ];
    assert!(permits(60_000, 59_500, &pps60, &[]));
    assert!(!permits(60_000, 60_000, &pps60, &[]));

    let offer = Offer::standard(rating(15_000, 15_000)).unwrap();
    let declared = offer.with_present_pdp(Milliwatts(15_500));
    assert!(!config(15_000, 15_000).permits(&declared));
}

// Tables 6.29, 6.30 and 6.59, §§3.2.2, 3.2.3 and 7.26.2
#[test]
fn source_information() {
    let info = |config: &Config, offer: &Offer, cable| {
        let adv = Advertisement::new(offer, config, terms(Mode::Spr, cable));
        config.source_info(offer, cable, &adv)
    };
    // A guaranteed 7.5 W port reports 7 W, not 8 W.
    let port = config(7_500, 7_500);
    let offer = Offer::standard(rating(7_500, 7_500)).unwrap();
    let got = info(&port, &offer, CABLE_3A);
    assert_eq!(got.sido1, 1 << 31 | 7 << 16 | 7 << 8 | 7);
    assert_eq!(got.sido2, Some(1 << 31 | 15 << 9 | 15));
    assert_eq!(port.pdp_ratings(), (7, 0));

    // A guaranteed 100 W port: 60 W with a 3 A cable.
    let port = config(100_000, 100_000);
    let offer = Offer::standard(rating(100_000, 100_000)).unwrap();
    for (cable, w) in [(CABLE_3A, 60), (CABLE_5A, 100), (EPR_CABLE, 100)] {
        let got = info(&port, &offer, cable);
        assert_eq!((got.present_pdp_w(), got.reported_pdp_w()), (w, w));
    }
    assert_eq!(port.pdp_ratings(), (100, 0));

    // EPR: the present PDP does not depend on the mode, the reported one does.
    let port = config(140_000, 140_000);
    let offer = Offer::standard(rating(140_000, 140_000)).unwrap();
    for (cable, present, reported) in [
        (CABLE_3A, 60, 60),
        (CABLE_5A, 100, 100),
        (EPR_CABLE, 140, 100),
    ] {
        let got = info(&port, &offer, cable);
        assert_eq!(got.max_pdp_w(), 140);
        assert_eq!(
            (got.present_pdp_w(), got.reported_pdp_w()),
            (present, reported)
        );
    }
    let adv = Advertisement::new(&offer, &port, terms(Mode::Epr, EPR_CABLE));
    let got = port.source_info(&offer, EPR_CABLE, &adv);
    assert_eq!((got.present_pdp_w(), got.reported_pdp_w()), (140, 140));
    assert_eq!(port.pdp_ratings(), (100, 140));

    // A managed DPS port that offers less than it could.
    let port = Config {
        dynamic_power: true,
        ..config(65_000, 30_500)
    };
    let offer = Offer::standard(rating(65_000, 45_000))
        .unwrap()
        .with_present_pdp(Milliwatts(50_000));
    let got = info(&port, &offer, CABLE_3A);
    assert!(!got.guaranteed());
    assert_eq!(got.dps(), Some(true));
    assert_eq!(got.max_pdp_mw(), Some(65_000));
    assert_eq!(got.guaranteed_pdp_mw(), Some(30_500));
    assert_eq!((got.present_pdp_w(), got.reported_pdp_w()), (50, 45));
    assert_eq!(config(240_000, 240_000).pdp_ratings(), (100, 240));
}

// §6.4.1.3.13: with overload in Source_Capabilities_Extended the PDOs say 00b.
#[test]
fn overload_is_described_in_one_place() {
    let supply = |peak| {
        let five = SourceFixed::new(Millivolts(5_000), Milliamps(3_000));
        SourcePdo::Fixed(five.with_peak_current(peak))
    };
    for (peak, extended, allowed) in [
        (PeakCurrent::Ioc, 0, true),
        (PeakCurrent::Ioc, 5, true),
        (PeakCurrent::Overload1, 0, true),
        (PeakCurrent::Overload1, 5, false),
    ] {
        let mut port = config(15_000, 15_000);
        port.extended.peak_currents[2] = extended;
        let offer = Offer::new(&[supply(peak)], &[]).unwrap();
        assert_eq!(port.permits(&offer), allowed, "{peak:?} {extended}");
    }
}
