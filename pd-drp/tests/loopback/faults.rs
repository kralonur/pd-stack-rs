//! Lost frames and lost GoodCRCs: first at every position of the start-up,
//! then at random. When the faults stop, the pair must get back to a working
//! contract in bounded time. The referee watches VBUS and load all along.
//!
//! `LOOPBACK_SEED=17` runs one random session and `LOOPBACK_SEEDS=5000` that
//! many. Add `LOOPBACK_TRACE=1` and `--nocapture` to see everything.

use std::cell::Cell;
use std::rc::Rc;

use embassy_time::{Duration, Instant};
use pd_message::pdo::FrsCurrent;
use pd_message::status::{SinkAlert, SourceAlert};
use pd_sink::Command as Sink;
use pd_source::Command as Source;
use pd_source::Query;

use crate::bench::{Bench, Setup, Want, ms, sweep};
use crate::plug::Marker;
use crate::power::Pace;
use crate::setup::Power;
use crate::wire::{Rng, Slot};

/// From the end of all faults to a contract. A lost Hard Reset may cost
/// tNoResponse (5.5 s) before the next one, and a VBUS cycle takes about 2 s.
const RECOVERY: Duration = ms(12_000);

/// Lose `burst` frames or GoodCRCs in a row, from every position on, until the
/// final contract of a clean run would be in force.
fn every_position(setup: impl Fn() -> Setup, mv: u32, ma: u32) {
    let mut clean = setup().attached();
    clean.expect(ms(5_000), mv, ma);
    let positions = clean.with(|w| w.wire.frames);
    drop(clean);
    assert!(positions > 5);
    let slowest = Cell::new(Duration::MIN);
    let hard_resets = Cell::new(0);
    let bursts = (0..positions).flat_map(|first| [1, 2, 3, 5].map(|len| first..first + len));
    let cases = bursts.flat_map(|lost| [("frames", lost.clone()), ("GoodCRCs", lost)]);
    sweep(cases, |(what, lost)| {
        let (what, lost) = (*what, lost.clone());
        let mut bench = setup().attached();
        bench.note(format!("lost {what}: {lost:?}"));
        let end = lost.end;
        bench.faults(move |slot, _| match slot {
            Slot::Frame(n) => what == "frames" && lost.contains(&n),
            Slot::GoodCrc(n) => what == "GoodCRCs" && lost.contains(&n),
            Slot::HardReset | Slot::FastSwap => false,
        });
        bench.until(RECOVERY, "the faults", |w| w.wire.frames >= end);
        let took = bench.until(RECOVERY, "a contract", |w| {
            w.contract().is_some_and(|c| (c.max_mv, c.ma) == (mv, ma))
        });
        slowest.set(slowest.get().max(took));
        hard_resets.set(hard_resets.get() + bench.resets().0.min(1));
        bench.assert_working();
    });
    let (slowest, hard_resets) = (slowest.get().as_millis(), hard_resets.get());
    println!(
        "{positions} positions, slowest recovery {slowest} ms, {hard_resets} cases with a Hard Reset"
    );
}

fn fixed() -> Setup {
    Setup::new(60, None)
}

fn pps() -> Setup {
    Setup::new(100, Some(Marker::PASSIVE_5A)).want(Want::Pps(9_000, 2_000))
}

fn epr() -> Setup {
    Setup {
        enters_epr: true,
        ..Setup::new(140, Some(Marker::EPR_5A)).want(Want::Most(5_000))
    }
}

#[test]
fn any_loss_during_the_first_negotiation_is_repaired() {
    every_position(fixed, 20_000, 3_000);
}

#[test]
fn any_loss_with_an_emarked_cable_is_repaired() {
    every_position(pps, 9_000, 2_000);
}

#[test]
fn any_loss_on_the_way_to_epr_is_repaired() {
    every_position(epr, 28_000, 5_000);
}

/// The partner repeats its message while the answer is on its way. That is no
/// reason to cut the power.
#[test]
fn one_lost_goodcrc_costs_no_hard_reset() {
    for (power, mv, ma) in [
        (60, 20_000, 3_000),
        (100, 9_000, 2_000),
        (140, 28_000, 5_000),
    ] {
        for latency in [600, 1_500] {
            let attached = || {
                let setup = match power {
                    60 => fixed(),
                    100 => pps(),
                    _ => epr(),
                };
                let latency = [Duration::from_micros(latency); 2];
                Setup { latency, ..setup }.attached()
            };
            let mut clean = attached();
            clean.expect(ms(5_000), mv, ma);
            let positions = clean.with(|w| w.wire.frames);
            drop(clean);
            sweep(0..positions, |&lost| {
                let mut bench = attached();
                bench.note(format!("lost GoodCRC: {lost}"));
                bench.faults(move |slot, _| matches!(slot, Slot::GoodCrc(n) if n == lost));
                bench.expect(ms(5_000), mv, ma);
                assert_eq!(bench.resets().0, 0, "Hard Resets");
            });
        }
    }
}

/// One of many different attachments.
fn random_setup(seed: u64, rng: &mut Rng) -> Setup {
    let (watts, marker) = [
        (15, None),
        (27, None),
        (45, Some(Marker::PASSIVE_3A)),
        (60, None),
        (100, Some(Marker::PASSIVE_5A)),
        (100, Some(Marker::PD2_5A)),
        (140, Some(Marker::EPR_5A)),
        (240, Some(Marker::EPR_5A)),
        (240, Some(Marker::ACTIVE_5A)),
        (100, Some(Marker::ACTIVE_5A)),
    ][rng.below(10) as usize];
    let mut latency = || Duration::from_micros([20, 150, 600, 1_500][rng.below(4) as usize]);
    let latency = [latency(), latency()];
    Setup {
        power: Power::managed(watts),
        latency,
        pace: if rng.below(2) == 0 {
            Pace::Brisk
        } else {
            Pace::Slow
        },
        want: random_want(rng),
        enters_epr: rng.below(2) == 0,
        rev2: watts <= 100 && rng.below(8) == 0,
        dual: [
            [false; 2],
            [false; 2],
            [true, false],
            [false, true],
            [true; 2],
            [true; 2],
            [true; 2],
            [true; 2],
        ][rng.below(8) as usize],
        fast_swap: [
            FrsCurrent::NotSupported,
            FrsCurrent::Default,
            FrsCurrent::Current3A0,
        ][rng.below(3) as usize],
        duplicates_displace: rng.below(2) == 0,
        recovers: true,
        signals_by_itself: seed % 4 < 2,
        seed,
        ..Setup::new(watts, marker)
    }
}

fn random_want(rng: &mut Rng) -> Want {
    match rng.below(4) {
        0 => Want::Most(1_000 + 500 * rng.below(9) as u32),
        1 => Want::Fixed([5_000, 9_000, 15_000, 20_000][rng.below(4) as usize], 2_000),
        2 => Want::Pps(5_000 + 100 * rng.below(60) as u32, 1_500),
        _ => Want::Avs(9_000 + 100 * rng.below(110) as u32, 1_500),
    }
}

/// Something either application may do at any time.
fn random_command(bench: &Bench, rng: &mut Rng) {
    let queries = [
        Query::SinkCapabilities,
        Query::Identity,
        Query::CableIdentity,
        Query::ManufacturerInfo,
        Query::Revision,
    ];
    match rng.below(33) {
        0 | 1 => bench.want(random_want(rng)),
        2 | 3 => bench.command_sink(Sink::GetSourceCapabilities),
        4 => bench.command_sink(Sink::DiscoverIdentity),
        5 => bench.command_sink(Sink::GetRevision),
        6 => bench.command_sink(Sink::SwapVconn),
        7 => bench.command_sink(Sink::DiscoverCable),
        8 => bench.command_sink(Sink::SendAlert(SinkAlert::POWER_BUTTON_PRESS)),
        9 => bench.command_source(Source::UpdateOffer),
        10 => match rng.below(4) {
            0 => bench.command_source(Source::SwapDataRole),
            1 => bench.command_sink(Sink::SwapDataRole),
            _ => bench.command_source(Source::SwapVconn),
        },
        11 => bench.command_source(Source::ExitEpr),
        12 => {
            let alert = SourceAlert::UPDATE_INFORMATIONAL_CAPABILITIES;
            bench.command_source(Source::SendAlert(alert));
        }
        13 if rng.below(4) == 0 => bench.command_source(Source::HardReset),
        13 if rng.below(4) == 0 => bench.command_sink(Sink::HardReset),
        14 => bench.command_source(Source::Query(queries[rng.below(5) as usize])),
        15 | 16 => bench.command_source(Source::SwapPowerRole),
        17 | 18 => bench.command_sink(Sink::SwapPowerRole),
        19 if rng.below(3) == 0 => bench.command_source(Source::FastRoleSwap),
        20 => {
            let queries = [
                Query::SourceCapabilities,
                Query::EprSourceCapabilities,
                Query::SourceCapabilitiesExtended,
                Query::SourceInfo,
            ];
            bench.command_source(Source::Query(queries[rng.below(4) as usize]));
        }
        21 => {
            let queries = [
                Sink::GetSinkCapabilities,
                Sink::GetEprSinkCapabilities,
                Sink::GetSinkCapabilitiesExtended,
            ];
            bench.command_sink(queries[rng.below(3) as usize]);
        }
        30.. => bench.random_payload(rng.below(2) == 0),
        _ => bench.random_mode(rng.below(8)),
    }
}

fn random_session(seed: u64) -> (Duration, usize, [usize; 5]) {
    let mut rng = Rng(seed);
    let setup = random_setup(seed, &mut rng);
    let marker = setup.marker;
    let mut bench = setup.attached();
    bench.with(|w| {
        w.source.modes.obliging = false;
        w.sink.modes.obliging = false;
        w.dual.obliging = false;
        w.payloads.obliging = false;
        w.dual.accepts_fast_swap = !seed.is_multiple_of(4);
        w.vconn_faults = [0, 0, 20, 70][(seed / 4 % 4) as usize];
    });
    // Some sessions are clean until the contract, others never see one.
    bench.run(ms([0, 0, 600, 1_500][rng.below(4) as usize]));
    let percent = [2, 10, 30, 60][rng.below(4) as usize];
    let noisy = Rc::new(Cell::new(true));
    let (still, mut dice) = (noisy.clone(), Rng(rng.next()));
    bench.faults(move |_, _| still.get() && dice.below(100) < percent);
    bench.note(format!("seed {seed}: {percent} % losses"));
    if rng.below(2) == 0 {
        bench.command_sink(Sink::SwapDataRole);
    }
    let end = Instant::now() + ms(200 + rng.below(4_000));
    while Instant::now() < end {
        bench.run(Duration::from_micros(rng.below(200_000)));
        random_command(&bench, &mut rng);
    }
    noisy.set(false);
    bench.with(|w| w.vconn_faults = 0);
    bench.note("no more losses");
    let took = bench.settle(ms(25_000));
    let (unclear, resets) = (bench.vconn_unclear(), bench.resets().0);
    let silent = bench.silent_cables();
    bench.assert_working();
    bench.assert_informed();
    // A UFP may still be waiting to ask a cable that has no electronics.
    let asked = marker.is_none() && bench.silent_cables() > silent;
    assert!(
        unclear || asked || bench.resets().0 == resets,
        "a Hard Reset without a cause"
    );
    let (swaps, payloads) = bench.with(|w| {
        w.count_swaps();
        (w.dual.swaps, w.payloads.received)
    });
    let [slow, fast] = swaps;
    let [partner, plug] = payloads;
    let counts = [slow, fast, usize::from(unclear), partner, plug];
    (took, bench.recoveries, counts)
}

#[test]
fn random_losses_never_do_lasting_harm() {
    let number = |name| {
        std::env::var(name)
            .ok()
            .map(|n| n.parse().expect("a number"))
    };
    let seeds = match (number("LOOPBACK_SEED"), number("LOOPBACK_SEEDS")) {
        (Some(seed), _) => seed..seed + 1,
        (None, count) => 0..count.unwrap_or(150),
    };
    let slowest = Cell::new((Duration::MIN, 0));
    let recoveries = Cell::new(0);
    let counts = Cell::new([0; 5]);
    sweep(seeds, |&seed| {
        let (took, recovered, counted) = random_session(seed);
        let before = counts.get();
        counts.set(std::array::from_fn(|i| before[i] + counted[i]));
        slowest.set(slowest.get().max((took, seed)));
        recoveries.set(recoveries.get() + recovered);
    });
    let ((took, seed), recoveries) = (slowest.get(), recoveries.get());
    let took = took.as_millis();
    let [slow, fast, unclear, partner, plug] = counts.get();
    println!(
        "slowest recovery {took} ms (seed {seed}), {recoveries} error recoveries, \
         {slow} power role swaps and {fast} fast ones, \
         {partner} payloads from the partner and {plug} from a plug, \
         VCONN unclear at the end of {unclear}"
    );
}
