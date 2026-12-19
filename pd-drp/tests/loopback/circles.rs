//! Two engines without any losses: nothing may go round in circles, whatever the
//! ports, the cable and the applications are like.

use pd_message::pdo::FrsCurrent;
use pd_sink::Command as Sink;
use pd_source::{Decision, Event as SourceEvent};

use crate::bench::{Setup, Want, ms};
use crate::plug::Marker;
use crate::wire::{Node, Slot};

const MARKERS: [Option<Marker>; 5] = [
    None,
    Some(Marker::EPR_5A),
    Some(Marker::PASSIVE_3A),
    Some(Marker::PD2_5A),
    Some(Marker::ACTIVE_5A),
];

/// A source that never has enough power. The sink gives up its resets.
#[test]
fn a_source_that_refuses_everything() {
    for reset_first in [false, true] {
        let mut bench = Setup::new(60, None).attached();
        bench.with(|w| w.source.decisions.extend([Decision::Reject; 100]));
        if reset_first {
            bench.run(ms(300));
            bench.command_sink(Sink::HardReset);
        }
        bench.run(ms(20_000));
        let (hard, soft) = bench.resets();
        assert!(hard <= 3 + usize::from(reset_first), "{hard} Hard Resets");
        assert_eq!(soft, 0);
    }
}

/// The GoodCRCs of the plug arrive, its messages do not. In every contract the
/// applications want EPR Mode and other power roles. Each port may learn at the
/// price of a Hard Reset that this plug is of no use.
#[test]
fn a_plug_that_only_acknowledges() {
    for gap in [30, 200] {
        let setup = Setup {
            enters_epr: true,
            ..Setup::new(140, Some(Marker::EPR_5A))
                .dual()
                .want(Want::Most(5_000))
        };
        let mut bench = setup.attached();
        bench.faults(|slot, from| from == Node::Plug && matches!(slot, Slot::Frame(_)));
        let (mut swapped, mut since) = (None, 0);
        for _ in 0..1_500 {
            bench.run(ms(10));
            let contract = bench.with(|w| w.contract().map(|_| w.referee.hard_resets));
            since = if contract.is_some() { since + 10 } else { 0 };
            if since > gap && contract != swapped {
                swapped = contract;
                bench.command_sink(Sink::SwapPowerRole);
            }
        }
        let (hard, _) = bench.resets();
        assert!(hard <= 2, "{gap} ms: {hard} Hard Resets");
    }
}

/// Long enough for several rounds, if there were any.
fn stays_calm(watts: u32) {
    for (marker, bits) in MARKERS
        .iter()
        .flat_map(|m| (0..64).map(move |bits| (*m, bits)))
    {
        let on = |bit: u32| bits >> bit & 1 == 1;
        let (dual, fast, epr, rev2, swaps, broken) = (on(0), on(1), on(2), on(3), on(4), on(5));
        if fast && !dual || epr && (watts < 140 || rev2) {
            continue;
        }
        let mut setup = Setup {
            enters_epr: epr,
            rev2,
            ..Setup::new(watts, marker).want(Want::Most(5_000))
        };
        if dual {
            setup = setup.dual();
        }
        if fast {
            setup.fast_swap = FrsCurrent::Current1A5;
        }
        let mut bench = setup.attached();
        if broken {
            bench.with(|w| w.vconn_faults = 100);
        }
        // The application of the sink wants to be DFP in every contract.
        let mut swapped = None;
        for _ in 0..60 {
            bench.run(ms(100));
            let contract = bench.with(|w| w.contract().map(|_| w.referee.hard_resets));
            if swaps && contract.is_some() && contract != swapped {
                swapped = contract;
                bench.command_sink(Sink::SwapDataRole);
            }
        }
        let (hard, soft) = bench.resets();
        let vconn = bench.with(|w| {
            let events = w.source.events.iter();
            let changes = events.filter(|e| matches!(e, SourceEvent::VconnSource(_)));
            changes.count()
        });
        // To get ready for a Fast Role Swap, the sink asks for VCONN, once.
        let allowed = usize::from(fast && broken);
        let calm = hard <= allowed && soft == 0 && vconn <= 3;
        assert!(
            calm,
            "{watts} W, {marker:?}, dual {dual}, fast {fast}, epr {epr}, rev2 {rev2}, swaps \
             {swaps}, broken {broken}: {hard} hard, {soft} soft, {vconn} VCONN"
        );
    }
}

#[test]
fn a_small_source_stays_calm() {
    stays_calm(15);
    stays_calm(60);
}

#[test]
fn an_epr_source_stays_calm() {
    stays_calm(140);
}

#[test]
fn the_largest_source_stays_calm() {
    stays_calm(240);
}
