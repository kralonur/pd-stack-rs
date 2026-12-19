//! Resets and detach at every moment of a session. The story is always the
//! same: attach, first contract, cable discovery, EPR Mode, 28 V.

use embassy_time::Duration;
use pd_sink::Command as Sink;
use pd_source::Command as Source;
use pd_source::Query;

use crate::bench::{Bench, Setup, Want, ms};
use crate::plug::Marker;
use crate::power::Pace;
use crate::wire::{Node, Slot};

fn story() -> Setup {
    Setup {
        enters_epr: true,
        ..Setup::new(140, Some(Marker::EPR_5A)).want(Want::Most(5_000))
    }
}

/// How long the story takes from attach to the EPR contract.
fn length(setup: Setup) -> Duration {
    let mut bench = setup.attached();
    let length = bench.until(ms(5_000), "EPR contract", |w| {
        w.contract().is_some_and(|c| c.max_mv == 28_000)
    });
    assert_eq!(bench.resets(), (0, 0));
    length
}

fn finish(bench: &mut Bench) {
    bench.expect(ms(8_000), 28_000, 5_000);
    bench.assert_working();
}

/// Moments spread over the story and a while beyond. The step is no multiple
/// of anything in the protocol.
fn moments(length: Duration, step: u64) -> impl Iterator<Item = Duration> {
    let end = length.as_micros() + 500_000;
    (0..end).step_by(step as usize).map(Duration::from_micros)
}

#[test]
fn a_hard_reset_works_at_any_time_from_either_side() {
    for at in moments(length(story()), 17_300) {
        for node in [Node::Source, Node::Sink] {
            let mut bench = story().attached();
            bench.run(at);
            match node {
                Node::Source => bench.command_source(Source::HardReset),
                _ => bench.command_sink(Sink::HardReset),
            }
            bench.until(ms(1_000), "Hard Reset", |w| w.referee.hard_resets == 1);
            finish(&mut bench);
            assert_eq!(bench.resets(), (1, 0), "{node:?} after {at:?}");
        }
    }
}

#[test]
fn both_sides_reset_at_the_same_time() {
    for apart in (0..700).step_by(35) {
        let mut bench = story().attached();
        bench.expect(ms(5_000), 28_000, 5_000);
        bench.command_source(Source::HardReset);
        bench.run(Duration::from_micros(apart));
        bench.command_sink(Sink::HardReset);
        bench.until(ms(100), "Hard Reset", |w| w.contract().is_none());
        finish(&mut bench);
        assert!(bench.resets().0 <= 2, "{apart} µs apart");
    }
}

/// While a Hard Reset is under way, PD communication is off until VBUS is back
/// (§9.1.2.4.1). A second one in that time must not cut the power again.
#[test]
fn a_hard_reset_during_a_hard_reset_changes_nothing() {
    for after in [2, 15, 32, 50, 70] {
        let mut bench = story().attached();
        bench.expect(ms(5_000), 28_000, 5_000);
        bench.run(ms(300));
        // The sink misses the source's signaling and sends its own.
        bench.faults(|slot, from| slot == Slot::HardReset && from == Node::Source);
        bench.command_source(Source::HardReset);
        bench.run(ms(after));
        bench.command_sink(Sink::HardReset);
        bench.until(ms(100), "Hard Reset", |w| w.referee.hard_resets == 2);
        finish(&mut bench);
        let cycles = bench.with(|w| w.referee.vbus_cycles);
        assert_eq!(cycles, 1, "second Hard Reset {after} ms after the first");
    }
}

/// The sink's Hard Reset gets lost, and the source starts one of its own a
/// little later. Nothing goes wrong after that, so one VBUS cycle must do.
#[test]
fn a_late_hard_reset_is_not_served_after_the_recovery() {
    for after in [30, 100, 300, 500] {
        let mut bench = story().attached();
        bench.expect(ms(5_000), 28_000, 5_000);
        bench.run(ms(300));
        bench.faults(|slot, from| slot == Slot::HardReset && from == Node::Sink);
        bench.command_sink(Sink::HardReset);
        bench.run(ms(after));
        bench.command_source(Source::HardReset);
        bench.until(ms(100), "Hard Reset", |w| w.referee.hard_resets == 2);
        finish(&mut bench);
        assert_eq!(
            bench.resets().0,
            2,
            "source resets {after} ms after the sink"
        );
    }
}

/// The application drops both futures, whatever they are doing.
#[test]
fn unplugging_works_at_any_time() {
    for at in moments(length(story()), 23_900) {
        let mut bench = story().attached();
        bench.run(at);
        bench.detach();
        bench.run(ms(20));
        bench.attach();
        finish(&mut bench);
        assert_eq!(bench.resets(), (0, 0), "after {at:?}");
    }
}

/// Lose the next frames from `node`, retries included.
fn lose_next(bench: &Bench, node: Node, mut count: usize) {
    bench.faults(move |slot, from| {
        let hit = count > 0 && from == node && matches!(slot, Slot::Frame(_));
        count -= usize::from(hit);
        hit
    });
}

/// §7.1.1: a message that never gets through ends in a Soft Reset. It leaves
/// VBUS alone, and the same contract is negotiated again.
#[test]
fn a_lost_message_leads_to_a_soft_reset() {
    for (epr, mv) in [(false, 20_000), (true, 28_000)] {
        for node in [Node::Source, Node::Sink] {
            let setup = Setup {
                enters_epr: epr,
                ..story()
            };
            let mut bench = setup.attached();
            bench.expect(ms(5_000), mv, 5_000);
            bench.run(ms(300));
            lose_next(&bench, node, 3);
            match node {
                Node::Source => bench.command_source(Source::Query(Query::Revision)),
                _ => bench.command_sink(Sink::GetRevision),
            }
            bench.until(ms(2_000), "Soft Reset", |w| w.referee.soft_resets == 1);
            bench.expect(ms(2_000), mv, 5_000);
            bench.assert_working();
            assert_eq!(bench.resets(), (0, 1), "{node:?}, EPR: {epr}");
        }
    }
}

/// If Soft_Reset does not get through either, a Hard Reset follows.
#[test]
fn a_lost_soft_reset_leads_to_a_hard_reset() {
    for node in [Node::Source, Node::Sink] {
        let mut bench = story().attached();
        bench.expect(ms(5_000), 28_000, 5_000);
        bench.run(ms(300));
        lose_next(&bench, node, 6);
        match node {
            Node::Source => bench.command_source(Source::Query(Query::Revision)),
            _ => bench.command_sink(Sink::GetRevision),
        }
        bench.until(ms(2_000), "Hard Reset", |w| w.referee.hard_resets == 1);
        finish(&mut bench);
        assert_eq!(bench.resets(), (1, 0), "{node:?}");
    }
}

/// The partner misses the signaling. A sink sees VBUS go away, which means
/// detach. A source sees nothing, so the sink needs USB Type-C error recovery.
#[test]
fn a_hard_reset_that_nobody_hears_still_works() {
    for (epr, mv) in [(false, 20_000), (true, 28_000)] {
        for pace in [Pace::Brisk, Pace::Slow] {
            for node in [Node::Source, Node::Sink] {
                let setup = Setup {
                    enters_epr: epr,
                    pace,
                    recovers: node == Node::Sink,
                    ..story()
                };
                let mut bench = setup.attached();
                bench.expect(ms(5_000), mv, 5_000);
                bench.run(ms(300));
                let mut lost = false;
                bench.faults(move |slot, _| {
                    slot == Slot::HardReset && !std::mem::replace(&mut lost, true)
                });
                match node {
                    Node::Source => bench.command_source(Source::HardReset),
                    _ => bench.command_sink(Sink::HardReset),
                }
                bench.run(ms(50));
                bench.expect(ms(15_000), mv, 5_000);
                bench.assert_working();
            }
        }
    }
}
