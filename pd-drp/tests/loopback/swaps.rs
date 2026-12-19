//! Ports that change their power role (§§4.3, 7.10, 7.11 and chapter 10).

use std::cell::Cell;
use std::rc::Rc;

use embassy_time::{Duration, Instant};
use pd_drp::{PowerEvent, SwapDecision};
use pd_message::PowerRole;
use pd_message::epr_mode::EnterFailure;
use pd_message::pdo::{FrsCurrent, SinkFixed, SourceFixed};
use pd_sink::Command as Sink;
use pd_sink::Event as SinkEvent;
use pd_source::Command as Source;
use pd_source::Event as SourceEvent;
use pd_source::{DiscoveryTarget, ModeCommand, ModeEvent, Query, Reply};

use crate::bench::{Bench, Inner, Setup, Want, ms, sweep};
use crate::plug::Marker;
use crate::power::Pace;
use crate::wire::{Node, Slot};

const EPR: Option<Marker> = Some(Marker::EPR_5A);
const FIVE_AMPS: Option<Marker> = Some(Marker::PASSIVE_5A);

fn sixty() -> Setup {
    Setup::new(60, None).dual()
}

/// Both ports announce Fast Role Swap.
fn fast(watts: u32, marker: Option<Marker>) -> Setup {
    Setup {
        fast_swap: FrsCurrent::Current1A5,
        ..Setup::new(watts, marker).dual()
    }
}

/// Which port is the source now, named after its role at attach.
fn source(bench: &Bench) -> Node {
    bench.with(|w| w.role(Node::Source))
}

/// The port with this role asks until the roles have changed.
fn swap(bench: &mut Bench, by: Node) {
    let before = bench.with(|w| w.referee.power_swaps);
    for _ in 0..5 {
        match by {
            Node::Source => bench.command_source(Source::SwapPowerRole),
            _ => bench.command_sink(Sink::SwapPowerRole),
        }
        bench.run(ms(1_100));
        if bench.with(|w| w.referee.power_swaps) == before + 1 {
            return;
        }
    }
    panic!("{by:?} cannot swap the power roles");
}

fn ready_for_fast_swap(bench: &mut Bench) {
    bench.until(ms(3_000), "ready for a fast swap", |w| {
        w.dual.fast_swap_ready && w.contract().is_some()
    });
    bench.run(ms(100));
}

fn lose_power(bench: &mut Bench) {
    let before = bench.with(|w| w.referee.fast_swaps);
    bench.command_source(Source::FastRoleSwap);
    bench.until(ms(400), "fast role swap", |w| {
        w.referee.fast_swaps == before + 1
    });
}

#[test]
fn either_side_can_swap_the_power_roles_again_and_again() {
    for pace in [Pace::Brisk, Pace::Slow] {
        for latency in [150, 1_500] {
            let latency = [Duration::from_micros(latency); 2];
            let mut bench = Setup {
                pace,
                latency,
                ..sixty()
            }
            .attached();
            bench.expect(ms(5_000), 20_000, 3_000);
            // Both ports take their turn in both roles.
            for (by, now) in [
                (Node::Source, Node::Sink),
                (Node::Sink, Node::Source),
                (Node::Sink, Node::Sink),
                (Node::Source, Node::Source),
            ] {
                bench.settle(ms(1_000));
                swap(&mut bench, by);
                bench.expect(ms(1_500), 20_000, 3_000);
                assert_eq!(source(&bench), now);
                bench.assert_working();
            }
            assert_eq!(bench.resets(), (0, 0));
            let events = bench.with(|w| w.dual.events.clone());
            let of = |node| events.iter().filter(move |e| e.0 == node).map(|e| e.1);
            let role = |role| PowerEvent::Role(role);
            let (a, b) = (role(PowerRole::Source), role(PowerRole::Sink));
            let story = |x, y| [x, PowerEvent::Swapping, y, PowerEvent::Swapping].repeat(2);
            assert!(of(Node::Source).eq(story(a, b).into_iter().chain([a])));
            assert!(of(Node::Sink).eq(story(b, a).into_iter().chain([b])));
        }
    }
}

/// VCONN and the data roles stay where they are. The new source only knows what
/// the cable carries if it can ask.
#[test]
fn a_swap_leaves_vconn_and_data_roles_alone() {
    for vconn in [false, true] {
        for data in [false, true] {
            let setup = Setup::new(100, FIVE_AMPS).dual().want(Want::Most(5_000));
            let mut bench = setup.attached();
            bench.expect(ms(5_000), 20_000, 5_000);
            bench.run(ms(200));
            if vconn {
                bench.ask_sink(Sink::SwapVconn, |e| *e == SinkEvent::VconnSource(true));
            }
            if data {
                bench.ask_sink(Sink::SwapDataRole, |e| matches!(e, SinkEvent::DataRole(_)));
            }
            let before = bench.with(|w| (w.sink_has_vconn(), w.referee.dfp()));
            assert_eq!(before.0, vconn);
            bench.settle(ms(1_000));
            swap(&mut bench, Node::Sink);
            let after = bench.with(|w| (w.sink_has_vconn(), w.referee.dfp()));
            assert_eq!(after, (!vconn, before.1.map(Node::partner)));
            bench.assert_working();
            let ma = bench.contract().expect("a contract").ma;
            assert_eq!(ma, if vconn { 5_000 } else { 3_000 }, "VCONN: {vconn}");
            // And back again. A source without VCONN has to take it first.
            bench.settle(ms(1_000));
            swap(&mut bench, Node::Source);
            if vconn {
                bench.expect(ms(2_000), 20_000, 3_000);
                bench.ask_source(Source::SwapVconn, |e| *e == SourceEvent::VconnSource(true));
            }
            bench.expect(ms(2_000), 20_000, 5_000);
            assert_eq!(bench.with(|w| w.referee.dfp()), before.1);
            bench.assert_working();
            assert_eq!(bench.resets(), (0, 0));
        }
    }
}

#[test]
fn modes_survive_a_swap() {
    let mut bench = Setup::new(100, FIVE_AMPS).dual().attached();
    bench.until(ms(3_000), "contract", |w| w.contract().is_some());
    bench.run(ms(300));
    let replied = |e: &SourceEvent| matches!(e, SourceEvent::Reply(_));
    for query in [Query::Identity, Query::Svids(DiscoveryTarget::Partner)] {
        bench.ask_source(Source::Query(query), replied);
    }
    let entry = bench.with(|w| w.source.modes.entry(0x8087, 1));
    bench.ask_source(Source::Mode(ModeCommand::Enter(entry)), |e| {
        matches!(e, SourceEvent::Mode(ModeEvent::Entered(_)))
    });
    bench.settle(ms(1_000));
    swap(&mut bench, Node::Source);
    bench.assert_working();
    let modes = bench.with(|w| [&w.source, &w.source].map(|_| w.sink.modes.active.clone()));
    let [mode] = modes[0][..] else {
        panic!("the DFP has left its mode");
    };
    assert_eq!(bench.with(|w| w.source.modes.active.clone()), [mode]);
    // The old source is the sink now, and still the DFP.
    bench.ask_sink(Sink::Mode(ModeCommand::Exit(mode)), |e| {
        *e == SinkEvent::Mode(ModeEvent::Exited(mode))
    });
    bench.assert_working();
    assert!(bench.with(|w| w.source.modes.active.is_empty()));
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn epr_mode_works_after_a_swap_but_does_not_allow_one() {
    let setup = Setup {
        enters_epr: true,
        ..Setup::new(140, EPR).dual().want(Want::Most(5_000))
    };
    let mut bench = setup.attached();
    for by in [Node::Source, Node::Sink] {
        bench.expect(ms(8_000), 28_000, 5_000);
        bench.assert_working();
        bench.clear_events();
        bench.command_source(Source::SwapPowerRole);
        bench.command_sink(Sink::SwapPowerRole);
        bench.run(ms(500));
        assert!(bench.source_saw(|e| *e == SourceEvent::InvalidCommand));
        assert!(bench.sink_saw(|e| *e == SinkEvent::InvalidCommand));
        // EPR Mode ends from an SPR contract. The sink would go straight back.
        bench.with(|w| w.sink.enters_epr = false);
        bench.request(Want::Fixed(20_000, 5_000));
        bench.expect(ms(1_000), 20_000, 5_000);
        bench.ask_sink(Sink::ExitEpr, |e| *e == SinkEvent::ExitedEpr);
        bench.settle(ms(1_000));
        bench.with(|w| w.sink.enters_epr = true);
        bench.want(Want::Most(5_000));
        swap(&mut bench, by);
    }
    bench.expect(ms(8_000), 28_000, 5_000);
    assert!(
        !bench.sink_saw(
            |e| matches!(e, SinkEvent::EnterFailed(f) if *f != EnterFailure::SourceUnable)
        )
    );
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn a_swap_can_be_refused() {
    use SwapDecision::{Reject, Wait};
    let mut bench = sixty().attached();
    bench.expect(ms(5_000), 20_000, 3_000);
    bench.run(ms(200));
    for (answer, by_source, by_sink) in [
        (Reject, SourceEvent::Rejected, SinkEvent::Rejected),
        (Wait, SourceEvent::Wait, SinkEvent::Wait),
    ] {
        bench.with(|w| w.dual.answers.extend([answer; 2]));
        bench.ask_source(Source::SwapPowerRole, |e| *e == by_source);
        bench.run(ms(200));
        bench.ask_sink(Sink::SwapPowerRole, |e| *e == by_sink);
        bench.expect(ms(500), 20_000, 3_000);
    }
    assert_eq!(bench.with(|w| w.referee.power_swaps), 0);
    assert_eq!(bench.resets(), (0, 0));
}

/// A partner that is only a source, or only a sink, does not know the message.
#[test]
fn a_single_role_partner_does_not_swap() {
    for dual in [[true, false], [false, true]] {
        let mut bench = Setup { dual, ..sixty() }.attached();
        bench.expect(ms(5_000), 20_000, 3_000);
        bench.run(ms(200));
        if dual[0] {
            bench.ask_source(Source::SwapPowerRole, |e| *e == SourceEvent::NotSupported);
            bench.command_sink(Sink::SwapPowerRole);
            bench.run(ms(200));
            assert!(bench.sink_saw(|e| *e == SinkEvent::InvalidCommand));
        } else {
            bench.ask_sink(Sink::SwapPowerRole, |e| *e == SinkEvent::NotSupported);
            bench.command_source(Source::SwapPowerRole);
            bench.run(ms(200));
            assert!(bench.source_saw(|e| *e == SourceEvent::InvalidCommand));
        }
        bench.assert_working();
        assert_eq!(bench.resets(), (0, 0));
    }
}

/// Each port tells what it could do in the other role (Table 7.4).
#[test]
fn both_ports_answer_for_both_roles() {
    let mut bench = Setup::new(140, EPR).dual().attached();
    bench.until(ms(3_000), "contract", |w| w.contract().is_some());
    bench.run(ms(300));
    let first = |words: &[u32]| (SourceFixed(words[0]), SinkFixed(words[0]));
    bench.ask_source(Source::Query(Query::SourceCapabilities), |e| {
        let SourceEvent::Reply(Reply::SourceCapabilities(words)) = e else {
            return false;
        };
        let (pdo, _) = first(words.as_slice());
        // All that the port has, not what this cable or partner allows.
        pdo.dual_role_power() && pdo.dual_role_data() && words.as_slice().len() > 4
    });
    bench.ask_source(
        Source::Query(Query::EprSourceCapabilities),
        |e| matches!(e, SourceEvent::Reply(Reply::EprSourceCapabilities(words)) if words[7] != 0),
    );
    bench.ask_source(Source::Query(Query::SourceCapabilitiesExtended), |e| {
        matches!(e, SourceEvent::Reply(Reply::SourceCapabilitiesExtended(caps))
            if caps.spr_pdp_w() == Some(100))
    });
    bench.ask_source(Source::Query(Query::SourceInfo), |e| {
        matches!(e, SourceEvent::Reply(Reply::SourceInfo(_)))
    });
    bench.ask_sink(Sink::GetSinkCapabilities, |e| {
        matches!(e, SinkEvent::SinkCapabilities(words)
            if first(words.as_slice()).1.dual_role_power())
    });
    bench.ask_sink(
        Sink::GetEprSinkCapabilities,
        |e| matches!(e, SinkEvent::EprSinkCapabilities(words) if words[7] != 0),
    );
    bench.ask_sink(Sink::GetSinkCapabilitiesExtended, |e| {
        matches!(e, SinkEvent::SinkCapabilitiesExtended(_))
    });
    bench.assert_working();
    assert_eq!(bench.resets(), (0, 0));
}

/// Moments from the command to the first contract after a swap.
fn moments(start: impl Fn(&mut Bench), setup: impl Fn() -> Bench, step: u64) -> Vec<Duration> {
    let mut bench = setup();
    let begin = Instant::now();
    start(&mut bench);
    bench.until(ms(3_000), "the swap", |w| {
        w.referee.power_swaps + w.referee.fast_swaps == 1 && w.contract().is_some()
    });
    let length = Instant::now() - begin;
    drop(bench);
    (0..length.as_micros())
        .step_by(step as usize)
        .map(Duration::from_micros)
        .collect()
}

fn in_contract(setup: Setup) -> Bench {
    let mut bench = Setup {
        recovers: true,
        ..setup
    }
    .attached();
    bench.expect(ms(5_000), 20_000, 3_000);
    bench.run(ms(200));
    bench
}

/// §7.1.3: Rp and Rd decide who is the source afterwards. Between Rd at the old
/// source and Rp at the new one there is none, which is a USB Type-C detach.
#[test]
fn a_hard_reset_works_at_any_time_during_a_swap() {
    let ask = |bench: &mut Bench| bench.command_source(Source::SwapPowerRole);
    let kept = Cell::new(0);
    let changed = Cell::new(0);
    for (at, node) in moments(ask, || in_contract(sixty()), 1_370)
        .into_iter()
        .flat_map(|at| [Node::Source, Node::Sink].map(|node| (at, node)))
    {
        let mut bench = in_contract(sixty());
        ask(&mut bench);
        bench.run(at);
        // During a swap an engine still listens to the commands of its old role.
        match node {
            Node::Source => bench.command_source(Source::HardReset),
            _ => bench.command_sink(Sink::HardReset),
        }
        bench.until(ms(300), "Hard Reset", |w| {
            w.referee.hard_resets == 1 || w.dual.events.len() > 6
        });
        bench.expect(ms(8_000), 20_000, 3_000);
        bench.assert_working();
        if source(&bench) == Node::Source {
            kept.set(kept.get() + 1);
        } else {
            changed.set(changed.get() + 1);
        }
    }
    assert!(
        kept.get() > 50 && changed.get() > 50,
        "{kept:?} {changed:?}"
    );
}

#[test]
fn unplugging_works_at_any_time_during_a_swap() {
    let ask = |bench: &mut Bench| bench.command_sink(Sink::SwapPowerRole);
    for at in moments(ask, || in_contract(sixty()), 1_910) {
        let mut bench = in_contract(sixty());
        ask(&mut bench);
        bench.run(at);
        bench.detach();
        bench.run(ms(20));
        bench.attach();
        bench.expect(ms(5_000), 20_000, 3_000);
        bench.assert_working();
        assert_eq!(bench.recoveries, 0, "after {at:?}");
    }
}

/// Whatever gets lost, the ports end up in a contract, by error recovery if
/// need be.
#[test]
fn any_loss_during_a_swap_is_repaired() {
    type Swap = (&'static str, fn() -> Setup, fn(&mut Bench));
    let swaps: [Swap; 3] = [
        ("source", sixty, |b| b.command_source(Source::SwapPowerRole)),
        ("sink", sixty, |b| b.command_sink(Sink::SwapPowerRole)),
        (
            "fast",
            || fast(60, None),
            |b| b.command_source(Source::FastRoleSwap),
        ),
    ];
    for (name, setup, start) in swaps {
        let mut clean = in_contract(setup());
        let first = clean.with(|w| w.wire.frames);
        start(&mut clean);
        clean.until(ms(3_000), "the swap", |w| {
            w.referee.power_swaps + w.referee.fast_swaps == 1 && w.contract().is_some()
        });
        let count = clean.with(|w| w.wire.frames) - first;
        drop(clean);
        let bursts = (0..count).flat_map(|at| [1, 2, 3, 6].map(|len| (at, at + len)));
        let cases = bursts.flat_map(|(from, to)| [(true, from, to), (false, from, to)]);
        let recoveries = Cell::new(0);
        sweep(cases, |&(frames, from, to)| {
            let mut bench = in_contract(setup());
            let base = bench.with(|w| w.wire.frames);
            assert_eq!(base, first, "{name}");
            let lost = base + from..base + to;
            bench.note(format!("{name}: lost frames ({frames}) {lost:?}"));
            bench.faults(move |slot, _| match slot {
                Slot::Frame(n) => frames && lost.contains(&n),
                Slot::GoodCrc(n) => !frames && lost.contains(&n),
                _ => false,
            });
            start(&mut bench);
            bench.run(ms(1_500));
            bench.expect(ms(10_000), 20_000, 3_000);
            bench.assert_working();
            recoveries.set(recoveries.get() + bench.recoveries);
        });
        assert!(recoveries.get() > 0, "{name}: PS_RDY cannot be repeated");
    }
}

// ---- Fast Role Swap ----

#[test]
fn a_port_that_loses_its_power_becomes_the_sink() {
    for pace in [Pace::Brisk, Pace::Slow] {
        for (watts, marker, want, mv) in [
            (15, None, Want::Fixed(5_000, 3_000), 5_000),
            (60, None, Want::Most(3_000), 20_000),
            (100, FIVE_AMPS, Want::Pps(9_000, 2_000), 9_000),
        ] {
            for latency in [20, 1_500] {
                let latency = [Duration::from_micros(latency); 2];
                let setup = Setup {
                    pace,
                    latency,
                    ..fast(watts, marker).want(want)
                };
                let mut bench = setup.attached();
                // And back again, as soon as the power returns elsewhere.
                for now in [Node::Sink, Node::Source, Node::Sink] {
                    ready_for_fast_swap(&mut bench);
                    bench.until(ms(2_000), "the supply", |w| w.vbus.at(Instant::now()) == mv);
                    // The new source was the VCONN Source already (§10.4.2).
                    assert!(bench.with(|w| w.sink_has_vconn()));
                    lose_power(&mut bench);
                    assert_eq!(source(&bench), now);
                    bench.settle(ms(2_000));
                }
                bench.assert_working();
                assert_eq!(bench.resets(), (0, 0));
                assert_eq!(bench.recoveries, 0);
            }
        }
    }
}

/// EPR Mode ends with the signal (§7.30.7.2).
#[test]
fn a_fast_role_swap_works_from_epr_mode() {
    for pace in [Pace::Brisk, Pace::Slow] {
        let setup = Setup {
            enters_epr: true,
            pace,
            ..fast(240, EPR).want(Want::Most(5_000))
        };
        let mut bench = setup.attached();
        for _ in 0..2 {
            bench.expect(ms(8_000), 48_000, 5_000);
            ready_for_fast_swap(&mut bench);
            lose_power(&mut bench);
        }
        bench.expect(ms(8_000), 48_000, 5_000);
        assert_eq!(bench.resets(), (0, 0));
    }
}

/// Power fails at any time: while a message is on its way, the supply moves, or
/// a swap is under way.
#[test]
fn power_can_fail_at_any_moment() {
    let fast_swaps = Rc::new(Cell::new(0));
    for at in (0..900_000).step_by(4_130) {
        let mut bench = Setup {
            recovers: true,
            ..fast(60, None)
        }
        .attached();
        bench.until(ms(2_000), "ready", |w: &Inner| w.dual.fast_swap_ready);
        bench.command_sink(Sink::GetSourceCapabilities);
        bench.command_sink(Sink::SwapVconn);
        bench.command_source(Source::Query(Query::SinkCapabilitiesExtended));
        bench.command_source(Source::SwapPowerRole);
        bench.run(Duration::from_micros(at));
        bench.command_source(Source::FastRoleSwap);
        bench.run(ms(1_500));
        bench.expect(ms(10_000), 20_000, 3_000);
        bench.assert_working();
        fast_swaps.set(fast_swaps.get() + bench.with(|w| w.referee.fast_swaps));
    }
    assert!(fast_swaps.get() > 100, "{fast_swaps:?}");
}

/// The plug falls silent, and the sink tries to bring it back with a Soft_Reset and
/// a Cable Reset. Meanwhile the source loses its power. The sink takes over in time.
#[test]
fn a_fast_role_swap_does_not_wait_for_a_silent_plug() {
    let latencies = [150, 1_500];
    let resets = Cell::new(0);
    let moments = (0..=90).flat_map(|at| latencies.map(|latency| (at, latency)));
    for (at, latency) in moments {
        let mut bench = Setup {
            latency: [Duration::from_micros(latency); 2],
            ..fast(60, Some(Marker::ACTIVE_5A))
        }
        .attached();
        ready_for_fast_swap(&mut bench);
        bench.command_sink(Sink::SwapDataRole);
        bench.run(ms(200));
        bench.faults(|slot, from| from == Node::Plug && matches!(slot, Slot::Frame(_)));
        bench.command_sink(Sink::DiscoverCable);
        bench.run(ms(at));
        let synced = |e: &SinkEvent| matches!(e, SinkEvent::CableSyncFailed(..));
        resets.set(resets.get() + usize::from(bench.sink_saw(synced)));
        lose_power(&mut bench);
        assert_eq!(bench.resets().0, 0, "{at} ms, {latency} us");
        bench.faults(|_, _| false);
        bench.expect(ms(8_000), 20_000, 3_000);
    }
    assert!(resets.get() > 20, "{resets:?}");
}

/// VCONN changes hands while the source loses its power. Afterwards one port supplies
/// it, both know which one, and it can change hands again.
#[test]
fn a_fast_role_swap_during_a_vconn_swap_leaves_one_supplier() {
    const LATENCIES: [[u64; 2]; 6] = [
        [150; 2],
        [600; 2],
        [150, 1_500],
        [1_500, 150],
        [150, 4_000],
        [4_000, 150],
    ];
    let suppliers = Cell::new([0; 2]);
    let moments = (0..=50).flat_map(|at| (0..24).map(move |seed| (at * 200, seed)));
    sweep(moments, |&(at, seed)| {
        let mut bench = Setup {
            latency: LATENCIES[seed as usize / 4].map(Duration::from_micros),
            signals_by_itself: at % 400 == 0,
            seed,
            ..fast(60, Some(Marker::ACTIVE_5A))
        }
        .attached();
        ready_for_fast_swap(&mut bench);
        // The sink has taken VCONN for the plug's sake.
        assert!(bench.with(|w| w.wire.vconn(w.role(Node::Sink))));
        if seed % 4 < 2 {
            bench.command_sink(Sink::SwapVconn);
            bench.run(ms(600));
            assert!(bench.with(|w| w.wire.vconn(w.role(Node::Source))));
        }
        if seed % 2 == 0 {
            bench.command_sink(Sink::SwapVconn);
        } else {
            bench.command_source(Source::SwapVconn);
            bench.run(ms(16)); // tSinkTx
        }
        bench.run(Duration::from_micros(at));
        lose_power(&mut bench);
        bench.run(ms(80));
        assert!(!bench.vconn_unclear(), "nobody or both");
        bench.assert_informed();
        let mut count = suppliers.get();
        count[usize::from(bench.with(|w| w.wire.vconn(w.role(Node::Source))))] += 1;
        suppliers.set(count);
        bench.expect(ms(8_000), 20_000, 3_000);
        bench.command_sink(Sink::SwapVconn);
        bench.run(ms(500));
        assert!(!bench.vconn_unclear(), "nobody or both, later");
        bench.assert_working();
        bench.assert_informed();
        assert_eq!(bench.resets().0, 0);
    });
    let counts = suppliers.get();
    assert!(counts.iter().all(|n| *n > 100), "{counts:?}");
}

/// The signal goes unnoticed: VBUS fails, and USB Type-C starts again.
#[test]
fn an_unnoticed_signal_ends_in_error_recovery() {
    let mut bench = Setup {
        recovers: true,
        ..fast(60, None)
    }
    .attached();
    ready_for_fast_swap(&mut bench);
    bench.faults(|slot, _| slot == Slot::FastSwap);
    bench.command_source(Source::FastRoleSwap);
    bench.until(ms(100), "error recovery", |w| w.contract().is_none());
    bench.expect(ms(8_000), 20_000, 3_000);
    assert_eq!((bench.recoveries, source(&bench)), (1, Node::Source));
    bench.assert_working();
}

/// The sink believes that it has seen a signal (§9.2.20.5.2).
#[test]
fn an_unexpected_fr_swap_is_answered_with_a_hard_reset() {
    let mut bench = Setup {
        recovers: true,
        ..fast(60, None)
    }
    .attached();
    ready_for_fast_swap(&mut bench);
    bench.with(|w| {
        w.referee.false_alarm = true;
        let sink = w.role(Node::Sink);
        assert!(w.wire.alarm(sink, Instant::now()));
    });
    bench.until(ms(100), "Hard Reset", |w| w.referee.hard_resets == 1);
    bench.expect(ms(10_000), 20_000, 3_000);
    bench.assert_working();
}

/// Who cannot supply the current, or was not asked to, does not get ready.
#[test]
fn a_fast_role_swap_needs_both_sides() {
    let mut refusing = fast(60, None).attached();
    refusing.with(|w| w.dual.accepts_fast_swap = false);
    refusing.expect(ms(3_000), 20_000, 3_000);
    refusing.assert_working();
    assert!(!refusing.with(|w| w.dual.fast_swap_ready));
    drop(refusing);

    let mut silent = sixty().attached();
    silent.expect(ms(3_000), 20_000, 3_000);
    silent.assert_working();
    assert!(!silent.with(|w| w.dual.fast_swap_ready));
    silent.clear_events();
    silent.command_source(Source::FastRoleSwap);
    silent.run(ms(200));
    assert!(silent.source_saw(|e| *e == SourceEvent::InvalidCommand));
    silent.assert_working();
    assert_eq!(silent.resets(), (0, 0));
}

/// The new role needs a new agreement: the watch ends with every swap and
/// every Hard Reset, and starts again with the next contract.
#[test]
fn readiness_ends_with_the_role_and_with_a_hard_reset() {
    let mut bench = fast(60, None).attached();
    ready_for_fast_swap(&mut bench);
    bench.command_sink(Sink::SwapPowerRole);
    bench.until(ms(100), "the swap to begin", |w| !w.dual.fast_swap_ready);
    ready_for_fast_swap(&mut bench);
    bench.command_source(Source::HardReset);
    bench.until(ms(100), "Hard Reset", |w| !w.dual.fast_swap_ready);
    ready_for_fast_swap(&mut bench);
    lose_power(&mut bench);
    bench.assert_working();
}
