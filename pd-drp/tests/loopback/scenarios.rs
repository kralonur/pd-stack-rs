//! Normal life of a connection, without transmission errors.

use embassy_time::Duration;
use pd_message::enter_usb::{EnterUsb, UsbMode};
use pd_message::epr_mode::EnterFailure;
use pd_message::status::{SinkAlert, SourceAlert};
use pd_sink::Command as Sink;
use pd_sink::Event as SinkEvent;
use pd_source::Command as Source;
use pd_source::Event as SourceEvent;
use pd_source::{Decision, Query, Reply};

use crate::bench::{Bench, Setup, Want, ms};
use crate::modes::PLUG_SVID;
use crate::plug::Marker;
use crate::power::Pace;
use crate::setup::Power;
use crate::wire::Node;

const EPR: Option<Marker> = Some(Marker::EPR_5A);
const FIVE_AMPS: Option<Marker> = Some(Marker::PASSIVE_5A);
const THREE_AMPS: Option<Marker> = Some(Marker::PASSIVE_3A);

/// Attach a 140…240 W source and enter EPR Mode with the given demand.
fn in_epr(watts: u32, want: Want) -> Bench {
    let mut bench = Setup::new(watts, EPR).want(want).attached();
    enter_epr(&mut bench);
    bench
}

fn enter_epr(bench: &mut Bench) {
    bench.until(ms(3_000), "SPR contract", |w| w.contract().is_some());
    bench.run(ms(300));
    bench.ask_sink(Sink::EnterEpr, |e| *e == SinkEvent::EnteredEpr);
}

#[test]
fn every_rating_class_powers_a_sink() {
    for (watts, marker, mv, ma) in [
        (15, None, 5_000, 3_000),
        (27, None, 9_000, 3_000),
        (45, None, 15_000, 3_000),
        (60, None, 20_000, 3_000),
        (100, None, 20_000, 3_000),
        (60, THREE_AMPS, 20_000, 3_000),
        (100, THREE_AMPS, 20_000, 3_000),
        (100, FIVE_AMPS, 20_000, 5_000),
        (100, Some(Marker::PD2_5A), 20_000, 5_000),
        (240, EPR, 20_000, 5_000),
    ] {
        for pace in [Pace::Brisk, Pace::Slow] {
            let setup = Setup::new(watts, marker).want(Want::Most(ma));
            let mut bench = Setup { pace, ..setup }.attached();
            bench.expect(ms(5_000), mv, ma);
            bench.assert_working();
            bench.expect(ms(1_000), mv, ma);
            assert_eq!(bench.resets(), (0, 0), "{watts} W over {marker:?}");
        }
    }
}

#[test]
fn the_sink_picks_the_supply_it_needs() {
    for (want, mv, ma) in [
        (Want::Most(1_500), 20_000, 1_500),
        (Want::Fixed(15_000, 2_000), 15_000, 2_000),
        (Want::Fixed(9_000, 3_000), 9_000, 3_000),
        (Want::Fixed(5_000, 500), 5_000, 500),
    ] {
        let mut bench = Setup::new(60, None).want(want).attached();
        bench.expect(ms(3_000), mv, ma);
        assert!(
            !bench.source_saw(|e| matches!(e, SourceEvent::Contract(r) if r.capability_mismatch()))
        );
    }
}

#[test]
fn every_fixed_voltage_can_follow_every_other() {
    let mut bench = Setup::new(60, None).attached();
    bench.expect(ms(3_000), 20_000, 3_000);
    let volts = [5_000, 9_000, 15_000, 20_000];
    for from in volts {
        for to in volts {
            for (mv, ma) in [(from, 3_000), (to, 1_000), (to, 2_500)] {
                bench.request(Want::Fixed(mv, ma));
                bench.expect(ms(2_000), mv, ma);
            }
        }
    }
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn a_source_reduces_and_restores_its_offer() {
    let power = Power::managed(60);
    let setup = Setup::new(60, None);
    let mut bench = Setup { power, ..setup }.attached();
    bench.expect(ms(3_000), 20_000, 3_000);
    bench.run(ms(500));
    for (offer, mv, ma) in [
        // Voltages above the present PDP's own are optional (Table 3.2, note 4).
        (Power::managed(27), 9_000, 3_000),
        (power, 20_000, 3_000),
        (power.at(27), 20_000, 1_350),
        (Power::managed(15), 5_000, 3_000),
        (Power::managed(45), 15_000, 3_000),
    ] {
        bench.offer(offer);
        bench.command_source(Source::UpdateOffer);
        bench.expect(ms(2_000), mv, ma);
    }
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn a_pps_session_follows_the_battery_for_minutes() {
    let mut bench = Setup::new(100, FIVE_AMPS)
        .want(Want::Pps(9_000, 2_000))
        .attached();
    bench.expect(ms(5_000), 9_000, 2_000);
    // Large steps first, then a slow ramp in 20 mV steps, as chargers do.
    for mv in [5_000, 21_000, 16_000, 11_000, 5_000, 8_000] {
        bench.request(Want::Pps(mv, 2_000));
        bench.expect(ms(2_000), mv, 2_000);
    }
    for step in 1..=200 {
        let mv = 8_000 + step * 20;
        let ma = 2_000 + step * 15 / 50 * 50;
        bench.request(Want::Pps(mv, ma));
        bench.expect(ms(500), mv, ma);
        bench.run(ms(400));
    }
    // Only the periodic request keeps the contract alive now (§7.9.3).
    bench.clear_events();
    bench.run(Duration::from_secs(60));
    let refreshed = bench.with(|w| {
        w.sink
            .events
            .iter()
            .filter(|e| matches!(e, SinkEvent::Contract(_)))
            .count()
    });
    assert!(
        refreshed >= 60 / 10,
        "{refreshed} refreshes in a minute (tPPSRequest)"
    );
    bench.request(Want::Fixed(20_000, 5_000));
    bench.expect(ms(2_000), 20_000, 5_000);
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn spr_avs_sweeps_through_both_ranges() {
    for (watts, highest) in [(45, 15_000), (100, 20_000)] {
        let setup = Setup::new(watts, FIVE_AMPS).want(Want::Avs(9_000, 2_000));
        let mut bench = setup.attached();
        bench.expect(ms(5_000), 9_000, 2_000);
        for mv in (9_000..=highest)
            .step_by(700)
            .chain([highest, 9_000, highest])
        {
            bench.request(Want::Avs(mv, 1_500));
            bench.expect(ms(1_000), mv, 1_500);
        }
        bench.request(Want::Fixed(5_000, 3_000));
        bench.expect(ms(1_000), 5_000, 3_000);
        assert_eq!(bench.resets(), (0, 0));
    }
}

#[test]
fn epr_reaches_every_fixed_voltage() {
    for (watts, mv) in [(140, 28_000), (180, 36_000), (240, 48_000)] {
        for pace in [Pace::Brisk, Pace::Slow] {
            let setup = Setup::new(watts, EPR).want(Want::Most(5_000));
            let mut bench = Setup { pace, ..setup }.attached();
            enter_epr(&mut bench);
            bench.expect(ms(3_000), mv, 5_000);
            for (mv, ma) in [
                (5_000, 3_000),
                (mv, 4_000),
                (20_000, 5_000),
                (28_000, 5_000),
            ] {
                bench.request(Want::Fixed(mv, ma));
                bench.expect(ms(2_000), mv, ma);
            }
            bench.assert_working();
            assert_eq!(bench.resets(), (0, 0));
        }
    }
}

#[test]
fn epr_avs_sweeps_and_then_idles() {
    let mut bench = in_epr(240, Want::Avs(15_000, 5_000));
    bench.expect(ms(3_000), 15_000, 5_000);
    for mv in (15_000..=48_000)
        .step_by(900)
        .chain([48_000, 15_000, 30_000])
    {
        bench.request(Want::Avs(mv, 4_000));
        bench.expect(ms(2_000), mv, 4_000);
    }
    // Nothing but EPR_KeepAlive for two minutes (§7.30.6).
    bench.run(Duration::from_secs(120));
    bench.expect(ms(1), 30_000, 4_000);
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn the_sink_leaves_epr() {
    let mut bench = in_epr(140, Want::Most(5_000));
    bench.expect(ms(3_000), 28_000, 5_000);
    // An SPR object first (§7.30.7.1).
    bench.request(Want::Fixed(20_000, 5_000));
    bench.expect(ms(2_000), 20_000, 5_000);
    bench.ask_sink(Sink::ExitEpr, |e| *e == SinkEvent::ExitedEpr);
    bench.expect(ms(2_000), 20_000, 5_000);
    assert!(bench.with(|w| !w.referee.epr));
    bench.assert_working();
    // And back in.
    bench.want(Want::Most(5_000));
    bench.ask_sink(Sink::EnterEpr, |e| *e == SinkEvent::EnteredEpr);
    bench.expect(ms(3_000), 28_000, 5_000);
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn the_source_leaves_epr() {
    for want in [
        Want::Most(5_000),
        Want::Fixed(9_000, 3_000),
        Want::Avs(24_000, 4_000),
    ] {
        let mut bench = in_epr(140, want);
        bench.until(ms(3_000), "EPR contract", |w| {
            w.referee.epr && w.contract().is_some()
        });
        bench.run(ms(500));
        bench.want(Want::Most(5_000));
        bench.ask_source(Source::ExitEpr, |e| *e == SourceEvent::ExitedEpr);
        bench.expect(ms(3_000), 20_000, 5_000);
        assert!(bench.sink_saw(|e| *e == SinkEvent::ExitedEpr));
        assert!(bench.with(|w| !w.referee.epr));
        bench.assert_working();
        assert_eq!(bench.resets(), (0, 0));
    }
}

#[test]
fn epr_changes_its_offer_on_the_way() {
    let setup = Setup::new(240, EPR).want(Want::Most(5_000));
    let mut bench = Setup {
        power: Power::managed(240),
        ..setup
    }
    .attached();
    enter_epr(&mut bench);
    bench.expect(ms(3_000), 48_000, 5_000);
    let power = Power::managed(240);
    for (offer, mv, ma) in [
        (Power::managed(140), 28_000, 5_000),
        (power.at(192), 48_000, 4_000),
        (Power::managed(180), 36_000, 5_000),
        (power, 48_000, 5_000),
    ] {
        bench.offer(offer);
        bench.command_source(Source::UpdateOffer);
        bench.expect(ms(3_000), mv, ma);
    }
    assert_eq!(bench.resets(), (0, 0));
}

/// §7.30.4: the entry fails, the SPR contract stays.
#[test]
fn epr_needs_a_capable_cable() {
    for marker in [None, THREE_AMPS, FIVE_AMPS, Some(Marker::PD2_5A)] {
        let mut bench = Setup::new(140, marker).attached();
        bench.expect(ms(3_000), 20_000, 3_000);
        bench.run(ms(300));
        bench.command_sink(Sink::EnterEpr);
        bench.until(ms(2_000), "refusal", |w| {
            (w.sink.events.iter())
                .any(|e| matches!(e, SinkEvent::EnterFailed(EnterFailure::CableNotEprCapable)))
        });
        bench.assert_working();
        bench.expect(ms(1_000), 20_000, 3_000);
        assert_eq!(bench.resets(), (0, 0), "{marker:?}");
    }
}

/// §7.30.1.2 lets the source refuse before Enter Acknowledged, but the sink has
/// to answer anything else than that with Soft_Reset (§7.30.1.1, step 4c). So
/// the sink may or may not learn the reason. It must keep its contract.
#[test]
fn epr_can_wait_until_the_source_is_ready() {
    let mut bench = Setup::new(140, EPR).attached();
    bench.with(|w| w.source.epr_ready = false);
    bench.expect(ms(3_000), 20_000, 3_000);
    bench.run(ms(300));
    bench.command_sink(Sink::EnterEpr);
    let refused = SourceEvent::EnterFailed(EnterFailure::SourceUnable);
    bench.until(ms(1_000), "refusal", |w| w.source.events.contains(&refused));
    bench.expect(ms(1_000), 20_000, 3_000);
    bench.run(ms(300));
    bench.with(|w| w.source.epr_ready = true);
    bench.ask_sink(Sink::EnterEpr, |e| *e == SinkEvent::EnteredEpr);
    bench.expect(ms(3_000), 28_000, 3_000);
    assert_eq!(bench.resets().0, 0);
}

/// The sink owns VCONN when it asks for EPR Mode, so the source has to take it
/// back within the entry sequence (§7.30.1.2).
#[test]
fn epr_entry_takes_vconn_back() {
    let mut bench = Setup::new(140, EPR).attached();
    bench.expect(ms(3_000), 20_000, 3_000);
    bench.run(ms(300));
    bench.ask_source(Source::SwapVconn, |e| *e == SourceEvent::VconnSource(false));
    bench.run(ms(300));
    bench.ask_sink(Sink::EnterEpr, |e| *e == SinkEvent::EnteredEpr);
    bench.expect(ms(3_000), 28_000, 3_000);
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn wait_postpones_and_reject_refuses_a_change() {
    for (decision, answer) in [
        (Decision::Wait, SinkEvent::Wait),
        (Decision::Reject, SinkEvent::Rejected),
    ] {
        let mut bench = Setup::new(60, None)
            .want(Want::Fixed(9_000, 3_000))
            .attached();
        bench.expect(ms(3_000), 9_000, 3_000);
        bench.run(ms(300));
        bench.clear_events();
        bench.with(|w| w.source.decisions.push_back(decision));
        bench.request(Want::Fixed(15_000, 2_000));
        bench.until(ms(1_000), "answer", |w| w.sink.events.contains(&answer));
        assert!(bench.source_saw(|e| matches!(e, SourceEvent::Refused(_, d) if *d == decision)));
        // The old contract stays in force. After Wait the engine asks again.
        assert_eq!(bench.contract().map(|c| c.max_mv), Some(9_000));
        if decision == Decision::Reject {
            bench.run(ms(1_000));
            assert_eq!(bench.contract().map(|c| c.max_mv), Some(9_000));
            bench.request(Want::Fixed(15_000, 1_900));
        }
        let ma = if decision == Decision::Wait {
            2_000
        } else {
            1_900
        };
        bench.expect(ms(2_000), 15_000, ma);
        assert_eq!(bench.resets(), (0, 0));
    }
}

/// §7.9.2.2: without a contract the sink stays at 5 V until a new offer comes.
#[test]
fn a_refused_first_request_is_not_the_end() {
    let mut bench = Setup::new(60, None).attached();
    bench.with(|w| w.source.decisions.push_back(Decision::Reject));
    bench.until(ms(3_000), "refusal", |w| {
        w.sink.events.contains(&SinkEvent::Rejected)
    });
    bench.run(ms(200));
    assert_eq!(bench.contract(), None);
    bench.command_source(Source::UpdateOffer);
    bench.expect(ms(3_000), 20_000, 3_000);
}

/// §7.9.2.1: the sink takes what there is and says that it needs more.
#[test]
fn a_mismatch_ends_when_the_source_has_more() {
    let power = Power::managed(60);
    let setup = Setup::new(60, None).want(Want::Fixed(20_000, 3_000));
    let mut bench = Bench::new(Setup { power, ..setup });
    bench.offer(Power::managed(27));
    bench.attach();
    bench.expect(ms(3_000), 5_000, 3_000);
    assert!(bench.source_saw(|e| matches!(e, SourceEvent::Contract(r) if r.capability_mismatch())));
    bench.run(ms(3_000));
    bench.expect(ms(1), 5_000, 3_000);
    bench.offer(power);
    bench.command_source(Source::UpdateOffer);
    let contract = bench.expect(ms(2_000), 20_000, 3_000);
    assert!(!contract.rdo.flags().capability_mismatch);
    assert_eq!(bench.resets(), (0, 0));
}

/// Both applications ask at almost the same moment, in every order (§7.2).
/// Nothing may get stuck, and every question ends in exactly one way.
#[test]
fn both_sides_talk_at_once() {
    let mut bench = Setup::new(100, FIVE_AMPS).attached();
    bench.expect(ms(3_000), 20_000, 3_000);
    bench.run(ms(500));
    let from_source = [
        Source::Query(Query::SinkCapabilities),
        Source::Query(Query::Identity),
        Source::Query(Query::ManufacturerInfo),
        Source::Query(Query::SinkCapabilitiesExtended),
        Source::Query(Query::Status),
        Source::Query(Query::CableIdentity),
        Source::SendAlert(SourceAlert::UPDATE_INFORMATIONAL_CAPABILITIES),
        Source::UpdateOffer,
    ];
    let from_sink = [
        Sink::GetSourceCapabilities,
        Sink::DiscoverIdentity,
        Sink::GetManufacturerInfo,
        Sink::GetSourceCapabilitiesExtended,
        Sink::GetStatus,
        Sink::GetSourceInfo,
        Sink::SendAlert(SinkAlert::POWER_BUTTON_PRESS),
        Sink::GetRevision,
    ];
    let mut answered = [0; 2];
    for (n, offset) in (0..24).chain([30, 45, 60, 100]).enumerate() {
        for (i, source) in from_source.into_iter().enumerate() {
            let sink = from_sink[(i + n) % from_sink.len()];
            bench.clear_events();
            // Even rounds start with the source, odd ones with the sink.
            if n % 2 == 0 {
                bench.command_source(source);
                bench.run(ms(offset / 2));
                bench.command_sink(sink);
            } else {
                bench.command_sink(sink);
                bench.run(ms(offset / 2));
                bench.command_source(source);
            }
            bench.run(ms(120));
            let quiet = bench.with(|w| {
                answered[0] += usize::from(!w.source.events.is_empty());
                answered[1] += usize::from(!w.sink.events.is_empty());
                !w.source.events.is_empty() && !w.sink.events.is_empty()
            });
            assert!(
                quiet,
                "{source:?} against {sink:?} after {offset} half ms has no outcome"
            );
        }
    }
    bench.assert_working();
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn both_sides_answer_questions() {
    let mut bench = Setup::new(100, FIVE_AMPS).attached();
    bench.expect(ms(3_000), 20_000, 3_000);
    bench.run(ms(300));
    bench.ask_sink(Sink::DiscoverIdentity, |e| {
        matches!(e, SinkEvent::Identity(_))
    });
    bench.ask_sink(Sink::GetSourceCapabilitiesExtended, |e| {
        matches!(e, SinkEvent::SourceCapabilitiesExtended(_))
    });
    bench.ask_sink(
        Sink::GetManufacturerInfo,
        |e| matches!(e, SinkEvent::ManufacturerInfo(i) if i.name() == b"Loopback Source"),
    );
    bench.ask_sink(Sink::GetRevision, |e| matches!(e, SinkEvent::Revision(_)));
    bench.ask_sink(Sink::GetSourceInfo, |e| {
        matches!(e, SinkEvent::SourceInfo(_))
    });
    // The source offers PPS, so it has to answer this one (§7.14).
    bench.ask_sink(Sink::GetStatus, |e| matches!(e, SinkEvent::Status(_)));
    bench.ask_sink(Sink::GetCountryCodes, |e| *e == SinkEvent::NotSupported);
    for (query, expected) in [
        (Query::Identity, "Identity"),
        (Query::SinkCapabilities, "SinkCapabilities"),
        (Query::SinkCapabilitiesExtended, "SinkCapabilitiesExtended"),
        (Query::ManufacturerInfo, "ManufacturerInfo"),
        (Query::Revision, "Revision"),
        (Query::CableIdentity, "CableIdentity"),
    ] {
        bench.ask_source(Source::Query(query), |e| {
            matches!(e, SourceEvent::Reply(reply) if format!("{reply:?}").starts_with(expected))
        });
    }
    bench.ask_source(Source::Query(Query::Status), |e| {
        *e == SourceEvent::NotSupported
    });
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn vconn_goes_to_the_sink_and_back() {
    let mut bench = Setup::new(100, FIVE_AMPS).attached();
    bench.expect(ms(3_000), 20_000, 3_000);
    bench.run(ms(500));
    for round in 0..4 {
        // Each side starts each direction once.
        if round % 2 == 0 {
            bench.ask_source(Source::SwapVconn, |e| *e == SourceEvent::VconnSource(false));
        } else {
            bench.ask_sink(Sink::SwapVconn, |e| *e == SinkEvent::VconnSource(true));
        }
        bench.until(ms(200), "handoff", |w| w.sink_has_vconn());
        bench.ask_sink(Sink::DiscoverCable, |e| {
            matches!(e, SinkEvent::CableIdentity(c) if c.max_current().map(|c| c.0) == Some(5_000))
        });
        // Cable discovery now belongs to the sink (§7.13).
        let query = Source::Query(Query::CableIdentity);
        bench.command_source(query);
        bench.run(ms(200));
        if round < 2 {
            bench.ask_sink(Sink::SwapVconn, |e| *e == SinkEvent::VconnSource(false));
        } else {
            bench.ask_source(Source::SwapVconn, |e| *e == SourceEvent::VconnSource(true));
        }
        bench.until(ms(200), "return", |w| !w.sink_has_vconn());
        bench.ask_source(query, |e| {
            matches!(e, SourceEvent::Reply(Reply::CableIdentity(_)))
        });
        bench.clear_events();
        bench.command_sink(Sink::DiscoverCable);
        bench.run(ms(200));
        assert!(bench.sink_saw(|e| *e == SinkEvent::InvalidCommand));
    }
    bench.assert_working();
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn either_side_can_swap_data_roles() {
    use pd_sink::DataRole::{Dfp, Ufp};
    let mut bench = Setup::new(100, FIVE_AMPS).attached();
    bench.until(ms(3_000), "contract", |w| w.contract().is_some());
    bench.run(ms(300));
    bench.ask_sink(Sink::SwapDataRole, |e| *e == SinkEvent::DataRole(Dfp));
    bench.assert_working();
    bench.ask_source(Source::SwapDataRole, |e| *e == SourceEvent::DataRole(Dfp));
    bench.assert_working();
    assert_eq!(bench.resets(), (0, 0));
    // A Hard Reset returns to the roles at attach.
    bench.ask_source(Source::SwapDataRole, |e| *e == SourceEvent::DataRole(Ufp));
    bench.ask_sink(Sink::HardReset, |e| *e == SinkEvent::DataRole(Ufp));
    bench.assert_working();
}

/// Discover the partner and the cable, then use a mode of each (§8.7).
#[test]
fn either_side_can_control_modes_as_dfp() {
    use pd_source::ModeEvent::{Answer, Attention, Entered, Exited, VendorMessage};
    use pd_source::{CablePlug, DiscoveryTarget as To, ModeCommand, ModeTarget, SvidCommand};
    let near = ModeTarget::Cable(CablePlug::Near);
    let mut bench = Setup::new(100, FIVE_AMPS).attached();
    bench.until(ms(3_000), "contract", |w| w.contract().is_some());
    bench.run(ms(300));

    let query = |q| Source::Query(q);
    let replied = |e: &SourceEvent| matches!(e, SourceEvent::Reply(_));
    bench.ask_source(query(Query::Identity), replied);
    bench.ask_source(query(Query::Svids(To::Partner)), replied);
    bench.ask_source(query(Query::CableIdentity), replied);
    bench.ask_source(query(Query::Svids(To::Cable)), replied);
    let entered = |e: &SourceEvent| matches!(e, SourceEvent::Mode(Entered(_)));
    for (svid, position) in [(0x8087, 1), (0x8087, 2), (0x1234, 1), (PLUG_SVID, 1)] {
        let entry = bench.with(|w| w.source.modes.entry(svid, position));
        bench.ask_source(Source::Mode(ModeCommand::Enter(entry)), entered);
    }
    bench.assert_working();
    assert_eq!(bench.with(|w| w.source.modes.active.len()), 4);
    assert_eq!(bench.with(|w| w.sink.modes.active.len()), 3);

    let mode = bench.with(|w| w.sink.modes.active[0]);
    let attention = ModeCommand::Attention(mode, Some(9));
    bench.command_sink(Sink::Mode(attention));
    bench.until(ms(200), "Attention", |w| {
        let expected = SourceEvent::Mode(Attention(mode, Some(9)));
        w.source.events.contains(&expected)
    });
    for command in [
        ModeCommand::Svid(SvidCommand::new(mode, 16, &[1, 2]).unwrap()),
        ModeCommand::Vendor(
            mode.target,
            pd_source::VendorMessage::new(mode.svid, 1, &[]).unwrap(),
        ),
        ModeCommand::Vendor(
            near,
            pd_source::VendorMessage::new(PLUG_SVID, 1, &[]).unwrap(),
        ),
    ] {
        bench.ask_source(Source::Mode(command), |e| {
            matches!(e, SourceEvent::Mode(Answer(..) | VendorMessage(..)))
        });
    }

    // No data role swap before all of them have ended (§7.12.1).
    let exited = |e: &SourceEvent| matches!(e, SourceEvent::Mode(Exited(_)));
    for target in [ModeTarget::Partner, near] {
        bench.ask_source(Source::Mode(ModeCommand::ExitAll(target)), exited);
    }
    bench.assert_working();
    assert!(bench.with(|w| w.sink.modes.active.is_empty()));
    bench.ask_source(Source::SwapDataRole, |e| {
        matches!(e, SourceEvent::DataRole(_))
    });

    // The other way round.
    bench.ask_sink(Sink::DiscoverIdentity, |e| {
        matches!(e, SinkEvent::Identity(_))
    });
    bench.ask_sink(Sink::DiscoverSvids(To::Partner), |e| {
        matches!(e, SinkEvent::Svids(_))
    });
    let entry = bench.with(|w| w.sink.modes.entry(0x1234, 1));
    bench.ask_sink(Sink::Mode(ModeCommand::Enter(entry)), |e| {
        matches!(e, SinkEvent::Mode(Entered(_)))
    });
    bench.assert_working();
    assert_eq!(bench.with(|w| w.source.modes.active.len()), 1);
    assert_eq!(bench.resets(), (0, 0));
    bench.ask_sink(Sink::HardReset, |e| matches!(e, SinkEvent::Mode(Exited(_))));
    bench.assert_working();
    assert!(bench.with(|w| w.source.modes.active.is_empty()));
}

/// Security, firmware update and vendor payloads between the ports and with an
/// active cable, in SPR and EPR Mode, of 25 random sizes.
#[test]
fn payloads_arrive_complete_in_every_direction() {
    use pd_source::PayloadKind::{FirmwareUpdateRequest, SecurityRequest, Vendor};
    use pd_source::{CablePlug, ModeTarget};
    let near = ModeTarget::Cable(CablePlug::Near);
    for seed in 0..25 {
        let setup = Setup::new(240, Some(Marker::ACTIVE_5A));
        let mut bench = Setup { seed, ..setup }.attached();
        if seed % 2 == 0 {
            bench.until(ms(3_000), "contract", |w| w.contract().is_some());
            bench.run(ms(300));
        } else {
            enter_epr(&mut bench);
        }
        bench.ask_source(Source::Query(Query::CableIdentity), |e| {
            matches!(e, SourceEvent::Reply(_))
        });
        for kind in [SecurityRequest, FirmwareUpdateRequest, Vendor] {
            for target in [ModeTarget::Partner, near] {
                let before = bench.with(|w| w.payloads.received);
                bench.ask_source(Source::SendPayload(target, kind), |e| {
                    *e == SourceEvent::PayloadSent(target, kind)
                });
                bench.run(ms(200));
                let [partner, plug] = bench.with(|w| w.payloads.received);
                // The partner gets the request and sends its answer.
                let expected = match target {
                    ModeTarget::Partner => [2, 0],
                    ModeTarget::Cable(_) => [0, 1],
                };
                assert_eq!([partner - before[0], plug - before[1]], expected);
            }
            let before = bench.with(|w| w.payloads.received[0]);
            bench.ask_sink(Sink::SendPayload(ModeTarget::Partner, kind), |e| {
                *e == SinkEvent::PayloadSent(ModeTarget::Partner, kind)
            });
            bench.run(ms(200));
            let expected = if kind == Vendor { 1 } else { 2 };
            assert_eq!(bench.with(|w| w.payloads.received[0]) - before, expected);
        }
        bench.assert_working();
        assert_eq!(bench.resets(), (0, 0));
    }
}

/// Both ports in both data roles, with VCONN from either side (§§7.1.2, 7.29).
#[test]
fn either_side_can_reset_the_usb_connection() {
    use pd_source::{CablePlug, DataReset, ModeTarget, UsbAnswer};
    let near = ModeTarget::Cable(CablePlug::Near);
    let usb4 = EnterUsb::host(UsbMode::Usb4);
    let partner = ModeTarget::Partner;
    for marker in [None, FIVE_AMPS, Some(Marker::ACTIVE_5A)] {
        let mut bench = Setup::new(if marker.is_some() { 100 } else { 60 }, marker).attached();
        bench.until(ms(3_000), "contract", |w| w.contract().is_some());
        bench.run(ms(300));
        let contract = bench.contract();
        let active = marker.is_some_and(|marker| marker.active);
        let accepted = |target| SourceEvent::EnterUsb(target, UsbAnswer::Accepted);
        for round in 0..8 {
            let (sink_is_dfp, swapped, from_sink) =
                (round & 1 != 0, round & 2 != 0, round & 4 != 0);
            bench.note(format!("round {round}"));
            if bench.with(|w| w.referee.dfp() == Some(Node::Sink)) != sink_is_dfp {
                bench.ask_source(Source::SwapDataRole, |e| {
                    matches!(e, SourceEvent::DataRole(_))
                });
            }
            if swapped {
                bench.ask_source(Source::SwapVconn, |e| {
                    matches!(e, SourceEvent::VconnSource(_))
                });
            }
            if sink_is_dfp {
                bench.ask_sink(Sink::EnterUsb(partner, usb4), |e| {
                    *e == SinkEvent::EnterUsb(partner, UsbAnswer::Accepted)
                });
            } else {
                bench.ask_source(Source::EnterUsb(partner, usb4), |e| *e == accepted(partner));
                if active && !bench.with(|w| w.sink_has_vconn()) {
                    let query = Source::Query(Query::CableIdentity);
                    bench.ask_source(query, |e| matches!(e, SourceEvent::Reply(_)));
                    bench.ask_source(Source::EnterUsb(near, usb4), |e| *e == accepted(near));
                    assert_eq!(bench.with(|w| w.wire.plug.usb), Some(usb4.raw()));
                }
            }
            bench.run(ms(120));
            bench.with(|w| w.compare_modes());
            assert_eq!(bench.with(|w| w.source.modes.usb), Some(usb4));
            if from_sink {
                bench.ask_sink(Sink::ResetData, |e| {
                    *e == SinkEvent::DataReset(DataReset::Done)
                });
            } else {
                bench.ask_source(Source::ResetData, |e| {
                    *e == SourceEvent::DataReset(DataReset::Done)
                });
            }
            bench.run(ms(120));
            let sessions = bench.with(|w| (w.source.modes.usb, w.sink.modes.usb, w.wire.plug.usb));
            assert_eq!(sessions, (None, None, None));
            assert_eq!(bench.with(|w| w.sink_has_vconn()), sink_is_dfp);
            if marker.is_some() && !sink_is_dfp {
                let query = Source::Query(Query::CableIdentity);
                bench.ask_source(query, |e| matches!(e, SourceEvent::Reply(_)));
            }
        }
        assert_eq!(bench.contract(), contract);
        bench.assert_working();
        assert_eq!(bench.resets(), (0, 0));
        let count = bench.with(|w| (w.referee.data_resets, w.source.modes.data_resets));
        assert_eq!(count, (8, 8));
    }
}

#[test]
fn a_sink_may_decline_vconn() {
    let mut bench = Setup::new(100, FIVE_AMPS).attached();
    bench.with(|w| w.sink.accept_vconn = false);
    bench.expect(ms(3_000), 20_000, 3_000);
    bench.run(ms(500));
    bench.ask_source(Source::SwapVconn, |e| *e == SourceEvent::Rejected);
    assert!(!bench.with(|w| w.sink_has_vconn()));
    bench.assert_working();
}

/// The sink sees the first capabilities in a Revision 2.0 frame and answers
/// with the same revision. From there on both engines run PD 2.0 (§6.1.3.1).
#[test]
fn a_revision_2_pair_works_without_rp_signaling() {
    let mut bench = Setup {
        power: Power::managed(60),
        rev2: true,
        ..Setup::new(60, None).want(Want::Fixed(9_000, 3_000))
    }
    .attached();
    bench.expect(ms(5_000), 9_000, 3_000);
    assert!(bench.with(|w| w.referee.rev2));
    for (mv, ma) in [
        (20_000, 3_000),
        (5_000, 1_000),
        (15_000, 2_000),
        (15_000, 3_000),
    ] {
        bench.request(Want::Fixed(mv, ma));
        bench.expect(ms(2_000), mv, ma);
    }
    bench.assert_working();
    bench.offer(Power::managed(27));
    bench.want(Want::Most(3_000));
    bench.command_source(Source::UpdateOffer);
    bench.expect(ms(2_000), 9_000, 3_000);
    assert_eq!(bench.resets(), (0, 0));
}

#[test]
fn slow_controllers_and_supplies_stay_within_every_limit() {
    for latency in [0, 500, 2_000] {
        let setup = Setup::new(240, EPR).want(Want::Most(5_000));
        let mut bench = Setup {
            latency: [Duration::from_micros(latency); 2],
            pace: Pace::Slow,
            ..setup
        }
        .attached();
        enter_epr(&mut bench);
        bench.expect(ms(3_000), 48_000, 5_000);
        bench.assert_working();
        assert_eq!(bench.resets(), (0, 0), "{latency} µs");
    }
}

/// The sink wakes up late. Capabilities repeat until it answers (§9.2.3.4).
#[test]
fn a_late_sink_still_gets_its_contract() {
    for boot in [0, 30, 700, 9_000, 30_000] {
        let setup = Setup::new(60, None);
        let mut bench = Setup {
            sink_boots_after: ms(boot),
            ..setup
        }
        .attached();
        bench.expect(ms(boot + 6_000), 20_000, 3_000);
    }
}
