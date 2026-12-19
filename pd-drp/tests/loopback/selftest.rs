//! The simulator without the source engine: a scripted source drives the real
//! sink, and single violations prove that the referee objects.

use std::panic::{AssertUnwindSafe, catch_unwind};

use embassy_time::{Duration, Instant};
use pd_message::vdm::CableIdentity;
use pd_message::{Body, Message};
use pd_phy::{Rp, TxMode};
use pd_sink::Command as Sink;
use pd_sink::Event as SinkEvent;

use crate::bench::{Bench, Setup, Want, ms};
use crate::plug::{Marker, Plug};
use crate::power::Pace;
use crate::wire::{Node, Slot};

fn scripted(watts: u32, marker: Option<Marker>) -> Setup {
    Setup {
        scripted: true,
        ..Setup::new(watts, marker)
    }
}

#[test]
fn a_scripted_source_powers_the_sink() {
    for (watts, marker, mv, ma) in [
        (15, None, 5_000, 3_000),
        (27, None, 9_000, 3_000),
        (60, None, 20_000, 3_000),
        (100, Some(Marker::PASSIVE_5A), 20_000, 5_000),
    ] {
        for pace in [Pace::Brisk, Pace::Slow] {
            let setup = scripted(watts, marker).want(Want::Most(ma));
            let mut bench = Setup { pace, ..setup }.attached();
            bench.expect(ms(2_000), mv, ma);
            bench.assert_working();
            assert_eq!(bench.resets(), (0, 0));
        }
    }
}

#[test]
fn a_scripted_source_runs_programmable_supplies() {
    let marker = Some(Marker::PASSIVE_5A);
    let mut bench = scripted(100, marker)
        .want(Want::Pps(9_000, 2_000))
        .attached();
    bench.expect(ms(2_000), 9_000, 2_000);
    for mv in [9_020, 9_520, 21_000, 5_000] {
        bench.request(Want::Pps(mv, 2_000));
        bench.expect(ms(1_000), mv, 2_000);
    }
    bench.request(Want::Avs(12_000, 3_000));
    bench.expect(ms(1_000), 12_000, 3_000);
}

#[test]
fn a_scripted_source_enters_epr_and_swaps_vconn() {
    let setup = scripted(140, Some(Marker::EPR_5A)).want(Want::Most(5_000));
    let mut bench = Setup {
        enters_epr: true,
        ..setup
    }
    .attached();
    bench.expect(ms(3_000), 28_000, 5_000);
    bench.ask_sink(Sink::SwapVconn, |e| *e == SinkEvent::VconnSource(true));
    bench.ask_sink(Sink::DiscoverCable, |e| {
        matches!(e, SinkEvent::CableIdentity(_))
    });
    bench.ask_sink(Sink::SwapVconn, |e| *e == SinkEvent::VconnSource(false));
    bench.run(Duration::from_secs(5));
    assert_eq!(bench.resets(), (0, 0));
    bench.command_sink(Sink::HardReset);
    bench.until(ms(1_000), "Hard Reset", |w| w.contract().is_none());
    bench.expect(ms(6_000), 28_000, 5_000);
}

/// The wire alone: frames that get lost are repeated, others come once.
#[test]
fn a_scripted_source_survives_single_losses() {
    for index in 0..12 {
        for lost in [Slot::Frame(index), Slot::GoodCrc(index)] {
            let mut bench = scripted(60, None).attached();
            bench.faults(move |slot, _| slot == lost);
            bench.expect(ms(8_000), 20_000, 3_000);
        }
    }
}

#[test]
fn plugs_describe_themselves() {
    // Discover Identity REQ, SVDM 2.1 in a Revision 3 frame.
    let request = [0x8f, 0x10, 0x01, 0xa8, 0x00, 0xff];
    for (marker, ma, epr) in [
        (Marker::PASSIVE_3A, 3_000, Some(false)),
        (Marker::PASSIVE_5A, 5_000, Some(false)),
        (Marker::EPR_5A, 5_000, Some(true)),
        (Marker::PD2_5A, 5_000, None),
    ] {
        let mut plug = Plug::new(Some(marker));
        plug.hear(&request, Instant::MIN);
        let (_, frame) = plug.reply.expect("a reply");
        let message = Message::parse(&frame).unwrap();
        assert_eq!(message.header.revision(), Some(marker.revision));
        let Body::Data(ack) = message.body else {
            panic!("no objects");
        };
        let cable = CableIdentity::from_ack(ack, marker.revision).expect("a passive cable");
        assert_eq!(cable.max_current().map(|c| c.0), Some(ma), "{marker:?}");
        assert_eq!(cable.epr_capable(), epr, "{marker:?}");
    }
}

/// Header bytes of control messages: type, revision and roles, then MessageID.
/// The IDs are ones that neither port has just used.
#[test]
fn the_referee_objects() {
    const SOURCE: u8 = 0x80 | 1 << 5;
    const SINK: u8 = 0x80;
    type Crime = fn(&mut Bench);
    let crimes: [(&str, Crime); 14] = [
        ("role bits", |b| {
            b.inject(Node::Source, &[SINK | 0x07, 5 << 1], TxMode::Normal)
        }),
        ("role bits", |b| {
            b.inject(
                Node::Sink,
                &[SOURCE | 0x07, 0x01 | 5 << 1],
                TxMode::StartAms,
            )
        }),
        ("tSinkTx", |b| {
            b.inject(
                Node::Source,
                &[SOURCE | 0x08, 0x01 | 5 << 1],
                TxMode::Normal,
            )
        }),
        ("tSinkTx", |b| {
            b.set_rp(Rp::SinkTxNg);
            b.run(ms(10));
            b.inject(
                Node::Source,
                &[SOURCE | 0x08, 0x01 | 5 << 1],
                TxMode::Normal,
            );
        }),
        ("tSinkDelay", |b| {
            b.set_rp(Rp::SinkTxNg);
            b.run(ms(10));
            b.inject(Node::Sink, &[SINK | 0x07, 5 << 1], TxMode::Normal);
        }),
        ("must check Rp", |b| {
            b.inject(Node::Sink, &[SINK | 0x07, 5 << 1], TxMode::Normal)
        }),
        ("repeats a MessageID", |b| {
            b.inject(Node::Sink, &[SINK | 0x07, 0 << 1], TxMode::StartAms);
        }),
        ("without a transition", |b| {
            b.inject(
                Node::Source,
                &[SOURCE | 0x06, 0x01 | 5 << 1],
                TxMode::Normal,
            );
        }),
        ("accepts nothing", |b| {
            b.inject(
                Node::Source,
                &[SOURCE | 0x03, 0x01 | 5 << 1],
                TxMode::Normal,
            );
        }),
        ("malformed", |b| {
            b.inject(Node::Sink, &[SINK | 0x02, 0x10 | 5 << 1], TxMode::Normal)
        }),
        ("sink draws", |b| {
            b.with(|w| w.load.draw(3_100, 20_000, Instant::now()));
            b.run(ms(5));
        }),
        ("allowed 18500", |b| {
            b.with(|w| w.vbus.go(17_000, 50, Instant::now()));
            b.run(ms(20));
        }),
        ("make before it breaks", |b| {
            b.with(|w| w.wire.set_vconn(Node::Source, false, Instant::now()));
        }),
        ("without a VCONN_Swap", |b| {
            b.with(|w| w.wire.set_vconn(Node::Sink, true, Instant::now()));
        }),
    ];
    for (complaint, crime) in crimes {
        let mut bench = scripted(60, Some(Marker::PASSIVE_3A)).attached();
        bench.expect(ms(3_000), 20_000, 3_000);
        let panic = catch_unwind(AssertUnwindSafe(|| crime(&mut bench)));
        let panic = panic.expect_err(complaint);
        let text = panic.downcast_ref::<String>().cloned();
        let text = text.or(panic.downcast_ref::<&str>().map(|text| text.to_string()));
        let text = text.expect("a message");
        assert!(
            text.contains(complaint),
            "expected {complaint:?}, got {text:?}"
        );
    }
}
