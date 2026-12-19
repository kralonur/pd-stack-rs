//! Every pair of operations, the second one at many moments during and after the
//! first. Nothing gets lost, so everything has to end well.

use embassy_time::Duration;
use pd_message::enter_usb::{EnterUsb, UsbMode};
use pd_message::pdo::FrsCurrent;
use pd_message::status::{SinkAlert, SourceAlert};
use pd_sink::Command as Sink;
use pd_source::Command as Source;
use pd_source::{CablePlug, DiscoveryTarget, ModeTarget, PayloadKind, Query};

use crate::bench::{Bench, Setup, Want, ms, sweep};
use crate::plug::Marker;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    Source(Source),
    Sink(Sink),
    /// Another Request.
    Want,
}

#[derive(Debug, Clone, Copy)]
struct Case {
    epr: bool,
    /// Of both drivers, in microseconds.
    latency: [u64; 2],
    first: Op,
    second: Op,
    /// From one command to the other, in microseconds.
    at: u64,
}

const LATENCIES: [[u64; 2]; 7] = [
    [150, 150],
    [150, 1_500],
    [1_500, 150],
    [1_500, 1_500],
    [20, 600],
    [150, 4_000],
    [4_000, 150],
];

fn operations() -> Vec<Op> {
    let near = ModeTarget::Cable(CablePlug::Near);
    let source = [
        Source::UpdateOffer,
        Source::SwapVconn,
        Source::SwapDataRole,
        Source::SwapPowerRole,
        Source::FastRoleSwap,
        Source::ResetData,
        Source::HardReset,
        Source::ExitEpr,
        Source::Query(Query::CableIdentity),
        Source::Query(Query::SinkCapabilities),
        Source::Query(Query::Svids(DiscoveryTarget::Partner)),
        Source::SendPayload(ModeTarget::Partner, PayloadKind::Vendor),
        Source::SendPayload(near, PayloadKind::Vendor),
        Source::SendAlert(SourceAlert::UPDATE_INFORMATIONAL_CAPABILITIES),
        Source::EnterUsb(ModeTarget::Partner, EnterUsb::host(UsbMode::Usb4)),
    ];
    let sink = [
        Sink::GetSourceCapabilities,
        Sink::SwapVconn,
        Sink::SwapDataRole,
        Sink::SwapPowerRole,
        Sink::ResetData,
        Sink::HardReset,
        Sink::DiscoverCable,
        Sink::GetRevision,
        Sink::SendPayload(ModeTarget::Partner, PayloadKind::Vendor),
        Sink::SendPayload(near, PayloadKind::Vendor),
        Sink::SendAlert(SinkAlert::POWER_BUTTON_PRESS),
    ];
    let source = source.into_iter().map(Op::Source);
    source
        .chain(sink.into_iter().map(Op::Sink))
        .chain([Op::Want])
        .collect()
}

/// Close together at first: most exchanges are over after a few milliseconds, or, if
/// the source has to wait for tSinkTx, after 30.
fn moments() -> impl Iterator<Item = u64> {
    let first = (0..200).map(|i| i * 200);
    let next = (20..30).map(|i| i * 2_000);
    first.chain(next).chain((3..40).map(|i| i * 20_000))
}

fn cases() -> impl Iterator<Item = Case> {
    let operations = operations();
    let pairs: Vec<_> = (operations.iter())
        .flat_map(|first| operations.iter().map(|second| (*first, *second)))
        .collect();
    [false, true].into_iter().flat_map(move |epr| {
        let pairs = pairs.clone();
        LATENCIES.into_iter().flat_map(move |latency| {
            pairs.clone().into_iter().flat_map(move |(first, second)| {
                moments().map(move |at| Case {
                    epr,
                    latency,
                    first,
                    second,
                    at,
                })
            })
        })
    })
}

impl Op {
    fn start(self, bench: &Bench) {
        match self {
            Self::Source(command) => bench.command_source(command),
            Self::Sink(command) => bench.command_sink(command),
            Self::Want => {
                bench.want(Want::Fixed(9_000, 1_000));
                bench.command_sink(Sink::GetSourceCapabilities);
            }
        }
    }

    fn is_hard_reset(self) -> bool {
        matches!(
            self,
            Self::Source(Source::HardReset) | Self::Sink(Sink::HardReset)
        )
    }

    /// A Data Reset cannot be interrupted, and the partner does not watch for the
    /// signal of a Fast Role Swap during a power role swap, nor soon after it.
    fn excludes_fast_swap(self) -> bool {
        self.is_hard_reset()
            || matches!(
                self,
                Self::Source(Source::ResetData | Source::SwapPowerRole | Source::FastRoleSwap)
                    | Self::Sink(Sink::ResetData | Sink::SwapPowerRole)
            )
    }
}

fn run(case: &Case, seed: u64) {
    let (watts, marker) = if case.epr {
        (140, Marker::EPR_5A)
    } else {
        (60, Marker::ACTIVE_5A)
    };
    let mut bench = Setup {
        latency: case.latency.map(Duration::from_micros),
        seed,
        recovers: true,
        signals_by_itself: seed.is_multiple_of(2),
        fast_swap: FrsCurrent::Current1A5,
        ..Setup::new(watts, Some(marker)).dual()
    }
    .attached();
    bench.run(ms(1_500));
    bench.settle(ms(8_000));
    let before = bench.resets();
    case.first.start(&bench);
    bench.run(Duration::from_micros(case.at));
    case.second.start(&bench);
    bench.run(ms(1_000));
    bench.settle(ms(12_000));
    let after = bench.resets();
    assert!(!bench.vconn_unclear(), "nobody or both supply VCONN");
    bench.assert_working();
    bench.assert_informed();
    let pair = [(case.first, case.second), (case.second, case.first)];
    if bench.recoveries > 0 {
        let expected = pair.iter().any(|(one, other)| {
            *one == Op::Source(Source::FastRoleSwap) && other.excludes_fast_swap()
        });
        assert!(expected, "error recovery");
        return;
    }
    assert_eq!(bench.resets(), after, "a reset without a cause");
    if !pair.iter().any(|(one, _)| one.is_hard_reset()) {
        assert_eq!(after, before, "an unexpected reset");
    }
}

/// `LOOPBACK_PAIRS=1` runs all of them. With `LOOPBACK_PAIRS=26 LOOPBACK_FIRST=7`, one
/// of 26 processes takes its share.
#[test]
fn every_pair_of_operations_ends_well() {
    let number = |name| {
        let text = std::env::var(name).ok()?;
        Some(text.parse::<usize>().expect("a number"))
    };
    // A prime, so that all pairs and moments have their turn.
    let step = number("LOOPBACK_PAIRS").unwrap_or(2_503);
    let first = number("LOOPBACK_FIRST").unwrap_or(0);
    let cases = cases().enumerate().skip(first).step_by(step);
    sweep(cases, |(i, case)| run(case, *i as u64));
}
