//! SPR conformance of the source engine, written from R3.3 V1.0 and PD 2.0
//! V1.3 without sight of the implementation. A PS_RDY too early, a contract
//! kept too long or a missed reset can put the wrong voltage on a sink.
//! Limits are the ranges of Tables 4.7, 4.9 and 7.10, never nominal values.

mod common;

use std::ops::RangeInclusive;
use std::pin::pin;
use std::task::{Context, Poll, Waker};

use common::{Op, Port, Session, config, header, source_frame};
use embassy_time::{Duration, Instant, MockDriver, Timer};
use pd_message::pdo::SourcePdo;
use pd_message::units::{Milliamps as Ma, Millivolts as Mv, Milliwatts as Mw};
use pd_phy::{Rp, Sop, TxError};
use pd_source::{
    CableConnection, Command, Config, Decision, Error, Event, ModeTarget, Offer, PayloadKind,
    Query, Request, Supply, run,
};

// Fixed supplies of 3 A at 5, 9 and 15 V (Tables 6.8 and 6.10).
const FIVE: u32 = 0x0001_912c;
const NINE: u32 = 0x0002_d12c;
const FIFTEEN: u32 = 0x0004_b12c;
const FIXED: &[u32] = &[FIVE, NINE, FIFTEEN];
// SPR AVS to 15 V, then PPS 5–11 V and 5–16 V, 3 A each (Tables 6.13, 6.15).
const AVS: u32 = 0xe004_b000;
const PPS_9: u32 = 0xc0dc_323c;
const PPS_15: u32 = 0xc140_323c;
const FULL: &[u32] = &[FIVE, NINE, FIFTEEN, AVS, PPS_9, PPS_15];

// Message types (Tables 6.4 and 6.5). DATA marks a message with objects.
const DATA: u8 = 0x20;
const CAPS: u8 = DATA | 0x01;
const REVISION: u8 = DATA | 0x0c;
const VDM: u8 = DATA | 0x0f;
const ACCEPT: u8 = 0x03;
const REJECT: u8 = 0x04;
const PS_RDY: u8 = 0x06;
const GET_SOURCE_CAP: u8 = 0x07;
const GET_SINK_CAP: u8 = 0x08;
const SOFT_RESET: u8 = 0x0d;
const NOT_SUPPORTED: u8 = 0x10;
const GET_SINK_CAP_EXTENDED: u8 = 0x16;
const GET_REVISION: u8 = 0x18;
const RESERVED: u8 = 0x19;

const REQUEST: u8 = 0x02;
const REV2: u8 = 0b01;
const REV3: u8 = 0b10;
/// Capability Mismatch (Table 6.19, B26).
const MISMATCH: u32 = 1 << 26;

const UNSTRUCTURED_VDM: u32 = 0x1234_0000;
const DISCOVER_IDENTITY: u32 = 0xff00_a801;

/// tPPSTimeout and tSendHardReset, less the rounding of the test clock.
const PPS_TIMEOUT: RangeInclusive<u64> = 11_998..=15_015;

type Log = [(u64, Op)];
/// Name of a protocol state and how to get there.
type Phase = (&'static str, fn() -> Session);

fn now() -> u64 {
    Instant::now().as_millis()
}

fn offer(words: &[u32]) -> Offer {
    let pdos: Vec<_> = words.iter().map(|&w| SourcePdo::from_raw(w)).collect();
    Offer::new(&pdos, &[]).unwrap()
}

fn port(words: &[u32]) -> Port {
    let port = Port::default();
    port.offer.set(offer(words));
    port
}

/// A 45 W Guaranteed Capability Port: always offers `FIXED` or `FULL`.
fn guaranteed() -> Config {
    Config {
        maximum_pdp: Mw(45_000),
        guaranteed_pdp: Mw(45_000),
        ..config()
    }
}

/// A Managed Capability Port that may drop from 45 W to 15 W (§3.2.3).
fn managed() -> Config {
    Config {
        guaranteed_pdp: Mw(15_000),
        ..guaranteed()
    }
}

/// Request for a Fixed supply (Table 6.19).
const fn fixed(position: u32, ma: u32) -> u32 {
    position << 28 | (ma / 10) << 10 | (ma / 10)
}

/// Request for a PPS supply (Table 6.21).
fn pps(position: u32, mv: u32, ma: u32) -> u32 {
    position << 28 | (mv / 20) << 9 | (ma / 50)
}

fn caps(revision: u8, id: u8, words: &[u32]) -> Vec<u8> {
    source_frame(0x01, revision, id, words)
}

fn control(kind: u8, id: u8) -> Vec<u8> {
    source_frame(kind, REV3, id, &[])
}

/// Message type of a source frame, with `DATA` added if it carries objects.
fn frame_kind(frame: &[u8]) -> u8 {
    let data = if frame[1] & 0x70 == 0 { 0 } else { DATA };
    (frame[0] & 0x1f) | data
}

fn kind(op: &Op) -> Option<u8> {
    match op {
        Op::Tx(Sop::Sop, frame) => Some(frame_kind(frame)),
        _ => None,
    }
}

fn sends(expected: u8) -> impl Fn(&Op) -> bool {
    move |op| kind(op) == Some(expected)
}

fn message_id(frame: &[u8]) -> u8 {
    frame[1] >> 1 & 7
}

fn is_contract(op: &Op) -> bool {
    matches!(op, Op::Event(Event::Contract(_)))
}

fn frames(log: &Log) -> Vec<Vec<u8>> {
    log.iter()
        .filter_map(|(_, op)| match op {
            Op::Tx(Sop::Sop, frame) => Some(frame.clone()),
            _ => None,
        })
        .collect()
}

fn count(log: &Log, matching: impl Fn(&Op) -> bool) -> usize {
    log.iter().filter(|(_, op)| matching(op)).count()
}

/// Time of the first matching entry.
fn at(log: &Log, matching: impl Fn(&Op) -> bool, what: &str) -> u64 {
    log.iter()
        .find(|(_, op)| matching(op))
        .unwrap_or_else(|| panic!("no {what} in {log:#?}"))
        .0
}

/// The log without Rp values that let the sink talk. Repeating one is allowed.
fn visible(log: Vec<(u64, Op)>) -> Vec<Op> {
    log.into_iter()
        .map(|(_, op)| op)
        .filter(|op| !matches!(op, Op::Rp(Rp::TypeC | Rp::SinkTxOk)))
        .collect()
}

#[track_caller]
fn within(allowed: RangeInclusive<u64>, ms: u64, what: &str) {
    assert!(
        allowed.contains(&ms),
        "{what}: {ms} ms, expected {allowed:?}"
    );
}

/// Attach and run to the first offer.
fn attach(port: Port, config: Config) -> Session {
    let mut s = Session::new(port, config);
    s.until(600, sends(CAPS));
    s
}

/// Send a Request and run until its contract is in force.
fn request(s: &mut Session, rdo: u32) {
    s.data(REQUEST, &[rdo]);
    s.until(400, is_contract);
}

/// Attach, negotiate `rdo` and start with an empty log. The source has used
/// MessageIDs 0 to 2, the sink ID 0.
fn contract(port: Port, config: Config, rdo: u32) -> Session {
    let mut s = attach(port, config);
    request(&mut s, rdo);
    s.advance(1);
    s.take_log();
    s
}

/// Soft_Reset always has MessageID 0 (§7.32.1.2).
fn soft_reset(s: &Port) {
    s.reset_ids();
    s.control(SOFT_RESET);
}

/// Answer the source's Soft_Reset.
fn accept_soft_reset(s: &Port) {
    s.reset_ids();
    s.control(ACCEPT);
}

fn vendor_messages(s: &Port) {
    s.data(0x0f, &[DISCOVER_IDENTITY]);
    s.data(0x0f, &[UNSTRUCTURED_VDM]);
    // Chunk 0 of a longer Vendor_Defined_Extended: must not be solicited.
    s.chunk(0x1e, 0, 100, &[0x55; 26]);
}

#[test]
fn a_contradictory_configuration_touches_no_hardware() {
    let contradictions = [
        // §3.2: the guaranteed power cannot exceed the maximum.
        Config {
            guaranteed_pdp: Mw(27_000),
            ..config()
        },
        // Only `pd_drp` can change the power role.
        Config {
            dual_role_power: true,
            ..config()
        },
    ];
    for config in contradictions {
        let s = Session::new(Port::default(), config);
        let exit = s.exit();
        assert!(matches!(exit, Some(Error::InvalidConfig)), "{exit:?}");
        assert!(s.take_log().is_empty(), "PHY or supply was used");
    }
}

#[test]
fn attach_presents_rp_and_vbus_and_offers_within_250_ms() {
    // §§5.2.2, 7.31.3.3: tFirstSourceCap counts from VBUS good, not from attach.
    for vbus_on in [0, 5, 270] {
        let port = Port::default();
        port.vbus_on_ms.set(vbus_on);
        let mut s = Session::new(port, config());
        let offered = s.until(600, sends(CAPS));
        let log = s.take_log();
        let good = at(&log, |op| *op == Op::Settled, "VBUS good");
        within(0..=250, offered - good, "tFirstSourceCap");
        let ops: Vec<_> = log
            .into_iter()
            .map(|(_, op)| op)
            .filter(|op| *op != Op::Vconn(false))
            .collect();
        // Rev 3.x, Source, DFP, MessageID 0, one object: 5 V at 3 A.
        let first = vec![0xa1, 0x11, 0x2c, 0x91, 0x01, 0x00];
        assert_eq!(
            ops,
            [
                Op::Rp(Rp::TypeC),
                Op::VbusOn,
                Op::Settled,
                Op::Tx(Sop::Sop, first)
            ],
            "expected Type-C Rp, then VBUS, then only the offer"
        );
    }
}

#[test]
fn device_flags_appear_only_in_the_first_object() {
    // Table 6.8: B28 suspend, B27 unconstrained, B26 USB, B24 unchunked.
    for flag in [0, 1 << 28, 1 << 27, 1 << 26, 1 << 24] {
        let port = port(FIXED);
        port.unchunked.set(flag == 1 << 24);
        port.offer
            .set(offer(FIXED).with_unconstrained_power(flag == 1 << 27));
        let config = Config {
            usb_suspend: flag == 1 << 28,
            usb_communications: flag == 1 << 26,
            ..guaranteed()
        };
        let s = attach(port, config);
        assert_eq!(
            s.take_tx(),
            [caps(REV3, 0, &[FIVE | flag, NINE, FIFTEEN])],
            "device flag {flag:#x}"
        );
    }
}

#[test]
fn unanswered_offers_repeat_every_100_to_200_ms_then_idle() {
    // §§7.31.3.1, 7.32.4. The ID advances after a failed message (§9.1.2.2.1.9).
    let port = Port::default();
    port.sink_absent.set(true);
    let mut s = Session::new(port, config());
    s.advance(50 * 200 + 5 * 5_000 + 300);
    let log = s.take_log();
    for (at, op) in &log {
        assert!(
            matches!(op, Op::Rp(Rp::TypeC) | Op::VbusOn | Op::Settled)
                || matches!(op, Op::Event(Event::NoPartner) | Op::Vconn(false))
                || kind(op) == Some(CAPS),
            "a port without PD only gets 5 V and offers, not {op:?} at {at} ms"
        );
    }
    for (n, frame) in frames(&log).iter().enumerate() {
        assert_eq!(
            *frame,
            caps(REV3, (n % 8) as u8, &[FIVE]),
            "offer {n} has the next MessageID"
        );
    }
    let gave_up = log
        .iter()
        .position(|(_, op)| *op == Op::Event(Event::NoPartner))
        .expect("NoPartner after nCapsCount");
    assert_eq!(count(&log[..gave_up], sends(CAPS)), 50, "nCapsCount");
    assert_eq!(count(&log, |op| *op == Op::Event(Event::NoPartner)), 1);
    let sent: Vec<_> = log.iter().filter(|(_, op)| sends(CAPS)(op)).collect();
    assert!(sent.len() > 52, "offers continue at the idle rate");
    for (n, pair) in sent.windows(2).enumerate() {
        let allowed = if n < 49 { 100..=200 } else { 100..=5_000 };
        within(
            allowed,
            pair[1].0 - pair[0].0,
            &format!("after offer {}", n + 1),
        );
    }
    assert!(s.exit().is_none(), "waits for as long as the port is there");
}

#[test]
fn a_partner_that_answers_late_gets_a_contract() {
    // §9.2.3.7: also from PE_SRC_Disabled, after nCapsCount offers.
    for missed in [3, 53] {
        let port = Port::default();
        port.sink_absent.set(true);
        let mut s = Session::new(port, config());
        for _ in 0..missed {
            s.until(5_001, sends(CAPS));
        }
        s.sink_absent.set(false);
        s.take_log();
        s.until(5_001, sends(CAPS));
        request(&mut s, fixed(1, 3_000));
        let id = (missed % 8) as u8;
        assert_eq!(
            s.take_tx(),
            [
                caps(REV3, id, &[FIVE]),
                control(ACCEPT, (id + 1) % 8),
                control(PS_RDY, (id + 2) % 8)
            ],
            "after {missed} missed offers"
        );
    }
}

#[test]
fn every_offer_reads_the_present_capabilities() {
    // §9.2.3.3: the policy is asked on every entry to Send_Capabilities.
    let port = port(FIXED);
    port.sink_absent.set(true);
    let mut s = attach(port, managed());
    s.offer.set(offer(&[FIVE]));
    s.take_log();
    s.until(200, sends(CAPS));
    assert_eq!(s.take_tx(), [caps(REV3, 1, &[FIVE])]);
}

#[test]
fn vendor_messages_are_ignored_until_the_first_ps_rdy() {
    // §8.3: also while the supply moves, although other traffic resets there.
    let port = Port::default();
    port.sink_absent.set(true);
    port.move_ms.set(100);
    let mut s = attach(port, config());
    vendor_messages(&s);
    s.advance(20);
    s.sink_absent.set(false);
    s.until(200, sends(CAPS));
    vendor_messages(&s);
    s.advance(10);
    s.data(REQUEST, &[fixed(1, 3_000)]);
    s.until(15, sends(ACCEPT));
    vendor_messages(&s);
    s.until(150, |op| matches!(op, Op::Move(_)));
    s.advance(5);
    vendor_messages(&s);
    s.until(300, is_contract);
    assert_eq!(
        s.take_tx(),
        [
            caps(REV3, 0, &[FIVE]),
            caps(REV3, 1, &[FIVE]),
            control(ACCEPT, 2),
            control(PS_RDY, 3)
        ],
        "vendor messages must not be answered"
    );
    // §8.4: from now on an unknown VID is reported.
    s.data(0x0f, &[UNSTRUCTURED_VDM]);
    s.until(15, sends(NOT_SUPPORTED));
}

#[test]
fn a_vendor_message_does_not_extend_the_wait_for_a_request() {
    // §§7.31.2, 8.3: ignored traffic is not a response.
    let mut s = attach(Port::default(), config());
    let offered = now();
    s.advance(20);
    s.data(0x0f, &[DISCOVER_IDENTITY]);
    let reset = s.until(60, |op| *op == Op::HardReset);
    within(27..=50, reset - offered, "tSenderResponse");
}

#[test]
fn a_missing_request_is_a_hard_reset_after_27_to_50_ms() {
    // §9.2.3.3, whichever way the offer came about.
    let causes: [fn() -> Session; 3] = [
        || attach(Port::default(), config()),
        || {
            let mut s = contract(Port::default(), config(), fixed(1, 3_000));
            s.command(Command::UpdateOffer);
            s.until(50, sends(CAPS));
            s
        },
        || {
            let mut s = contract(Port::default(), config(), fixed(1, 3_000));
            s.control(GET_SOURCE_CAP);
            s.until(15, sends(CAPS));
            s
        },
    ];
    for (n, cause) in causes.iter().enumerate() {
        let mut s = cause();
        let offered = now();
        let reset = s.until(60, |op| *op == Op::HardReset);
        within(
            27..=50,
            reset - offered,
            &format!("tSenderResponse, case {n}"),
        );
        assert!(
            s.take_events().contains(&Event::HardReset),
            "policy is told"
        );
    }
}

#[test]
fn a_request_just_before_the_limit_is_accepted() {
    // Table 7.10: tSenderResponse is never shorter than 27 ms.
    let mut s = attach(Port::default(), config());
    s.advance(26);
    s.data(REQUEST, &[fixed(1, 3_000)]);
    s.until(15, sends(ACCEPT));
    assert_eq!(count(&s.take_log(), |op| *op == Op::HardReset), 0);
}

#[test]
fn a_negotiation_runs_in_the_specified_order() {
    // §§4.5.1.1, 9.2.3.4, 9.2.3.5.
    let port = port(FIXED);
    port.move_ms.set(40);
    let mut s = attach(port, guaranteed());
    s.take_log();
    let asked = now();
    s.data(REQUEST, &[fixed(2, 2_000)]);
    s.until(400, is_contract);
    s.advance(1);
    let log = s.take_log();
    let accepted = at(&log, sends(ACCEPT), "Accept");
    let moved = at(&log, |op| matches!(op, Op::Move(_)), "supply change");
    let settled = at(&log, |op| *op == Op::Settled, "settled supply");
    let ready = at(&log, sends(PS_RDY), "PS_RDY");
    within(0..=15, accepted - asked, "tReceiverResponse");
    assert!(moved - accepted >= 25, "tSrcTransition");
    assert!(ready >= settled, "PS_RDY before the supply settled");
    within(0..=325, ready - accepted, "tSrcTransReq");

    let ops = visible(log);
    let [
        Op::Tx(Sop::Sop, accept),
        Op::Event(Event::Transition(announced)),
        Op::Move(applied),
        Op::Settled,
        Op::Tx(Sop::Sop, ps_rdy),
        Op::Event(Event::Contract(active)),
    ] = &ops[..]
    else {
        panic!("expected Accept, Transition, supply, PS_RDY, Contract: {ops:#?}");
    };
    assert_eq!(accept[..], [0xa3, 0x03], "Accept, MessageID 1");
    assert_eq!(ps_rdy[..], [0xa6, 0x05], "PS_RDY, MessageID 2");
    assert!(announced == applied && applied == active, "one Request");
    assert_eq!(active.pdo().raw(), NINE);
    assert_eq!(active.rdo().0, fixed(2, 2_000));
    assert_eq!((active.voltage(), active.current()), (Mv(9_000), Ma(2_000)));
}

#[test]
fn the_sink_gets_time_to_reduce_its_load_and_ps_rdy_stays_in_time() {
    // §§4.5.1.1, 4.5.1.3: wait tSrcTransition before raising the voltage and
    // whenever the current drops. Table 4.7: the supply then has 285 ms.
    for (from, to, must_wait) in [
        (fixed(1, 3_000), fixed(2, 3_000), true),
        (fixed(2, 1_000), fixed(3, 3_000), true),
        (fixed(2, 3_000), fixed(2, 1_000), true),
        (fixed(3, 3_000), fixed(1, 1_000), true),
        (fixed(3, 2_000), fixed(1, 3_000), false),
        (fixed(2, 1_000), fixed(2, 3_000), false),
    ] {
        let mut s = contract(port(FIXED), guaranteed(), from);
        s.move_ms.set(280);
        s.data(REQUEST, &[to]);
        s.until(400, |op| is_contract(op) || *op == Op::HardReset);
        let log = s.take_log();
        let what = format!("{from:#x} to {to:#x}");
        let accepted = at(&log, sends(ACCEPT), "Accept");
        let moved = at(&log, |op| matches!(op, Op::Move(_)), "supply change");
        if must_wait {
            assert!(moved - accepted >= 25, "tSrcTransition skipped, {what}");
        }
        let ready = at(&log, sends(PS_RDY), "PS_RDY");
        within(
            280..=325,
            ready - accepted,
            &format!("tSrcTransReq, {what}"),
        );
    }
}

#[test]
fn a_supply_that_never_settles_ends_in_a_hard_reset() {
    // Table 4.7: 285 ms are allowed and PS_RDY is due after 325 ms.
    // §7.31.10.4 gives 15 ms more for the signaling.
    let port = port(FIXED);
    port.move_ms.set(60_000);
    let mut s = attach(port, guaranteed());
    s.data(REQUEST, &[fixed(2, 3_000)]);
    let accepted = s.until(15, sends(ACCEPT));
    let reset = s.until(1_000, |op| *op == Op::HardReset);
    within(285..=340, reset - accepted, "late PS_RDY");
    let off = s.until(50, |op| *op == Op::VbusOff);
    within(25..=35, off - reset, "tPSHardReset");
    let log = s.take_log();
    assert_eq!(count(&log, sends(PS_RDY)), 0, "PS_RDY without power");
    assert_eq!(count(&log, is_contract), 0, "contract without power");
}

#[test]
fn any_message_before_ps_rdy_is_a_hard_reset() {
    // Table 7.1, note 3: PE_SRC_Transition_Supply is "power transitioning".
    let messages: [fn(&Port); 4] = [
        |p| p.control(GET_SOURCE_CAP),
        |p| p.data(REQUEST, &[fixed(1, 1_000)]),
        |p| p.control(NOT_SUPPORTED),
        |p| p.control(RESERVED),
    ];
    // 5 ms after Accept the sink still sheds load, after 40 ms VBUS moves.
    for delay in [5, 40] {
        for (n, message) in messages.iter().enumerate() {
            let port = port(FIXED);
            port.move_ms.set(100);
            let mut s = attach(port, guaranteed());
            s.data(REQUEST, &[fixed(2, 3_000)]);
            s.until(15, sends(ACCEPT));
            s.advance(delay);
            message(&s);
            s.until(15, |op| *op == Op::HardReset);
            s.advance(200);
            let log = s.take_log();
            assert_eq!(
                (count(&log, sends(PS_RDY)), count(&log, is_contract)),
                (0, 0),
                "message {n} at {delay} ms must end the negotiation"
            );
        }
    }
}

#[test]
fn a_retried_request_does_not_disturb_the_transition() {
    // §7.32.1.2: the same MessageID is a retry, not a new message.
    let port = port(FIXED);
    port.move_ms.set(100);
    let mut s = attach(port, guaranteed());
    s.data(REQUEST, &[fixed(2, 3_000)]);
    s.until(15, sends(ACCEPT));
    let mut retry = header(REQUEST, REV3, 0, 1, false);
    retry.extend(fixed(2, 3_000).to_le_bytes());
    s.raw(Sop::Sop, &retry);
    s.advance(50);
    s.raw(Sop::Sop, &retry);
    s.until(200, is_contract);
    let log = s.take_log();
    assert_eq!(count(&log, sends(ACCEPT)), 1);
    assert_eq!(count(&log, |op| *op == Op::HardReset), 0);
}

#[test]
fn a_soft_reset_before_ps_rdy_abandons_the_transition() {
    // Table 7.1 asks for a Hard Reset, §9.2.5.1.2 for Accept "from any State".
    // Either way this negotiation must not finish.
    let port = port(FIXED);
    port.move_ms.set(100);
    let mut s = attach(port, guaranteed());
    s.data(REQUEST, &[fixed(2, 3_000)]);
    s.until(15, sends(ACCEPT));
    s.advance(40);
    soft_reset(&s);
    s.until(15, |op| {
        *op == Op::HardReset || *op == Op::Tx(Sop::Sop, vec![0xa3, 0x01])
    });
    s.advance(200);
    let log = s.take_log();
    assert_eq!(count(&log, sends(PS_RDY)), 0, "PS_RDY after a reset");
    assert_eq!(count(&log, is_contract), 0, "contract after a reset");
}

#[test]
fn a_lost_accept_or_ps_rdy_never_yields_a_contract() {
    // §§7.1.1, 9.2.3.5. An unanswered Soft_Reset may come first: tSoftReset
    // and tHardReset add up to 20 ms.
    for lost in [ACCEPT, PS_RDY] {
        let mut s = attach(port(FIXED), guaranteed());
        s.data(REQUEST, &[fixed(2, 3_000)]);
        if lost == PS_RDY {
            s.until(15, sends(ACCEPT));
        }
        s.sink_absent.set(true);
        let reset = s.until(400, |op| *op == Op::HardReset);
        let log = s.take_log();
        within(0..=20, reset - at(&log, sends(lost), "reply"), "recovery");
        assert_eq!(count(&log, is_contract), 0, "no GoodCRC to {lost:#x}");
        assert_eq!(
            count(&log, |op| matches!(op, Op::Move(_))),
            usize::from(lost == PS_RDY),
            "without Accept the sink does not expect VBUS to change"
        );
    }
}

#[test]
fn a_refusal_without_a_contract_waits_for_a_new_offer() {
    // §§7.9.2.2, 9.2.3.13: Wait needs a contract. Repeating the same offer by
    // itself could go on forever (Figure 9.17, note 9).
    for decision in [Decision::Reject, Decision::Wait] {
        let mut s = attach(Port::default(), config());
        s.decision.set(decision);
        s.take_log();
        s.data(REQUEST, &[fixed(1, 3_000)]);
        s.until(15, sends(REJECT));
        s.advance(20_000);
        let ops = visible(s.take_log());
        let [
            Op::Tx(Sop::Sop, reject),
            Op::Event(Event::Refused(refused, _)),
        ] = &ops[..]
        else {
            panic!("{decision:?}: expected one Reject and then silence: {ops:#?}");
        };
        assert_eq!(reject[..], [0xa4, 0x03], "Reject, MessageID 1");
        assert_eq!(refused.rdo().0, fixed(1, 3_000));

        // Nothing else is possible now.
        let (to, kind) = (ModeTarget::Partner, PayloadKind::Vendor);
        s.command(Command::SendPayload(to, kind));
        s.advance(5);
        let refusal = [Event::InvalidCommand, Event::PayloadFailed(to, kind)];
        assert_eq!(visible(s.take_log()), refusal.map(Op::Event));

        s.decision.set(Decision::Accept);
        s.command(Command::UpdateOffer);
        s.until(100, sends(CAPS));
        request(&mut s, fixed(1, 3_000));
        let log = s.take_log();
        assert_eq!(
            frames(&log),
            [
                caps(REV3, 2, &[FIVE]),
                control(ACCEPT, 3),
                control(PS_RDY, 4)
            ]
        );
        assert_eq!(
            count(&log, |op| *op == Op::Rp(Rp::SinkTxNg)),
            0,
            "Rp still tells the Type-C Current (§5.2.2)"
        );
    }
}

#[test]
fn a_refusal_keeps_a_valid_contract() {
    // §9.2.3.8: back to Ready. The supply and Rp stay as they are.
    for (decision, sent) in [(Decision::Reject, 0xa4), (Decision::Wait, 0xac)] {
        let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
        s.decision.set(decision);
        s.data(REQUEST, &[fixed(1, 1_000)]);
        s.advance(15);
        s.advance(1_000);
        let ops = visible(s.take_log());
        let [
            Op::Tx(Sop::Sop, reply),
            Op::Event(Event::Refused(refused, reason)),
        ] = &ops[..]
        else {
            panic!("expected only {decision:?} and its event: {ops:#?}");
        };
        assert_eq!(reply[..], [sent, 0x07], "{decision:?}, MessageID 3");
        assert_eq!((refused.rdo().0, *reason), (fixed(1, 1_000), decision));
        s.decision.set(Decision::Accept);
        request(&mut s, fixed(1, 1_000));
    }
}

/// Unadvertised positions and too much current for `FIXED` (§7.9.2).
const UNFIT: [u32; 5] = [
    fixed(0, 1_000),
    fixed(4, 1_000),
    fixed(7, 1_000),
    fixed(1, 3_010),
    fixed(2, 3_010),
];

#[test]
fn unfit_requests_without_a_contract_are_rejected() {
    // §9.2.3.8: the source then waits for a new offer from its policy.
    for rdo in UNFIT {
        let mut s = attach(port(FIXED), guaranteed());
        s.take_log();
        s.data(REQUEST, &[rdo]);
        s.until(15, sends(REJECT));
        s.advance(500);
        let log = s.take_log();
        assert_eq!(frames(&log), [[0xa4, 0x03]], "{rdo:#x}");
        assert_eq!(count(&log, |op| *op == Op::HardReset), 0, "{rdo:#x}");
    }
}

#[test]
fn unfit_requests_leave_the_contract_alone() {
    // §9.2.3.8: back to Ready, where the next Request is served.
    for rdo in UNFIT {
        let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
        s.data(REQUEST, &[rdo]);
        s.until(15, sends(REJECT));
        s.advance(500);
        let mut ops = visible(s.take_log());
        ops.retain(|op| !matches!(op, Op::Event(_)));
        assert_eq!(
            ops,
            [Op::Tx(Sop::Sop, vec![0xa4, 0x07])],
            "{rdo:#x} must only be rejected"
        );
        request(&mut s, fixed(1, 1_000));
    }
}

#[test]
fn an_epr_position_in_a_request_is_a_hard_reset() {
    // §6.4.2.1.5: any value above 0111b, defined or not.
    for position in [8, 11, 15] {
        for established in [false, true] {
            let mut s = if established {
                contract(port(FIXED), guaranteed(), fixed(2, 3_000))
            } else {
                attach(port(FIXED), guaranteed())
            };
            s.take_log();
            s.data(REQUEST, &[fixed(position, 1_000)]);
            s.until(15, |op| *op == Op::HardReset);
            let sent = frames(&s.take_log());
            assert!(sent.is_empty(), "position {position} was answered");
        }
    }
}

#[test]
fn deprecated_and_reserved_request_bits_are_ignored() {
    // Table 6.19: GiveBack, B21…20 and the Maximum Operating Current.
    let rdo = fixed(2, 2_000) | 1 << 27 | 0b11 << 20 | 0x3ff;
    let mut s = attach(port(FIXED), guaranteed());
    s.data(REQUEST, &[rdo]);
    s.until(
        400,
        |op| matches!(op, Op::Event(Event::Contract(r)) if r.current() == Ma(2_000)),
    );
}

#[test]
fn anything_but_a_request_after_an_offer_is_a_soft_reset() {
    // Table 7.1, "During AMS (power not transitioning)": even for messages
    // that would be unsupported in Ready.
    let messages: [fn(&Port); 5] = [
        |p| p.control(GET_SOURCE_CAP),
        |p| p.control(ACCEPT),
        |p| p.control(PS_RDY),
        |p| p.control(RESERVED),
        |p| p.data(0x04, &[FIVE]),
    ];
    for (n, message) in messages.iter().enumerate() {
        let mut s = attach(Port::default(), config());
        s.take_log();
        message(&s);
        s.until(15, sends(SOFT_RESET));
        accept_soft_reset(&s);
        s.until(250, sends(CAPS));
        request(&mut s, fixed(1, 3_000));
        let log = s.take_log();
        assert_eq!(
            frames(&log),
            [
                vec![0xad, 0x01],
                caps(REV3, 1, &[FIVE]),
                control(ACCEPT, 2),
                control(PS_RDY, 3)
            ],
            "message {n}"
        );
        assert_eq!(count(&log, |op| *op == Op::Event(Event::SoftReset)), 1);
    }
}

#[test]
fn a_contract_the_new_offer_drops_ends_unless_it_is_replaced() {
    // §9.2.3.8: Reject, never Wait, and then a Hard Reset.
    let reduced = [FIVE, 180 << 10 | 222, 300 << 10 | 133]; // 20 W
    let cases: [(&[u32], u32, Decision); 4] = [
        (&[FIVE], fixed(2, 1_000), Decision::Accept),
        (&[FIVE], fixed(1, 1_000), Decision::Reject),
        (&[FIVE], fixed(1, 1_000), Decision::Wait),
        // 9 V is still there, but no longer with 3 A.
        (&reduced, fixed(2, 3_000), Decision::Accept),
    ];
    for (words, rdo, decision) in cases {
        let mut s = contract(port(FIXED), managed(), fixed(2, 3_000));
        s.offer.set(offer(words));
        s.decision.set(decision);
        s.command(Command::UpdateOffer);
        s.until(100, sends(CAPS));
        s.data(REQUEST, &[rdo]);
        s.until(30, |op| *op == Op::HardReset);
        assert_eq!(
            s.take_tx(),
            [caps(REV3, 3, words), control(REJECT, 4)],
            "{rdo:#x}, {decision:?}"
        );
    }
    // Replaced in time: no reset.
    let mut s = contract(port(FIXED), managed(), fixed(2, 3_000));
    s.offer.set(offer(&[FIVE]));
    s.command(Command::UpdateOffer);
    s.until(100, sends(CAPS));
    request(&mut s, fixed(1, 3_000));
    assert_eq!(count(&s.take_log(), |op| *op == Op::HardReset), 0);
}

#[test]
fn a_contract_the_new_offer_still_includes_survives_a_reject() {
    // §9.2.3.8: 9 V at 2 A fits into 9 V at 2.22 A.
    let reduced = [FIVE, 180 << 10 | 222, 300 << 10 | 133];
    let mut s = contract(port(FIXED), managed(), fixed(2, 2_000));
    s.offer.set(offer(&reduced));
    s.command(Command::UpdateOffer);
    s.until(100, sends(CAPS));
    s.data(REQUEST, &[fixed(2, 3_000)]);
    s.until(15, sends(REJECT));
    s.advance(1_000);
    let log = s.take_log();
    assert_eq!(count(&log, |op| *op == Op::HardReset), 0);
    assert_eq!(count(&log, |op| *op == Op::VbusOff), 0);
    request(&mut s, fixed(2, 2_000));
}

#[test]
fn a_fixed_contract_needs_no_further_traffic() {
    // §9.2.3.6: Ready has no timer without PPS or EPR, and nothing to offer.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.advance(30_000);
    let ops = visible(s.take_log());
    assert!(ops.is_empty(), "expected silence: {ops:#?}");
}

/// Sink_Capabilities_Extended with the given Sink Modes (Table 6.70).
fn sink_modes(s: &Port, modes: u8) {
    let mut block = [0; 24];
    block[0] = 0xff; // no VID
    block[1] = 0xff;
    block[10] = 1; // SKEDB 1.0
    block[17] = modes;
    block[18..21].copy_from_slice(&[5, 27, 45]);
    s.chunk(0x0f, 0, 24, &block);
}

/// A 9 V contract from an offer that holds back AVS and PPS, up to the
/// source's question whether the sink can use them.
fn deferring() -> Session {
    let mut s = attach(port(FULL), guaranteed());
    assert_eq!(
        s.take_tx(),
        [caps(REV3, 0, FIXED)],
        "the first offer leaves out SPR AVS and PPS (§§3.2.4, 3.2.5.2)"
    );
    request(&mut s, fixed(2, 3_000));
    s.until(1_000, sends(GET_SINK_CAP_EXTENDED));
    s
}

/// A contract for 9 V / 3 A PPS at position 5 of `FULL`.
fn programmable() -> Session {
    let mut s = deferring();
    sink_modes(&s, 0b10_0001);
    s.until(1_000, sends(CAPS));
    request(&mut s, pps(5, 9_000, 3_000));
    s.advance(1);
    s.take_log();
    s
}

#[test]
fn deferred_supplies_follow_the_modes_of_the_sink() {
    // §3.2.4 item 3 and §3.2.5.2 item 3; order from §6.4.1.1.
    for (modes, expected) in [
        (0b00_0001, &[FIVE, NINE, FIFTEEN, PPS_9, PPS_15][..]),
        (0b10_0000, &[FIVE, NINE, FIFTEEN, AVS][..]),
        (0b10_0001, FULL),
    ] {
        let mut s = deferring();
        assert_eq!(
            frames(&s.take_log()).last().unwrap()[..],
            [0xb6, 0x07],
            "Get_Sink_Cap_Extended, MessageID 3"
        );
        sink_modes(&s, modes);
        s.until(1_000, sends(CAPS));
        assert_eq!(
            s.take_tx(),
            [caps(REV3, 4, expected)],
            "Sink Modes {modes:#b}"
        );
    }
    // Neither: the offer would not change.
    let mut s = deferring();
    s.take_log();
    sink_modes(&s, 0b00_0010);
    s.advance(3_000);
    assert!(s.take_tx().is_empty(), "nothing new to offer");
}

#[test]
fn a_sink_that_cannot_tell_its_modes_still_gets_pps() {
    // §3.2.5.2 item 3b. AVS stays out: a sink that can use it has to say so
    // (§3.2.4 item 3b).
    let mut s = deferring();
    s.take_log();
    s.control(NOT_SUPPORTED);
    s.until(1_000, sends(CAPS));
    let sent = &s.take_tx()[0];
    let words: Vec<_> = sent[2..]
        .as_chunks::<4>()
        .0
        .iter()
        .map(|w| u32::from_le_bytes(*w))
        .collect();
    assert_eq!(words, [FIVE, NINE, FIFTEEN, PPS_9, PPS_15]);
}

#[test]
fn an_unanswered_question_does_not_disturb_the_contract() {
    // §9.2.9.3.1: SenderResponseTimer returns to Ready without any reset.
    let mut s = deferring();
    s.take_log();
    s.advance(65);
    let log = s.take_log();
    assert_eq!(count(&log, |op| *op == Op::HardReset), 0);
    assert_eq!(count(&log, sends(SOFT_RESET)), 0);
    request(&mut s, fixed(1, 3_000));
}

#[test]
fn pps_requests_must_fit_the_range_and_the_current_limits() {
    // Table 6.21, and §4.1.3.2.2 for the 1 A floor of iPpsCLMin.
    for (rdo, fits) in [
        (pps(5, 5_000, 3_000), true),
        (pps(5, 11_000, 3_000), true),
        (pps(6, 16_000, 3_000), true),
        (pps(5, 9_000, 1_000), true),
        (pps(5, 4_980, 3_000), false),
        (pps(5, 11_020, 3_000), false),
        (pps(6, 16_020, 3_000), false),
        (pps(5, 9_000, 3_050), false),
        (pps(5, 9_000, 950), false),
    ] {
        let mut s = programmable();
        s.data(REQUEST, &[rdo]);
        s.until(15, |op| matches!(kind(op), Some(ACCEPT | REJECT)));
        assert_eq!(
            frame_kind(&s.take_tx()[0]),
            if fits { ACCEPT } else { REJECT },
            "PPS Request {rdo:#x}"
        );
    }
}

#[test]
fn pps_steps_start_at_once_and_finish_in_their_own_time() {
    // Table 4.7: 25 ms up to 500 mV, 275 ms above, 250 ms for a new current
    // limit, all without tSrcTransition (§4.5.2). Contract: 9 V, 3 A.
    for (rdo, supply_ms, limit) in [
        (pps(5, 9_500, 3_000), 20, 25),
        (pps(5, 8_500, 3_000), 20, 25),
        (pps(5, 9_520, 3_000), 260, 275),
        (pps(5, 5_000, 3_000), 260, 275),
        (pps(5, 9_000, 2_000), 240, 250),
        (pps(5, 9_000, 1_000), 240, 250),
    ] {
        let mut s = programmable();
        s.move_ms.set(supply_ms);
        s.data(REQUEST, &[rdo]);
        let accepted = s.until(15, sends(ACCEPT));
        s.until(400, |op| kind(op) == Some(PS_RDY) || *op == Op::HardReset);
        let log = s.take_log();
        assert_eq!(
            count(&log, |op| *op == Op::HardReset),
            0,
            "{rdo:#x}: {supply_ms} ms is within {limit} ms"
        );
        within(
            supply_ms..=limit,
            at(&log, sends(PS_RDY), "PS_RDY") - accepted,
            &format!("PPS transition to {rdo:#x}"),
        );
    }
}

#[test]
fn a_late_pps_step_is_a_hard_reset() {
    // Table 4.7 limits, plus tProtErrHardReset. A large step may use the time
    // of other SPR transitions.
    for (rdo, allowed) in [
        (pps(5, 9_500, 3_000), 25..=40),
        (pps(5, 5_000, 3_000), 275..=340),
    ] {
        let mut s = programmable();
        s.move_ms.set(60_000);
        s.data(REQUEST, &[rdo]);
        let accepted = s.until(15, sends(ACCEPT));
        let reset = s.until(1_000, |op| *op == Op::HardReset);
        within(allowed, reset - accepted, &format!("late {rdo:#x}"));
        assert_eq!(count(&s.take_log(), sends(PS_RDY)), 0);
    }
}

#[test]
fn a_silent_pps_sink_is_reset_after_12_to_15_s() {
    // §7.31.16.2.
    let mut s = programmable();
    let ready = now();
    let reset = s.until(16_000, |op| *op == Op::HardReset);
    within(PPS_TIMEOUT, reset - ready, "tPPSTimeout");
}

#[test]
fn every_return_to_ready_restarts_the_pps_timer() {
    // §9.2.3.6: the timer runs from each entry to Ready, not only from Requests.
    let traffic: [fn(&mut Session); 4] = [
        |s| request(s, pps(5, 9_000, 3_000)),
        |s| {
            s.control(GET_REVISION);
            s.until(15, sends(REVISION));
        },
        |s| {
            s.control(RESERVED);
            s.until(15, sends(NOT_SUPPORTED));
        },
        |s| {
            s.command(Command::Query(Query::SinkCapabilities));
            s.until(50, sends(GET_SINK_CAP));
            s.data(0x04, &[FIVE]);
            s.advance(1);
        },
    ];
    for (n, exchange) in traffic.iter().enumerate() {
        let mut s = programmable();
        s.advance(11_000);
        exchange(&mut s);
        let resumed = now();
        let reset = s.until(16_000, |op| *op == Op::HardReset);
        within(
            PPS_TIMEOUT,
            reset - resumed,
            &format!("tPPSTimeout after exchange {n}"),
        );
    }
}

#[test]
fn a_retry_does_not_count_as_pps_traffic() {
    // §7.32.1.2: a duplicate never reaches the policy engine.
    let mut s = programmable();
    let ready = now();
    s.advance(11_000);
    let mut retry = header(REQUEST, REV3, 2, 1, false);
    retry.extend(pps(5, 9_000, 3_000).to_le_bytes());
    s.raw(Sop::Sop, &retry);
    let reset = s.until(5_000, |op| *op == Op::HardReset);
    within(PPS_TIMEOUT, reset - ready, "tPPSTimeout");
    assert!(s.take_tx().is_empty(), "the retry was answered");
}

#[test]
fn leaving_pps_stops_its_timer() {
    // §9.2.3.6: only a PPS contract runs SourcePPSCommTimer.
    let mut s = programmable();
    request(&mut s, fixed(2, 3_000));
    s.take_log();
    s.advance(20_000);
    let ops = visible(s.take_log());
    assert!(ops.is_empty(), "expected silence: {ops:#?}");
}

#[test]
fn a_mismatch_gets_one_larger_offer_within_2_s() {
    // §7.9.2.1: tCapabilitiesMismatchResponse, and no loop after that.
    let port = Port::default();
    port.offer.set(offer(&[FIVE]).with_present_pdp(Mw(45_000)));
    let mut s = attach(port, managed());
    s.offer.set(offer(FIXED));
    s.data(REQUEST, &[fixed(1, 3_000) | MISMATCH]);
    let ready = s.until(400, sends(PS_RDY));
    let again = s.until(2_100, sends(CAPS));
    within(16..=2_000, again - ready, "tCapabilitiesMismatchResponse");
    let log = s.take_log();
    assert!(
        log.iter()
            .any(|(_, op)| matches!(op, Op::Event(Event::Contract(r)) if r.capability_mismatch())),
        "policy learns that the sink wants more"
    );
    assert_eq!(frames(&log).last(), Some(&caps(REV3, 3, FIXED)));
    request(&mut s, fixed(3, 3_000) | MISMATCH);
    s.take_log();
    s.advance(5_000);
    assert!(
        s.take_tx().is_empty(),
        "the present PDP did not change, so a second offer could loop"
    );
}

#[test]
fn a_mismatch_with_everything_on_offer_changes_nothing() {
    // §7.9.2.1 binds only sources that report less than they could supply.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000) | MISMATCH);
    s.advance(5_000);
    assert!(s.take_tx().is_empty(), "the same offer again is no help");
}

#[test]
fn rp_shows_the_type_c_current_until_the_first_contract() {
    // §5.2.2 item 1.
    let mut s = attach(Port::default(), config());
    request(&mut s, fixed(1, 3_000));
    s.advance(1);
    let log = s.take_log();
    let ready = log
        .iter()
        .position(|(_, op)| kind(op) == Some(PS_RDY))
        .unwrap();
    let rp = |log: &Log| {
        let mut values: Vec<_> = log
            .iter()
            .filter_map(|(_, op)| match op {
                Op::Rp(rp) => Some(*rp),
                _ => None,
            })
            .collect();
        values.dedup();
        values
    };
    assert_eq!(rp(&log[..ready]), [Rp::TypeC], "before PS_RDY");
    assert_eq!(rp(&log[ready..]), [Rp::SinkTxOk], "in Ready");
}

#[test]
fn a_source_ams_waits_16_to_20_ms_after_sink_tx_ng() {
    // §§7.2, 7.31.13.1.
    for (command, first) in [
        (Command::UpdateOffer, caps(REV3, 3, &[FIVE])),
        (
            Command::Query(Query::SinkCapabilities),
            control(GET_SINK_CAP, 3),
        ),
    ] {
        let mut s = contract(Port::default(), config(), fixed(1, 3_000));
        s.command(command);
        s.until(100, |op| matches!(op, Op::Tx(..)));
        let log = s.take_log();
        let [
            (claimed, Op::Rp(Rp::SinkTxNg)),
            (sent, Op::Tx(Sop::Sop, frame)),
        ] = &log[..]
        else {
            panic!("{command:?}: expected SinkTxNg, then one frame: {log:#?}");
        };
        within(16..=20, sent - claimed, "tSinkTx");
        assert_eq!(*frame, first);

        // The bus is released only at the end of the AMS (§9.1.2.2.2.1).
        if command == Command::UpdateOffer {
            s.data(REQUEST, &[fixed(1, 3_000)]);
            s.until(400, is_contract);
        } else {
            s.data(0x04, &[FIVE]);
        }
        s.advance(1);
        let log = s.take_log();
        let released = log
            .iter()
            .position(|(_, op)| *op == Op::Rp(Rp::SinkTxOk))
            .expect("SinkTxOk in Ready");
        assert_eq!(
            count(&log[released..], |op| matches!(op, Op::Tx(..))),
            0,
            "{command:?}: SinkTxOk before the AMS ended"
        );
        assert_eq!(count(&log, |op| *op == Op::Rp(Rp::SinkTxNg)), 0);
    }
}

#[test]
fn answers_to_the_sink_leave_rp_alone() {
    // §7.2: SinkTxNg is for an AMS the source starts. 16 ms would also break
    // tReceiverResponse.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    for ask in [GET_SOURCE_CAP, GET_REVISION, RESERVED] {
        s.control(ask);
        s.until(15, |op| matches!(op, Op::Tx(..)));
        if ask == GET_SOURCE_CAP {
            request(&mut s, fixed(1, 1_000));
        }
        s.advance(1);
    }
    let log = s.take_log();
    assert_eq!(
        count(&log, |op| matches!(
            op,
            Op::Rp(Rp::SinkTxNg) | Op::Rp(Rp::TypeC)
        )),
        0,
        "{log:#?}"
    );
}

/// A displaced offer is either sent later or reported as interrupted.
fn update_is_not_forgotten(s: &mut Session, log: &Log) {
    let reported = |op: &Op| *op == Op::Event(Event::Interrupted);
    if count(log, reported) == 0 {
        s.until(1_000, |op| kind(op) == Some(CAPS) || reported(op));
    }
}

#[test]
fn a_request_during_the_sink_tx_wait_is_served_first() {
    // §7.2: until tSinkDelay the sink may still start an AMS.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.command(Command::UpdateOffer);
    s.until(50, |op| *op == Op::Rp(Rp::SinkTxNg));
    s.advance(4);
    s.data(REQUEST, &[fixed(1, 1_000)]);
    s.until(15, sends(ACCEPT));
    s.until(400, sends(PS_RDY));
    let log = s.take_log();
    assert_eq!(frames(&log).len(), 2, "only Accept and PS_RDY");
    update_is_not_forgotten(&mut s, &log);
}

#[test]
fn a_message_that_displaces_an_offer_is_handled_in_ready() {
    // §§7.3, 9.2.5.1.1: no Soft Reset if the first message of the AMS was not
    // sent. Discarding consumes its MessageID (§9.1.2.2.1).
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.command(Command::UpdateOffer);
    s.tx_error.set(Some(TxError::Discarded));
    s.until(100, sends(CAPS));
    s.control(GET_REVISION);
    s.until(15, |op| matches!(op, Op::Tx(..)));
    let log = s.take_log();
    let [_, reply] = &frames(&log)[..] else {
        panic!("expected the lost offer and one answer: {log:#?}");
    };
    assert_eq!(frame_kind(reply), REVISION, "Get_Revision is answered");
    assert_eq!(message_id(reply), 4, "ID 3 went to the discarded offer");
    update_is_not_forgotten(&mut s, &log);
}

#[test]
fn a_message_that_displaces_the_first_offer_does_not_stop_the_start_up() {
    // §9.2.5.1.1 asks for a Soft_Reset without a contract, or for another
    // offer if the partner does not count as connected yet.
    let port = Port::default();
    port.tx_error.set(Some(TxError::Discarded));
    let mut s = attach(port, config());
    let mut log = s.take_log();
    if count(&log, sends(SOFT_RESET)) == 0 {
        s.control(GET_SOURCE_CAP);
        s.until(250, |op| matches!(kind(op), Some(CAPS | SOFT_RESET)));
        log = s.take_log();
    }
    assert_eq!(count(&log, |op| *op == Op::HardReset), 0);
    if count(&log, sends(SOFT_RESET)) == 1 {
        accept_soft_reset(&s);
        s.until(250, sends(CAPS));
    }
    request(&mut s, fixed(1, 3_000));
}

#[test]
fn a_received_soft_reset_restarts_the_protocol_but_not_the_supply() {
    // §§7.1.1, 7.7, 7.31.3.3. The sink's last MessageID was 0 as well, so a
    // duplicate filter must not swallow this one (§7.32.1.2).
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    let asked = now();
    soft_reset(&s);
    let offered = s.until(265, sends(CAPS));
    let log = s.take_log();
    let accepted = at(&log, sends(ACCEPT), "Accept");
    within(0..=15, accepted - asked, "tReceiverResponse");
    within(0..=250, offered - accepted, "tFirstSourceCap");
    assert_eq!(
        frames(&log),
        [vec![0xa3, 0x01], vec![0xa1, 0x13, 0x2c, 0x91, 0x01, 0x00]],
        "Accept restarts at MessageID 0"
    );
    assert_eq!(count(&log, |op| *op == Op::Event(Event::SoftReset)), 1);
    assert_eq!(
        count(&log, |op| matches!(op, Op::Move(_) | Op::VbusOff)),
        0,
        "the power supply does not change"
    );
    request(&mut s, fixed(1, 3_000));
    assert_eq!(s.take_tx(), [[0xa3, 0x05], [0xa6, 0x07]]);
}

#[test]
fn a_soft_reset_is_accepted_in_every_state_with_steady_power() {
    // §9.2.5.1.2: "from any State".
    for (state, enter) in PHASES {
        if ["idle", "Accept", "moving"].contains(&state) {
            continue; // no partner, or see the transition tests
        }
        let mut s = enter();
        s.sink_absent.set(false);
        s.take_log();
        soft_reset(&s);
        s.until(265, sends(CAPS));
        assert_eq!(
            s.take_tx(),
            [vec![0xa3, 0x01], caps(REV3, 1, FIXED)],
            "Soft_Reset in state: {state}"
        );
    }
}

#[test]
fn a_contract_outlives_a_soft_reset() {
    // §7.1.1: after a Reject the port is still in Ready, not without contract.
    let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
    soft_reset(&s);
    s.until(265, sends(CAPS));
    s.data(REQUEST, &[fixed(2, 3_010)]);
    s.until(15, sends(REJECT));
    s.advance(200);
    s.data(REQUEST, &[fixed(2, 1_000)]);
    s.until(15, sends(ACCEPT));
    let log = s.take_log();
    assert_eq!(count(&log, |op| *op == Op::HardReset), 0);
    assert_eq!(count(&log, |op| *op == Op::VbusOff), 0);
}

#[test]
fn unexpected_messages_in_ready_are_a_soft_reset_within_15_ms() {
    // Table 7.1 and tProtErrSoftReset, which leaves no time for tSinkTx.
    let messages: [fn(&Port); 5] = [
        |p| p.control(ACCEPT),
        |p| p.control(REJECT),
        |p| p.control(PS_RDY),
        |p| p.control(0x0c), // Wait
        |p| p.data(0x04, &[FIVE]),
    ];
    for (n, message) in messages.iter().enumerate() {
        let mut s = contract(Port::default(), config(), fixed(1, 3_000));
        message(&s);
        s.until(15, sends(SOFT_RESET));
        s.advance(20);
        accept_soft_reset(&s);
        s.until(250, sends(CAPS));
        let log = s.take_log();
        assert_eq!(
            frames(&log),
            [vec![0xad, 0x01], vec![0xa1, 0x13, 0x2c, 0x91, 0x01, 0x00]],
            "message {n}: Soft_Reset with MessageID 0, then a new offer"
        );
        assert!(
            log.iter().any(|(_, op)| *op == Op::Event(Event::SoftReset)),
            "policy is told"
        );
        request(&mut s, fixed(1, 3_000));
    }
}

#[test]
fn an_unanswered_soft_reset_becomes_a_hard_reset() {
    // §9.2.5.1.1: GoodCRC, but no Accept in time.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.control(ACCEPT);
    let sent = s.until(15, sends(SOFT_RESET));
    let reset = s.until(60, |op| *op == Op::HardReset);
    within(27..=50, reset - sent, "tSenderResponse");
}

#[test]
fn a_protocol_error_during_a_soft_reset_is_a_hard_reset() {
    // §7.7.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.control(ACCEPT);
    s.until(15, sends(SOFT_RESET));
    s.control(PS_RDY);
    s.until(15, |op| *op == Op::HardReset);
}

#[test]
fn an_offer_and_a_soft_reset_without_goodcrc_become_a_hard_reset() {
    // §§7.1.1, 7.31.8.1, Table 7.10.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.sink_absent.set(true);
    s.command(Command::UpdateOffer);
    let hard = s.until(70, |op| *op == Op::HardReset);
    let log = s.take_log();
    let lost = at(&log, sends(CAPS), "offer");
    let soft = at(&log, sends(SOFT_RESET), "Soft_Reset");
    within(0..=15, soft - lost, "tSoftReset");
    within(0..=5, hard - soft, "tHardReset");
}

#[test]
fn an_accept_to_soft_reset_without_goodcrc_is_a_hard_reset() {
    // §9.2.5.1.2.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.sink_absent.set(true);
    soft_reset(&s);
    s.until(15, |op| *op == Op::HardReset);
}

#[test]
fn a_retried_message_is_answered_once() {
    // §7.32.1.2.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.raw(Sop::Sop, &[0x98, 0x02]);
    s.raw(Sop::Sop, &[0x98, 0x02]);
    s.advance(10);
    s.raw(Sop::Sop, &[0x98, 0x02]);
    s.advance(100);
    assert_eq!(s.take_tx().len(), 1, "one Revision for one Get_Revision");
}

#[test]
fn malformed_frames_never_change_the_power() {
    // Table 6.3: the length contradicts Number of Data Objects. No rule names
    // an answer, but the port must recover by a Soft Reset.
    let malformed: [&[u8]; 6] = [
        &[],
        &[0x82],
        &[0x82, 0x12],
        &[0x82, 0x12, 0x2c, 0xb1],
        &[0x82, 0x92],
        &[0x98, 0x02, 0, 0, 0, 0],
    ];
    for frame in malformed {
        let mut s = contract(Port::default(), config(), fixed(1, 3_000));
        s.raw(Sop::Sop, frame);
        s.advance(15);
        let log = s.take_log();
        for (_, op) in &log {
            assert!(
                matches!(op, Op::Rp(_) | Op::Event(Event::SoftReset))
                    || matches!(kind(op), Some(SOFT_RESET | NOT_SUPPORTED)),
                "{frame:x?} caused {op:?}"
            );
        }
        if count(&log, sends(SOFT_RESET)) == 1 {
            accept_soft_reset(&s);
        } else {
            soft_reset(&s);
        }
        s.until(265, sends(CAPS));
        request(&mut s, fixed(1, 3_000));
    }
}

#[test]
fn a_second_dfp_is_an_error_but_a_wrong_power_role_is_not() {
    // Table 6.2, B5 and B8.
    for established in [false, true] {
        let mut s = attach(Port::default(), config());
        if established {
            request(&mut s, fixed(1, 3_000));
        }
        s.raw(Sop::Sop, &[0x98 | 1 << 5, 0x0e]);
        s.advance(15);
        assert!(
            matches!(s.exit(), Some(Error::DataRoleConflict)),
            "expected Type-C error recovery, got {:?}",
            s.exit()
        );
    }
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.raw(Sop::Sop, &[0x98, 0x03]);
    s.until(15, sends(REVISION));
}

#[test]
fn unsupported_messages_in_ready_get_not_supported() {
    // Table 7.1, §6.3.16: the contract is not affected.
    let messages = [0x00, 0x02, 0x08, 0x0a, 0x0e, 0x13, 0x19, 0x1f]
        .map(|control| (control, false))
        .into_iter()
        .chain([0x00, 0x08, 0x0d, 0x10, 0x1f].map(|data| (data, true)));
    for (kind, data) in messages {
        let mut s = contract(Port::default(), config(), fixed(1, 3_000));
        if data {
            s.data(kind, &[0]);
        } else {
            s.control(kind);
        }
        s.until(15, sends(NOT_SUPPORTED));
        s.advance(100);
        assert_eq!(
            visible(s.take_log()),
            [Op::Tx(Sop::Sop, vec![0xb0, 0x07])],
            "type {kind:#x}, data message: {data}"
        );
    }
}

#[test]
fn a_data_role_swap_is_rejected() {
    // §7.12.1: the answer is Accept, Wait or Reject, even from a fixed DFP.
    // §7.5 would tolerate Not_Supported.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.control(0x09);
    s.until(15, sends(REJECT));
    s.advance(100);
    assert_eq!(
        visible(s.take_log()),
        [Op::Tx(Sop::Sop, vec![0xa4, 0x07])],
        "expected one Reject and an unchanged contract"
    );
}

#[test]
fn a_ping_is_harmless() {
    // §6.3.5: Not_Supported or nothing.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.control(0x05);
    s.advance(100);
    for op in visible(s.take_log()) {
        assert_eq!(kind(&op), Some(NOT_SUPPORTED), "{op:?}");
    }
}

#[test]
fn a_received_not_supported_is_only_reported() {
    // §9.2.7.1.2.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.control(NOT_SUPPORTED);
    s.advance(100);
    assert_eq!(visible(s.take_log()), [Op::Event(Event::NotSupported)]);
}

#[test]
fn a_long_unsupported_message_is_refused_after_its_chunks_or_40_ms() {
    // §7.31.15.1: a port that does not collect the chunks answers after
    // tChunkingNotSupported. One that does asks for each (§9.1.2.1.2.4).
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    let sent = now();
    s.chunk(0x0a, 0, 30, &[0x55; 26]); // Firmware_Update_Request
    let answered = s.until(60, |op| matches!(op, Op::Tx(..)));
    let first = s.take_tx().remove(0);
    if first[1] & 0x80 == 0 {
        within(40..=50, answered - sent, "tChunkingNotSupported");
        assert_eq!(first, [0xb0, 0x07]);
        return;
    }
    within(0..=15, answered - sent, "tChunkReceiverRequest");
    // Extended, same type, one object: chunked, request, number 1.
    assert_eq!(first, [0xaa, 0x97, 0x00, 0x8c, 0x00, 0x00]);
    s.chunk(0x0a, 1, 30, &[0x55; 4]);
    s.until(15, |op| *op == Op::Tx(Sop::Sop, vec![0xb0, 0x09]));
}

/// Every phase of an SPR attachment. `FIXED` is on offer in all of them.
const PHASES: [Phase; 10] = [
    ("no GoodCRC yet", || {
        let port = port(FIXED);
        port.sink_absent.set(true);
        let mut s = attach(port, guaranteed());
        s.advance(20);
        s
    }),
    ("idle", || {
        let port = port(FIXED);
        port.sink_absent.set(true);
        let mut s = Session::new(port, guaranteed());
        s.until(10_500, |op| *op == Op::Event(Event::NoPartner));
        s.advance(50);
        s
    }),
    ("offer", || {
        let mut s = attach(port(FIXED), guaranteed());
        s.advance(5);
        s
    }),
    ("Accept", || {
        let mut s = attach(port(FIXED), guaranteed());
        s.data(REQUEST, &[fixed(2, 3_000)]);
        s.until(15, sends(ACCEPT));
        s.advance(5);
        s
    }),
    ("moving", || {
        let port = port(FIXED);
        port.move_ms.set(200);
        let mut s = attach(port, guaranteed());
        s.data(REQUEST, &[fixed(2, 3_000)]);
        s.until(60, |op| matches!(op, Op::Move(_)));
        s.advance(5);
        s
    }),
    ("Ready", || {
        contract(port(FIXED), guaranteed(), fixed(2, 3_000))
    }),
    ("Reject without contract", || {
        let port = port(FIXED);
        port.decision.set(Decision::Reject);
        let mut s = attach(port, guaranteed());
        s.data(REQUEST, &[fixed(2, 3_000)]);
        s.until(15, sends(REJECT));
        s.advance(5);
        s
    }),
    ("tSinkTx", || {
        let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
        s.command(Command::UpdateOffer);
        s.until(50, |op| *op == Op::Rp(Rp::SinkTxNg));
        s.advance(5);
        s
    }),
    ("query", || {
        let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
        s.command(Command::Query(Query::SinkCapabilities));
        s.until(50, sends(GET_SINK_CAP));
        s.advance(5);
        s
    }),
    ("Soft_Reset", || {
        let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
        s.control(ACCEPT);
        s.until(15, sends(SOFT_RESET));
        s.advance(5);
        s
    }),
];

#[test]
fn a_hard_reset_works_from_every_phase_and_in_order() {
    // §§4.4, 7.31.10.2, 9.2.3.9 to 9.2.3.11 and Table 4.7.
    for (phase, enter) in PHASES {
        for received in [false, true] {
            let mut s = enter();
            let what = format!("{phase}, received: {received}");
            s.sink_absent.set(false);
            s.take_log();
            let start = now();
            if received {
                s.hard_reset();
            } else {
                s.command(Command::HardReset);
            }
            s.until(1_800, sends(CAPS));
            let log = s.take_log();

            let told = at(&log, |op| *op == Op::Event(Event::HardReset), "event");
            within(0..=1, told - start, &format!("Event::HardReset, {what}"));
            assert_eq!(
                count(&log, |op| *op == Op::HardReset),
                usize::from(!received),
                "Hard Reset Signaling, {what}"
            );
            let off = log
                .iter()
                .position(|(_, op)| *op == Op::VbusOff)
                .expect("VBUS off");
            let down = off
                + log[off..]
                    .iter()
                    .position(|(_, op)| *op == Op::Settled)
                    .expect("vSafe0V");
            let on = log
                .iter()
                .position(|(_, op)| *op == Op::VbusOn)
                .expect("VBUS on");
            let up = on
                + log[on..]
                    .iter()
                    .position(|(_, op)| *op == Op::Settled)
                    .expect("vSafe5V");
            assert!(off < down && down < on && on < up, "{what}: {log:#?}");
            within(
                25..=35,
                log[off].0 - start,
                &format!("tPSHardReset, {what}"),
            );
            within(
                660..=1_000,
                log[on].0 - log[down].0,
                &format!("tSrcRecover, {what}"),
            );
            within(
                0..=250,
                log.last().unwrap().0 - log[up].0,
                &format!("tFirstSourceCap, {what}"),
            );
            assert_eq!(
                frames(&log),
                [caps(REV3, 0, FIXED)],
                "nothing on the wire until a new offer with ID 0, {what}"
            );
            assert_eq!(
                count(&log, |op| matches!(op, Op::Rp(Rp::SinkTxNg | Rp::SinkTxOk))),
                0,
                "no collision avoidance without a contract, {what}"
            );
            if ["Ready", "tSinkTx", "query", "Soft_Reset"].contains(&phase) {
                assert!(
                    count(&log[..on], |op| *op == Op::Rp(Rp::TypeC)) > 0,
                    "Rp must show the Type-C Current before VBUS returns, {what}"
                );
            }
        }
    }
}

#[test]
fn vconn_is_cycled_with_vbus() {
    // §§4.4, 7.1.3: off after tPSHardReset, back only after tSrcRecover.
    let port = Port::default();
    port.plug_absent.set(true);
    let config = Config {
        cable: CableConnection::Marked,
        ..config()
    };
    let mut s = contract(port, config, fixed(1, 3_000));
    s.advance(200);
    s.take_log();
    let start = now();
    s.hard_reset();
    s.until(1_800, sends(CAPS));
    let log = s.take_log();
    let off = at(&log, |op| *op == Op::Vconn(false), "VCONN off");
    let down = at(&log, |op| *op == Op::Settled, "vSafe0V");
    let on = at(&log, |op| *op == Op::Vconn(true), "VCONN on");
    let vbus = at(&log, |op| *op == Op::VbusOn, "VBUS on");
    within(25..=35, off - start, "VCONN off after tPSHardReset");
    assert!(on - down >= 660, "VCONN returned within tSrcRecover");
    let early = log
        .iter()
        .take_while(|(at, _)| *at < vbus)
        .filter(|(_, op)| matches!(op, Op::Tx(..)))
        .count();
    assert_eq!(early, 0, "no SOP* traffic during a Hard Reset (§9.1.2.4.1)");
}

#[test]
fn a_second_hard_reset_during_recovery_keeps_the_recovery_time() {
    // §4.4: VBUS stays off for tSrcRecover whenever it was off.
    for delay in [10, 60, 500] {
        let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
        s.hard_reset();
        s.advance(delay);
        s.hard_reset();
        s.until(4_000, sends(CAPS));
        let log = s.take_log();
        let on = log
            .iter()
            .position(|(_, op)| *op == Op::VbusOn)
            .expect("VBUS on");
        let down = log[..on]
            .iter()
            .rfind(|(_, op)| *op == Op::Settled)
            .expect("vSafe0V")
            .0;
        assert!(
            log[on].0 - down >= 660,
            "second reset after {delay} ms: {log:#?}"
        );
        request(&mut s, fixed(2, 3_000));
    }
}

#[test]
fn a_supply_may_use_all_of_its_hard_reset_time() {
    // Tables 4.7 and 4.9: tSafe0V 650 ms and tSrcTurnOn 275 ms.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.vbus_off_ms.set(640);
    s.vbus_on_ms.set(270);
    s.hard_reset();
    s.until(2_400, sends(CAPS));
}

#[test]
fn a_supply_that_misses_its_hard_reset_limits_ends_the_run() {
    // Tables 4.7 and 4.9. The upper bounds only keep the run from hanging.
    for (off_ms, on_ms, stuck, allowed) in [
        (60_000, 5, Op::VbusOff, 650..=1_000),
        (50, 60_000, Op::VbusOn, 275..=600),
    ] {
        let mut s = contract(Port::default(), config(), fixed(1, 3_000));
        s.vbus_off_ms.set(off_ms);
        s.vbus_on_ms.set(on_ms);
        s.hard_reset();
        let started = s.until(1_200, |op| *op == stuck);
        while s.exit().is_none() && now() - started < 2_000 {
            s.advance(1);
        }
        assert!(
            matches!(s.exit(), Some(Error::SupplyTimeout)),
            "{stuck:?} hangs: {:?}",
            s.exit()
        );
        within(allowed, now() - started, "SupplyTimeout");
    }
}

/// A converter that reports a fault from one operation.
struct Faulty(&'static str);

impl Faulty {
    async fn step(&self, operation: &'static str) -> Result<(), &'static str> {
        Timer::after(Duration::from_millis(5)).await;
        if self.0 == operation {
            Err(operation)
        } else {
            Ok(())
        }
    }
}

impl Supply for Faulty {
    type Error = &'static str;

    async fn vbus_on(&mut self) -> Result<(), Self::Error> {
        self.step("on").await
    }

    async fn vbus_off(&mut self) -> Result<(), Self::Error> {
        self.step("off").await
    }

    async fn transition(&mut self, _request: &Request) -> Result<(), Self::Error> {
        self.step("move").await
    }
}

#[test]
fn a_faulty_supply_never_yields_a_contract() {
    // §7.9.3: PS_RDY promises power that this converter cannot deliver.
    // The idle session only holds the shared clock.
    let _clock = Session::new(Port::default(), config());
    for operation in ["on", "off", "move"] {
        let port: &Port = &Port::default();
        let (mut phy, mut supply, mut policy) = (port, Faulty(operation), port);
        let mut engine = pin!(run(&mut phy, &mut supply, &mut policy, config()));
        let mut exit = None;
        let mut log = Vec::new();
        for _ in 0..1_000 {
            let new = port.take_log();
            if count(&new, sends(CAPS)) == 1 {
                port.data(REQUEST, &[fixed(1, 3_000)]);
            }
            if operation == "off" && count(&new, is_contract) == 1 {
                port.command(Command::HardReset);
            }
            log.extend(new);
            MockDriver::get().advance(Duration::from_millis(1));
            if let Poll::Ready(Err(error)) = engine
                .as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
            {
                exit = Some(error);
                break;
            }
        }
        log.extend(port.take_log());
        if operation == "move" {
            assert!(count(&log, sends(ACCEPT)) > 0, "no transition was tried");
            assert_eq!(count(&log, sends(PS_RDY)), 0);
            assert_eq!(count(&log, is_contract), 0);
            assert!(
                exit.is_some() || count(&log, |op| *op == Op::HardReset) > 0,
                "a failed transition was ignored"
            );
        } else {
            assert!(
                matches!(exit, Some(Error::Supply(e)) if e == operation),
                "{operation}: {exit:?}"
            );
        }
    }
}

/// Run until the engine returns and give the times of its Hard Resets.
fn resets_until_exit(s: &mut Session) -> Vec<u64> {
    for _ in 0..30_000 {
        if s.exit().is_some() {
            break;
        }
        s.advance(1);
    }
    s.take_log()
        .into_iter()
        .filter(|(_, op)| *op == Op::HardReset)
        .map(|(at, _)| at)
        .collect()
}

#[test]
fn a_lost_pd_partner_gets_two_more_hard_resets_and_then_error_recovery() {
    // §§7.31.5.4, 9.2.3.3: tNoResponse and nHardResetCount.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.sink_absent.set(true);
    s.command(Command::HardReset);
    let resets = resets_until_exit(&mut s);
    assert!(
        matches!(s.exit(), Some(Error::NoResponse)),
        "{:?}",
        s.exit()
    );
    assert_eq!(resets.len(), 3, "the first and nHardResetCount retries");
    for pair in resets.windows(2) {
        within(4_500..=5_515, pair[1] - pair[0], "tNoResponse");
    }
    within(4_500..=5_515, now() - resets[2], "tNoResponse before exit");
}

#[test]
fn a_received_hard_reset_also_starts_the_response_timer() {
    // §9.2.3.10. Figure 9.17 counts only sent resets, §7.31.5.4 allows two.
    let mut s = contract(Port::default(), config(), fixed(1, 3_000));
    s.sink_absent.set(true);
    let start = now();
    s.hard_reset();
    let resets = resets_until_exit(&mut s);
    assert!(
        matches!(s.exit(), Some(Error::NoResponse)),
        "{:?}",
        s.exit()
    );
    assert!((2..=3).contains(&resets.len()), "{resets:?}");
    within(4_500..=5_515, resets[0] - start, "tNoResponse");
}

#[test]
fn a_port_that_never_spoke_pd_keeps_its_5_v() {
    // §9.2.3.3: no error recovery without an earlier PD connection.
    let port = Port::default();
    port.sink_absent.set(true);
    let mut s = attach(port, config());
    s.advance(1_000);
    s.command(Command::HardReset);
    s.advance(34_000);
    assert!(s.exit().is_none(), "{:?}", s.exit());
    let log = s.take_log();
    assert_eq!(
        count(&log, |op| *op == Op::HardReset),
        3,
        "the command and nHardResetCount retries"
    );
    s.advance(6_000);
    let log = s.take_log();
    assert_eq!(count(&log, |op| *op == Op::HardReset), 0, "no more resets");
    assert!(count(&log, sends(CAPS)) > 0, "offers go on");
}

#[test]
fn an_acknowledged_offer_clears_the_hard_reset_counter() {
    // §9.2.3.3: this sink is there, but never sends a Request.
    let mut s = attach(Port::default(), config());
    s.advance(20_000);
    assert!(s.exit().is_none(), "{:?}", s.exit());
    let resets = count(&s.take_log(), |op| *op == Op::HardReset);
    assert!(resets > 3, "only {resets} resets, the counter was kept");
}

#[test]
fn a_hard_reset_forgets_the_modes_of_the_sink() {
    // §§3.2.4, 3.2.5.2: the next offer is a first offer again.
    let mut s = programmable();
    s.hard_reset();
    s.until(1_800, sends(CAPS));
    assert_eq!(s.take_tx(), [caps(REV3, 0, FIXED)]);
}

#[test]
fn a_hard_reset_drops_queued_commands() {
    // §9.1.2.4.1: the state machines return to their starting points.
    let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
    s.move_ms.set(200);
    s.data(REQUEST, &[fixed(3, 3_000)]);
    s.until(60, |op| matches!(op, Op::Move(_)));
    s.command(Command::Query(Query::SinkCapabilities));
    s.advance(5);
    s.hard_reset();
    s.until(1_800, sends(CAPS));
    request(&mut s, fixed(2, 3_000));
    s.advance(1_000);
    assert_eq!(
        count(&s.take_log(), sends(GET_SINK_CAP)),
        0,
        "the question belongs to the old contract"
    );
}

/// A PD 2.0 sink at 9 V / 1 A. The source could offer AVS and PPS.
fn legacy() -> Session {
    let port = port(FULL);
    port.revision.set(REV2);
    contract(port, guaranteed(), fixed(2, 1_000))
}

#[test]
fn the_first_request_fixes_revision_2() {
    // §6.1.3.1: offer with the highest revision, then follow the sink.
    let port = port(FULL);
    port.revision.set(REV2);
    let mut s = attach(port, guaranteed());
    request(&mut s, fixed(2, 1_000));
    s.advance(10_000);
    let log = s.take_log();
    assert_eq!(
        frames(&log),
        [caps(REV3, 0, FIXED), vec![0x63, 0x03], vec![0x66, 0x05]],
        "no PD 3.x question may follow"
    );
    assert_eq!(
        count(&log, |op| matches!(op, Op::Rp(rp) if *rp != Rp::TypeC)),
        0,
        "PD 2.0 has no collision avoidance by Rp"
    );
}

#[test]
fn a_revision_2_sink_never_sees_an_apdo() {
    // §3.2.4 deferral ECN; PD 2.0 §6.4.1.2 has no augmented PDOs.
    let mut s = legacy();
    s.command(Command::UpdateOffer);
    s.until(100, sends(CAPS));
    s.data(REQUEST, &[fixed(2, 1_000)]);
    s.until(400, is_contract);
    let log = s.take_log();
    assert_eq!(
        frames(&log),
        [caps(REV2, 3, FIXED), vec![0x63, 0x09], vec![0x66, 0x0b]]
    );
    assert_eq!(count(&log, |op| matches!(op, Op::Rp(_))), 0, "Rp unused");
}

#[test]
fn revision_2_refuses_with_reject_instead_of_not_supported() {
    // PD 2.0 §6.3.4 and Table 6-36.
    for kind in [GET_SINK_CAP, 0x09, 0x0a, 0x12, GET_REVISION, RESERVED] {
        let mut s = legacy();
        s.control(kind);
        s.until(15, |op| matches!(op, Op::Tx(..)));
        s.advance(100);
        assert_eq!(
            visible(s.take_log())
                .into_iter()
                .filter(|op| !matches!(op, Op::Event(_)))
                .collect::<Vec<_>>(),
            [Op::Tx(Sop::Sop, vec![0x64, 0x07])],
            "control type {kind:#x}"
        );
    }
}

#[test]
fn revision_2_does_not_refuse_vendor_messages() {
    // PD 2.0 §6.4.4.1: ignore an unknown VID. §6.10.3: ignore or NAK a
    // structured command, but never Reject.
    let mut s = legacy();
    s.data(0x0f, &[UNSTRUCTURED_VDM]);
    s.advance(100);
    assert!(s.take_tx().is_empty(), "unstructured VDM was answered");
    s.data(0x0f, &[0xff00_8002]); // Discover SVIDs
    s.advance(100);
    for frame in s.take_tx() {
        assert_eq!(frame_kind(&frame), VDM);
    }
}

#[test]
fn revision_2_waits_before_every_transition() {
    // PD 2.0 §7.3.1: tSrcTransition even if only the current increases.
    let mut s = legacy();
    s.move_ms.set(280);
    s.data(REQUEST, &[fixed(2, 3_000)]);
    s.until(400, is_contract);
    let log = s.take_log();
    let accepted = at(&log, sends(ACCEPT), "Accept");
    let moved = at(&log, |op| matches!(op, Op::Move(_)), "supply change");
    within(25..=35, moved - accepted, "tSrcTransition");
}

#[test]
fn revision_2_uses_its_own_response_time() {
    // PD 2.0 Table 6-32: at least 24 ms. Table 7.10, note 1 allows up to 50.
    let mut s = legacy();
    s.control(GET_SOURCE_CAP);
    let offered = s.until(15, sends(CAPS));
    let reset = s.until(60, |op| *op == Op::HardReset);
    within(24..=50, reset - offered, "tSenderResponse");
}

#[test]
fn a_soft_reset_keeps_revision_2_and_a_hard_reset_forgets_it() {
    // §6.1.3: valid until Detach, Hard Reset or Error Recovery.
    let mut s = legacy();
    soft_reset(&s);
    s.until(265, sends(CAPS));
    assert_eq!(s.take_tx(), [vec![0x63, 0x01], caps(REV2, 1, FIXED)]);
    s.hard_reset();
    s.until(1_800, sends(CAPS));
    assert_eq!(s.take_tx(), [caps(REV3, 0, FIXED)]);
    s.revision.set(REV3);
    request(&mut s, fixed(2, 1_000));
    assert_eq!(s.take_tx(), [[0xa3, 0x03], [0xa6, 0x05]]);
}

#[test]
fn update_offer_always_negotiates() {
    // §9.2.3.6, and the promise of Command::UpdateOffer for an equal offer.
    let mut s = contract(port(FIXED), managed(), fixed(2, 3_000));
    s.command(Command::UpdateOffer);
    s.until(50, sends(CAPS));
    request(&mut s, fixed(2, 3_000));
    s.offer.set(offer(&[FIVE]));
    s.command(Command::UpdateOffer);
    s.until(50, sends(CAPS));
    request(&mut s, fixed(1, 3_000));
    assert_eq!(
        s.take_tx(),
        [
            caps(REV3, 3, FIXED),
            control(ACCEPT, 4),
            control(PS_RDY, 5),
            caps(REV3, 6, &[FIVE]),
            control(ACCEPT, 7),
            control(PS_RDY, 0)
        ]
    );
}

#[test]
fn one_command_can_wait_for_ready() {
    // An AMS is not interrupted (§9.2.3.6). The queue holds one command.
    let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
    s.move_ms.set(200);
    s.data(REQUEST, &[fixed(3, 3_000)]);
    s.until(60, |op| matches!(op, Op::Move(_)));
    s.command(Command::Query(Query::SinkCapabilities));
    s.advance(2);
    s.command(Command::UpdateOffer);
    s.advance(2);
    let log = s.take_log();
    assert_eq!(count(&log, |op| *op == Op::Event(Event::InvalidCommand)), 1);
    s.until(250, is_contract);
    s.until(50, sends(GET_SINK_CAP));
    s.data(0x04, &[FIVE]);
    s.advance(1_000);
    assert_eq!(
        count(&s.take_log(), sends(CAPS)),
        0,
        "the refused command ran anyway"
    );
}

#[test]
fn bist_carrier_mode_ends_in_the_default_state() {
    // §9.2.28.1.1: PE_SRC_Transition_to_default, without signaling a reset.
    let mut s = contract(port(FIXED), guaranteed(), fixed(1, 3_000));
    s.data(0x03, &[5 << 28]);
    s.until(300, |op| *op == Op::BistCarrier); // tBISTCarrierMode
    s.until(150, |op| *op == Op::VbusOff);
    s.until(1_500, sends(CAPS));
    let log = s.take_log();
    assert_eq!(count(&log, |op| *op == Op::HardReset), 0);
    assert_eq!(frames(&log), [caps(REV3, 0, FIXED)]);
}

#[test]
fn bist_carrier_mode_is_not_entered_above_5_v() {
    // §9.2.28.1.1: only while VBUS is at vSafe5V.
    let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
    s.data(0x03, &[5 << 28]);
    s.advance(400);
    let log = s.take_log();
    assert_eq!(count(&log, |op| *op == Op::BistCarrier), 0);
    assert_eq!(count(&log, |op| *op == Op::VbusOff), 0);
}

#[test]
fn bist_test_data_mode_is_silent_until_a_hard_reset() {
    // §6.4.3.1: only GoodCRC, which the PHY sends.
    for received in [false, true] {
        let mut s = contract(port(FIXED), guaranteed(), fixed(1, 3_000));
        s.data(0x03, &[8 << 28]);
        s.advance(5);
        s.control(GET_SOURCE_CAP);
        s.data(REQUEST, &[fixed(2, 3_000)]);
        s.control(RESERVED);
        s.control(ACCEPT);
        s.advance(20_000);
        let ops = visible(s.take_log());
        assert!(ops.is_empty(), "expected silence: {ops:#?}");
        if received {
            s.hard_reset();
        } else {
            s.command(Command::HardReset);
        }
        s.until(1_800, sends(CAPS));
        request(&mut s, fixed(2, 3_000));
    }
}

#[test]
fn bist_test_data_mode_is_not_entered_above_5_v() {
    // §9.2.28.2.1: a port that fell silent here would leave 9 V on VBUS.
    let mut s = contract(port(FIXED), guaranteed(), fixed(2, 3_000));
    s.data(0x03, &[8 << 28]);
    s.advance(100);
    s.data(REQUEST, &[fixed(1, 3_000)]);
    s.until(15, sends(ACCEPT));
}

#[test]
fn undefined_bist_modes_are_ignored() {
    // Table 6.23.
    for mode in [0, 1, 4, 6, 7, 11, 15] {
        let mut s = contract(port(FIXED), guaranteed(), fixed(1, 3_000));
        s.data(0x03, &[mode << 28]);
        s.advance(100);
        let ops = visible(s.take_log());
        assert!(ops.is_empty(), "BIST mode {mode}: {ops:#?}");
        request(&mut s, fixed(2, 3_000));
    }
}

#[test]
fn zero_power_is_only_offered_during_a_zero_power_contract() {
    // §7.9.1.5.
    /// 5 V at 0 mA.
    const NOTHING: u32 = 0x0001_9000;
    let nothing = offer(&[NOTHING]);
    let mut s = Session::new(port(&[NOTHING]), config());
    s.advance(300);
    assert!(matches!(s.exit(), Some(Error::InvalidConfig)));
    assert!(s.take_log().is_empty(), "hardware was touched");
    drop(s);

    let mut s = Session::new(port(&[FIVE]), config());
    s.sink_absent.set(true);
    s.offer.set(nothing);
    s.advance(500);
    for frame in s.take_tx() {
        assert_eq!(frame[2..], source_frame(1, 0b10, 0, &[FIVE])[2..]);
    }
    drop(s);

    for (current, allowed) in [(3_000, false), (0, true)] {
        let mut s = contract(Port::default(), config(), fixed(1, current));
        s.offer.set(nothing);
        s.command(Command::UpdateOffer);
        s.until(60, sends(CAPS));
        let power = |frame: &[u8]| u16::from_le_bytes([frame[2], frame[3]]) & 0x3ff;
        let sent = s.take_tx().pop().unwrap();
        assert_eq!(power(&sent) == 0, allowed, "contract for {current} mA");
    }
}

/// tAMSRepeat (§7.4.5): the engine has asked this, and now the application does.
#[test]
fn a_refused_question_of_the_engine_is_not_repeated_by_command() {
    let mut s = deferring();
    s.control(NOT_SUPPORTED);
    s.poll();
    let refused = embassy_time::Instant::now().as_millis();
    s.command(pd_source::Command::Query(
        pd_source::Query::SinkCapabilitiesExtended,
    ));
    s.take_log();
    s.until(100, sends(CAPS));
    s.data(REQUEST, &[fixed(2, 3_000)]);
    let again = s.until(500, sends(GET_SINK_CAP_EXTENDED));
    assert!(again - refused >= 100, "{} ms", again - refused);
}
