//! Every Hard Reset cuts the power of the sink. Against a partner that does all
//! right, the source must not get into a loop of them, whatever does not work on
//! its own side or in the cable.

use super::*;
use pd_source::{ModeTarget, PayloadKind};

/// Runs 20 s and returns the number of Hard Resets. `each` sees every entry of the
/// log after the peers have reacted. `tick` runs every millisecond with the time
/// since the contract.
fn resets_in_20_s(
    s: &mut Session,
    peers: Peers,
    mut each: impl FnMut(&Session, &Op),
    mut tick: impl FnMut(&Session, Option<u64>),
) -> usize {
    let mut resets = 0;
    let mut contract = None;
    for now in 0..20_000u64 {
        s.advance(1);
        for _ in 0..8 {
            let log = s.take_log();
            if log.is_empty() {
                break;
            }
            for (_, op) in &log {
                peers.react(s, op);
                each(s, op);
                match op {
                    Op::Event(Event::HardReset) => {
                        resets += 1;
                        contract = None;
                        s.sink_dfp.set(false);
                    }
                    Op::Event(Event::Contract(_)) => _ = contract.get_or_insert(now),
                    _ => {}
                }
            }
            s.poll();
        }
        tick(s, contract.map(|at| now - at));
    }
    let end = s.exit();
    assert!(end.is_none(), "{end:?}");
    resets
}

fn is_accept(op: &Op) -> bool {
    to_sink(Control(ACCEPT))(op)
}

/// Whenever the source is to supply VCONN again after a swap, it fails.
#[test]
fn vconn_that_fails_in_every_swap() {
    let port = port_140w();
    port.vconn_error.set(Some(TxError::Discarded));
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    let taking = Cell::new(false);
    let resets = resets_in_20_s(
        &mut s,
        EPR.with(CABLE_EPR),
        |s, op| match op {
            Op::VbusOn | Op::Vconn(false) => s.vconn_error.set(Some(TxError::Discarded)),
            op if is_accept(op) && taking.take() => {
                s.vconn_error.set(None);
                s.control(PS_RDY);
            }
            _ => {}
        },
        |s, since| {
            if since == Some(100) {
                taking.set(true);
                s.control(VCONN_SWAP);
            }
        },
    );
    assert!(resets <= 1, "{resets}");
}

/// The driver takes longer than the sink waits for PS_RDY (tVconnSourceTimeout),
/// so the sink is the one that sends the Hard Reset.
#[test]
fn vconn_that_is_too_slow_for_the_sink() {
    let port = port_140w();
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    s.plug_absent.set(true);
    let taking = Cell::new(false);
    let waiting = Cell::new(None);
    let now = || embassy_time::Instant::now().as_millis();
    let resets = resets_in_20_s(
        &mut s,
        EPR,
        |s, op| match op {
            op if is_accept(op) && taking.take() => s.control(PS_RDY),
            op if to_sink(Control(VCONN_SWAP))(op) => {
                s.vconn_ms.set(400);
                waiting.set(Some(now() + 150));
            }
            Op::Event(Event::HardReset) => {
                s.vconn_ms.set(0);
                waiting.set(None);
            }
            _ => {}
        },
        |s, since| {
            if since == Some(100) {
                taking.set(true);
                s.control(VCONN_SWAP);
            }
            if waiting.get().is_some_and(|at| now() >= at) {
                waiting.set(None);
                s.hard_reset();
            }
        },
    );
    assert_eq!(resets, 1);
}

/// VCONN goes off, but not within tVconnSourceOff. The sink has its own by then.
#[test]
fn vconn_that_goes_off_too_late() {
    let port = Port::default();
    port.vconn_ms.set(26);
    let mut s = Session::new(port, marked());
    let taking = Cell::new(false);
    let resets = resets_in_20_s(
        &mut s,
        SINK.with(CABLE_3A),
        |s, op| {
            if is_accept(op) && taking.take() {
                s.control(PS_RDY);
            }
        },
        |s, since| {
            if since == Some(300) {
                taking.set(true);
                s.control(VCONN_SWAP);
            }
        },
    );
    assert_eq!(resets, 0);
}

/// VCONN fails whenever the source starts, so the cable is a stranger when the
/// source takes VCONN back in a swap. The Hard Reset must teach it something.
#[test]
fn a_cable_without_a_plug_that_was_never_asked() {
    let port = port_140w();
    port.vconn_error.set(Some(TxError::Discarded));
    port.plug_absent.set(true);
    port.accept_data.set(true);
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    let asked = Cell::new(0);
    let resets = resets_in_20_s(
        &mut s,
        EPR,
        |s, op| match op {
            op if is_accept(op) => match asked.take() {
                DR_SWAP => s.sink_dfp.set(true),
                VCONN_SWAP => s.control(PS_RDY),
                _ => {}
            },
            Op::VbusOff => s.vconn_error.set(Some(TxError::Discarded)),
            _ => {}
        },
        |s, since| {
            for (at, swap) in [(60, DR_SWAP), (150, VCONN_SWAP)] {
                if since == Some(at) {
                    asked.set(swap);
                    s.control(swap);
                }
            }
        },
    );
    assert_eq!(resets, 1);
}

/// It has GoodCRCs to offer, but no Accept for a Soft_Reset. For a UFP that means a
/// Hard Reset, and the plug is worth only one.
#[derive(Debug, Clone, Copy, PartialEq)]
enum BadPlug {
    /// Acknowledges everything and never answers.
    Silent,
    /// Acknowledges one message each time it gets power.
    DiesEarly,
    /// Answers Discover Identity with a message that makes no sense.
    Confused,
}

#[test]
fn a_plug_that_does_not_cooperate() {
    use BadPlug::*;
    let swaps = &[(40, DR_SWAP), (65, VCONN_SWAP)][..];
    // The last source has VCONN from the first retry on.
    for (plug, swaps, vconn_fails) in [
        (Silent, swaps, false),
        (DiesEarly, swaps, false),
        (Confused, &swaps[..1], false),
        (Confused, &swaps[..1], true),
    ] {
        let port = port_140w();
        port.accept_data.set(true);
        let start = |s: &Port| {
            s.plug_absent.set(false);
            if vconn_fails {
                s.vconn_error.set(Some(TxError::Discarded));
            }
        };
        start(&port);
        let mut s = Session::new(port, config_140w(CableConnection::Marked));
        let asked = Cell::new(0);
        let resets = resets_in_20_s(
            &mut s,
            EPR,
            |s, op| match op {
                op if is_accept(op) => match asked.take() {
                    DR_SWAP => s.sink_dfp.set(true),
                    VCONN_SWAP => s.control(PS_RDY),
                    _ => {}
                },
                Op::VbusOff => start(s),
                Op::Vconn(true) => s.plug_absent.set(false),
                Op::Tx(Sop::SopPrime, frame) if !s.plug_absent.get() => {
                    if msg(frame) == Control(SOFT_RESET) {
                        // The Accept of the peers. This plug sends none.
                        s.unplug_last();
                    } else if plug == Confused {
                        s.plug(GOTO_MIN, &[]);
                    }
                    s.plug_absent.set(plug == DiesEarly);
                }
                _ => {}
            },
            |s, since| {
                for (at, swap) in swaps {
                    if since == Some(*at) {
                        asked.set(*swap);
                        s.control(*swap);
                    }
                }
                if since == Some(900) {
                    s.data(EPR_MODE, &[ENTER]);
                }
            },
        );
        assert_eq!(resets, 1, "{plug:?}, VCONN fails: {vconn_fails}");
    }
}

/// The plug says what it is, but a firmware request confuses it so much that it
/// does not even know Soft_Reset. The application tries again and again.
#[test]
fn payloads_for_a_plug_that_does_not_cooperate() {
    let near = ModeTarget::Cable(CablePlug::Near);
    let send = Command::SendPayload(near, PayloadKind::FirmwareUpdateRequest);
    let port = port_100w();
    port.payload.set(&[1, 2, 3, 4]);
    port.accept_data.set(true);
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let refused = Cell::new(0);
    let swapping = Cell::new(false);
    let resets = resets_in_20_s(
        &mut s,
        SINK.with(CABLE_ACTIVE),
        |s, op| match op {
            Op::Tx(Sop::SopPrime, frame) if msg(frame) == Extended(FIRMWARE_UPDATE_REQUEST) => {
                s.plug(ACCEPT, &[]);
            }
            Op::Tx(Sop::SopPrime, frame) if msg(frame) == Control(SOFT_RESET) => s.unplug_last(),
            Op::Event(Event::InvalidCommand) => refused.set(refused.get() + 1),
            op if is_accept(op) && swapping.take() => s.sink_dfp.set(true),
            _ => {}
        },
        |s, since| match since {
            Some(300) => {
                swapping.set(true);
                s.control(DR_SWAP);
            }
            Some(500 | 700) => s.command(send),
            _ => {}
        },
    );
    assert_eq!(resets, 1);
    assert_eq!(refused.get(), 2);
}

/// The plug answers with something else, and a message of the sink comes before the
/// Soft_Reset that follows, or before the answer to that. The application hears about
/// it once.
#[test]
fn a_failure_of_the_plug_is_reported_once() {
    let near = ModeTarget::Cable(CablePlug::Near);
    let request = pd_message::enter_usb::EnterUsb::host(pd_message::enter_usb::UsbMode::Usb4);
    for displaced in [true, false] {
        let config = config_100w(CableConnection::Marked);
        let mut s = settled(port_100w(), config, SINK.with(CABLE_ACTIVE));
        s.take_log();
        s.command(Command::EnterUsb(near, request));
        s.until(60, on_cable);
        if displaced {
            let fail = (Sop::SopPrime, SOFT_RESET, TxError::Discarded);
            s.fail.borrow_mut().push(fail);
        }
        s.plug(GET_STATUS, &[]);
        s.until(5, on_cable);
        s.advance(2);
        s.control(GET_SOURCE_CAP);
        s.until(20, to_sink(Data(SOURCE_CAPABILITIES)));
        let log = s.take_log();
        never(&log, "a Hard Reset", |op| *op == Op::HardReset);
        let interrupted = times(&log, |op| *op == Op::Event(Event::Interrupted));
        assert_eq!(interrupted.len(), 1, "displaced {displaced}: {log:#?}");
    }
}

/// A payload for a plug that has to be synchronized first. If the sink says something
/// in between, the payload waits. After a Hard Reset it is over.
#[test]
fn a_payload_for_a_plug_always_ends() {
    let near = ModeTarget::Cable(CablePlug::Near);
    let kind = PayloadKind::SecurityRequest;
    for case in [
        "displaced",
        "before the Accept",
        "before the payload",
        "reset",
    ] {
        let port = port_100w();
        port.payload.set(&[1, 2, 3, 4]);
        let peers = SINK.with(CABLE_ACTIVE);
        let mut s = settled(port, config_100w(CableConnection::Marked), peers);
        // The plug gets out of step.
        s.command(Command::Query(Query::CableIdentity));
        s.until(60, on_cable);
        let fail = (Sop::SopPrime, SOFT_RESET, TxError::Discarded);
        s.fail.borrow_mut().push(fail);
        s.plug(GET_STATUS, &[]);
        s.advance(2);
        s.control(GET_SOURCE_CAP);
        serve(&mut s, peers, 200);
        s.take_log();
        if case == "displaced" {
            s.fail.borrow_mut().push(fail);
        }
        s.command(Command::SendPayload(near, kind));
        s.until(60, on_cable);
        let mut log = s.take_log();
        match case {
            "displaced" | "before the Accept" => s.control(GET_SOURCE_CAP),
            "before the payload" => {
                let (_, soft_reset) = log.iter().find(|(_, op)| on_cable(op)).unwrap();
                peers.react(&s, soft_reset);
                s.advance(3);
                s.control(GET_SOURCE_CAP);
            }
            _ => s.hard_reset(),
        }
        log.extend(serve(&mut s, peers, 400));
        let sent = times(&log, |op| *op == Op::Event(Event::PayloadSent(near, kind)));
        let failed = times(&log, |op| {
            *op == Op::Event(Event::PayloadFailed(near, kind))
        });
        let expected = if case == "reset" { (0, 1) } else { (1, 0) };
        assert_eq!((sent.len(), failed.len()), expected, "{case}: {log:#?}");
    }
}

/// The same for one that waits in the queue, and if a VCONN_Swap makes it impossible.
#[test]
fn a_payload_in_the_queue_always_ends() {
    let near = ModeTarget::Cable(CablePlug::Near);
    let kind = PayloadKind::SecurityRequest;
    for case in ["SinkTxNG", "query", "displaced", "VCONN_Swap"] {
        let to = match case {
            "SinkTxNG" | "query" => ModeTarget::Partner,
            _ => near,
        };
        let port = port_100w();
        port.payload.set(&[1, 2, 3, 4]);
        let peers = SINK.with(CABLE_ACTIVE);
        let mut s = settled(port, config_100w(CableConnection::Marked), peers);
        // The plug gets out of step.
        s.command(Command::Query(Query::CableIdentity));
        s.until(60, on_cable);
        let fail = (Sop::SopPrime, SOFT_RESET, TxError::Discarded);
        s.fail.borrow_mut().push(fail);
        s.plug(GET_STATUS, &[]);
        s.advance(2);
        s.control(GET_SOURCE_CAP);
        serve(&mut s, peers, 200);
        s.take_log();
        match case {
            "query" => {
                s.command(Command::Query(Query::Revision));
                s.until(60, to_sink(Control(GET_REVISION)));
                s.command(Command::SendPayload(to, kind));
                s.advance(2);
            }
            "SinkTxNG" => {
                s.command(Command::SendPayload(to, kind));
                s.advance(5);
            }
            _ => {
                s.command(Command::SendPayload(to, kind));
                s.until(60, on_cable);
                // The sink is faster than the plug.
                if case == "displaced" {
                    s.control(GET_SOURCE_CAP);
                    s.advance(4);
                } else {
                    s.control(VCONN_SWAP);
                    s.until(15, is_accept);
                    s.control(PS_RDY);
                }
            }
        }
        if case != "VCONN_Swap" {
            s.hard_reset();
        }
        s.advance(5);
        let events = events(&s.take_log());
        let ends = |wanted| events.iter().filter(|event| **event == wanted).count();
        assert_eq!(
            ends(Event::PayloadFailed(to, kind)),
            1,
            "{case}: {events:?}"
        );
        assert_eq!(ends(Event::PayloadSent(to, kind)), 0, "{case}: {events:?}");
        let invalid = usize::from(case == "VCONN_Swap");
        assert_eq!(ends(Event::InvalidCommand), invalid, "{case}: {events:?}");
        assert_eq!(ends(Event::HardReset), 1 - invalid, "{case}: {events:?}");
    }
}

/// 7.4.5: the engine and the application may have the same question for the plug.
#[test]
fn a_question_that_the_plug_refuses_is_not_repeated_at_once() {
    for engine_first in [false, true] {
        let port = port_140w();
        port.plug_absent.set(!engine_first);
        let mut s = Session::new(port, config_140w(CableConnection::Marked));
        let mut asked = Vec::new();
        if engine_first {
            s.until(400, asks_identity);
            asked.push(embassy_time::Instant::now().as_millis());
            s.plug(NOT_SUPPORTED, &[]);
            s.advance(1);
        } else {
            serve(&mut s, EPR, 500);
            s.plug_absent.set(false);
        }
        s.take_log();
        s.command(Command::Query(Query::CableIdentity));
        for _ in 0..600 {
            s.advance(1);
            for (at, op) in s.take_log() {
                EPR.react(&s, &op);
                if asks_identity(&op) {
                    s.plug(NOT_SUPPORTED, &[]);
                    asked.push(at);
                }
            }
        }
        let gaps: Vec<_> = asked.windows(2).map(|w| w[1] - w[0]).collect();
        assert!(gaps.iter().all(|gap| *gap >= 100), "{asked:?}");
    }
}

/// The plug refuses a question shortly before the first contract. When the pause is
/// over, the source still has its question for the sink. Between two looks at the
/// clock it may be busy with the application.
#[test]
fn a_pause_does_not_make_the_source_forget_its_question() {
    for delay in 0..=26 {
        let rating = Rating {
            maximum: Mw(27_000),
            guaranteed: Mw(27_000),
            present: Mw(27_000),
            avs: false,
            pps: true,
            epr: false,
        };
        let port = port_with(Offer::standard(rating).unwrap());
        port.offer_ms.set(1);
        port.plug_absent.set(true);
        let config = Config {
            maximum_pdp: Mw(27_000),
            guaranteed_pdp: Mw(27_000),
            ..marked()
        };
        let mut s = Session::new(port, config);
        for _ in 0..3 {
            s.until(400, asks_identity);
        }
        s.plug_absent.set(false);
        let mut request_in = None;
        let mut asked = false;
        for _ in 0..1_000 {
            s.poll();
            for (_, op) in s.take_log() {
                if asks_identity(&op) {
                    s.plug(NOT_SUPPORTED, &[]);
                } else if to_sink(Data(SOURCE_CAPABILITIES))(&op) {
                    request_in = Some(delay);
                } else if to_sink(Control(GET_SINK_CAP_EXTENDED))(&op) {
                    asked = true;
                    s.control(NOT_SUPPORTED);
                }
            }
            if request_in == Some(0) {
                // Capability Mismatch, so the application is asked again.
                s.data(REQUEST, &[SINK.spr | 1 << 26]);
                request_in = None;
            } else {
                request_in = request_in.map(|ms| ms - 1);
                s.advance(1);
            }
        }
        assert!(asked, "Request after {delay} ms");
    }
}

/// 7.31.18.3: a refusal of the plug says nothing about the sink. If that is silent,
/// it has to notice the Hard Reset after 1 s at the latest.
#[test]
fn a_refusal_of_the_plug_does_not_hold_up_the_watchdog() {
    for before in [1, 2, 5, 10, 40] {
        let peers = EPR.with(CABLE_EPR);
        let mut s = settled(port_140w(), config_140w(CableConnection::Marked), peers);
        enter(&mut s, peers);
        serve(&mut s, peers, 5);
        s.control(GET_SINK_CAP);
        s.advance(1);
        let start = embassy_time::Instant::now().as_millis();
        s.advance(875 - before);
        s.take_log();
        s.command(Command::Query(Query::CableIdentity));
        let mut answer_at = None;
        let reset = (0..500).find_map(|_| {
            s.advance(1);
            let now = embassy_time::Instant::now().as_millis();
            if answer_at == Some(now) {
                s.plug(NOT_SUPPORTED, &[]);
                s.poll();
            }
            s.take_log().iter().find_map(|(at, op)| {
                if asks_identity(op) {
                    // tVDMReceiverResponse
                    answer_at = Some(at + 14);
                }
                (*op == Op::HardReset).then_some(at - start)
            })
        });
        let took = reset.expect("a Hard Reset");
        // The answer of the plug comes first.
        assert!((875..=920).contains(&took), "{before}: {took} ms");
    }
}

/// A plug may miss one or two questions. After three it does not exist, and a UFP
/// has no use for VCONN.
#[test]
fn a_ufp_wants_vconn_back_only_for_a_plug_that_may_answer() {
    for missed in 1..=4 {
        let port = port_140w();
        // The search starts late, in the contract.
        port.vconn_error.set(Some(TxError::Discarded));
        port.plug_absent.set(true);
        let mut s = Session::new(port, config_140w(CableConnection::Marked));
        serve(&mut s, EPR, 900);
        become_ufp(&mut s);
        s.take_log();
        for _ in 0..missed {
            serve_until(&mut s, EPR, 300, "Discover Identity", asks_identity);
        }
        give_vconn(&mut s);
        s.plug_absent.set(false);
        let log = serve(&mut s, EPR.with(CABLE_EPR), 900);
        never(&log, "Hard Reset", |op| *op == Op::HardReset);
        let swaps = times(&log, to_sink(Control(VCONN_SWAP))).len();
        assert_eq!(swaps, usize::from(missed < 3), "{missed}");
        let identified = |e: &Event| matches!(e, Event::Reply(Reply::CableIdentity(_)));
        assert_eq!(events(&log).iter().any(identified), missed < 3, "{missed}");
    }
}

/// The sink wants to be DFP and VCONN Source in every contract, but the cable has
/// no chip. A UFP that sends Soft_Reset to it has to send a Hard Reset next
/// (§9.2.26.2.4).
#[test]
fn a_cable_without_a_plug() {
    for (epr, swap_at) in [(false, 150), (true, 150), (false, 65), (true, 65)] {
        let port = port_140w();
        port.plug_absent.set(true);
        port.accept_data.set(true);
        let mut s = Session::new(port, config_140w(CableConnection::Marked));
        let asked = Cell::new(0);
        let failures = Cell::new(0);
        let resets = resets_in_20_s(
            &mut s,
            EPR,
            |s, op| match op {
                op if is_accept(op) => match asked.take() {
                    DR_SWAP => s.sink_dfp.set(true),
                    VCONN_SWAP => s.control(PS_RDY),
                    _ => {}
                },
                Op::Event(Event::EnterFailed(EnterFailure::CableNotEprCapable)) => {
                    failures.set(failures.get() + 1);
                }
                _ => {}
            },
            |s, since| match since {
                Some(at) if at == 60 || at == swap_at => {
                    let swap = if at == 60 { DR_SWAP } else { VCONN_SWAP };
                    asked.set(swap);
                    s.control(swap);
                }
                Some(1_000) if epr => s.data(EPR_MODE, &[ENTER]),
                _ => {}
            },
        );
        // If the swap comes that early, the source does not know the cable yet.
        assert!(resets <= usize::from(swap_at < 100), "{swap_at}: {resets}");
        assert_eq!(failures.get(), usize::from(epr));
    }
}
