//! Enter_USB (§§7.29, 9.2.17) and Data Reset (§§7.1.2, 4.6, 9.2.6) of a source.

use super::*;
use pd_message::enter_usb::{CableSpeed, CableType, EnterUsb, UsbMode};
use pd_message::vdm::{UfpProduct, Usb4Speed};
use pd_source::{DataReset, ModeTarget, UsbAnswer, UsbDecision};

const DATA_RESET: u8 = 14;
const DATA_RESET_COMPLETE: u8 = 15;

const STARTED: Event = Event::DataReset(DataReset::Started);
const DONE: Event = Event::DataReset(DataReset::Done);

const USB4: EnterUsb = EnterUsb {
    cable_speed: CableSpeed::Usb4Gen3,
    cable_type: CableType::ActiveRetimer,
    dp: true,
    ..EnterUsb::host(UsbMode::Usb4)
};

/// The helpers of the same names, for a port that supports Data Reset.
fn contract() -> Session {
    let s = super::contract();
    s.data_reset.set(true);
    s
}

fn cabled(cable: Cable) -> Session {
    let s = super::cabled(cable);
    s.data_reset.set(true);
    s
}

fn usb4_command() -> Command {
    Command::EnterUsb(ModeTarget::Partner, USB4)
}

// 9.2.17.1, Table 6.27
#[test]
fn every_answer_to_enter_usb_is_reported() {
    let answers: [(Option<u8>, UsbAnswer); 5] = [
        (Some(ACCEPT), UsbAnswer::Accepted),
        (Some(REJECT), UsbAnswer::Rejected),
        (Some(WAIT), UsbAnswer::Wait),
        (Some(NOT_SUPPORTED), UsbAnswer::NotSupported),
        (None, UsbAnswer::Timeout),
    ];
    for (answer, expected) in answers {
        let mut s = contract();
        s.command(usb4_command());
        s.until(60, to_sink(Data(ENTER_USB)));
        let log = s.take_log();
        announced(&log, "Enter_USB", to_sink(Data(ENTER_USB)));
        let sent = s_words(&log);
        assert_eq!(sent, [0x206c_a000]);
        if let Some(answer) = answer {
            s.control(answer);
        }
        s.advance(50);
        let log = s.take_log();
        let expected = Event::EnterUsb(ModeTarget::Partner, expected);
        assert_eq!(events(&log), [expected]);
        no_reset(&log);
        still_ready(&mut s);
    }
}

// 7.4.5 (tAMSRepeat)
#[test]
fn a_refused_enter_usb_is_not_repeated_within_100_ms() {
    let near = ModeTarget::Cable(CablePlug::Near);
    for target in [ModeTarget::Partner, near] {
        for kind in [WAIT, REJECT, NOT_SUPPORTED] {
            let mut s = cabled(CABLE_ACTIVE);
            let command = Command::EnterUsb(target, USB4);
            let sent = |op: &Op| match target {
                ModeTarget::Partner => to_sink(Data(ENTER_USB))(op),
                _ => to_plug(Data(ENTER_USB))(op),
            };
            s.command(command);
            s.until(60, sent);
            match target {
                ModeTarget::Partner => s.control(kind),
                _ => s.plug(kind, &[]),
            }
            s.poll();
            let refused = embassy_time::Instant::now().as_millis();
            s.command(command);
            let again = s.until(300, sent);
            assert!(again - refused >= 100, "{target:?}, {kind}");
        }
    }
}

/// The objects of the last message to the sink.
fn s_words(log: &Log) -> Vec<u32> {
    let sent = log.iter().rev().find_map(|(_, op)| match op {
        Op::Tx(Sop::Sop, frame) => Some(words(frame)),
        _ => None,
    });
    sent.expect("a message")
}

// 6.4.7: only from the DFP, only in PD 3.x
#[test]
fn enter_usb_needs_a_dfp_and_revision_3() {
    let port = Port::default();
    port.revision.set(0b01);
    let mut s = settled(port, config(), SINK);
    refused(&mut s, usb4_command());
    refused(&mut s, Command::ResetData);
    // PD 2.0 knows neither message (6.12.2 there).
    s.data(ENTER_USB, &[USB4.raw()]);
    s.until(15, to_sink(Control(REJECT)));
    drop(s);

    let mut s = contract();
    s.usb_decision.set(UsbDecision::Accept);
    s.data(ENTER_USB, &[USB4.raw()]);
    s.until(15, to_sink(Control(NOT_SUPPORTED)));
    become_ufp(&mut s);
    refused(&mut s, usb4_command());
}

// 9.2.17.2
#[test]
fn a_ufp_answers_enter_usb_as_the_policy_says() {
    let mut s = contract();
    become_ufp(&mut s);
    for (decision, answer) in [
        (UsbDecision::Accept, ACCEPT),
        (UsbDecision::Reject, REJECT),
        (UsbDecision::Wait, WAIT),
        (UsbDecision::NotSupported, NOT_SUPPORTED),
    ] {
        s.usb_decision.set(decision);
        s.take_log();
        s.data(ENTER_USB, &[USB4.raw()]);
        s.until(15, to_sink(Control(answer)));
        assert_eq!(s.usb_request.take(), Some(USB4));
    }
    s.data(ENTER_USB, &[USB4.raw(), 0]);
    s.until(15, to_sink(Control(SOFT_RESET)));
}

// 6.4.7, Table 7.5: active cables only, each plug by itself
#[test]
fn enter_usb_reaches_the_plugs_of_an_active_cable() {
    let near = ModeTarget::Cable(CablePlug::Near);
    let far = ModeTarget::Cable(CablePlug::Far);
    refused(&mut cabled(CABLE_5A), Command::EnterUsb(near, USB4));
    refused(&mut contract(), Command::EnterUsb(near, USB4));
    for (kind, expected) in [
        (ACCEPT, UsbAnswer::Accepted),
        (REJECT, UsbAnswer::Rejected),
        (WAIT, UsbAnswer::Wait),
        (NOT_SUPPORTED, UsbAnswer::NotSupported),
    ] {
        let mut s = cabled(CABLE_ACTIVE);
        s.take_log();
        s.command(Command::EnterUsb(near, USB4));
        s.until(60, to_plug(Data(ENTER_USB)));
        s.plug(kind, &[]);
        s.advance(5);
        let log = s.take_log();
        assert_eq!(events(&log), [Event::EnterUsb(near, expected)]);
        no_reset(&log);
    }
    let mut s = cabled(CABLE_ACTIVE);
    s.take_log();
    s.command(Command::EnterUsb(far, USB4));
    s.until(60, |op| {
        matches!(op, Op::Tx(Sop::SopDoublePrime, frame)
            if msg(frame) == Data(ENTER_USB) && words(frame) == [USB4.raw()])
    });
    s.advance(50);
    let log = s.take_log();
    let expected = Event::EnterUsb(far, UsbAnswer::Timeout);
    assert_eq!(events(&log), [expected]);
    no_reset(&log);
}

fn elapsed(log: &Log, from: u64, matching: impl Fn(&Op) -> bool) -> u64 {
    at(log, "an operation", matching) - from
}

// 7.1.2, 4.6, 9.2.6.1: the DFP sources VCONN
#[test]
fn a_dfp_completes_a_data_reset_after_tdatareset() {
    for own in [true, false] {
        let mut s = cabled(CABLE_ACTIVE);
        s.take_log();
        if own {
            s.command(Command::ResetData);
            s.until(60, to_sink(Control(DATA_RESET)));
            announced(&s.take_log(), "Data_Reset", to_sink(Control(DATA_RESET)));
            s.control(ACCEPT);
            s.poll();
        } else {
            s.control(DATA_RESET);
            s.until(15, to_sink(Control(ACCEPT)));
        }
        let accepted = embassy_time::Instant::now().as_millis();
        // §4.6 has the UFP send this if it asked, the diagrams do not.
        if !own {
            s.advance(3);
            s.control(PS_RDY);
        }
        s.advance(260);
        let log = s.take_log();
        no_reset(&log);
        assert_eq!(events(&log), [STARTED, DONE]);
        let off = elapsed(&log, accepted, |op| *op == Op::Vconn(false));
        let on = elapsed(&log, accepted, |op| *op == Op::Vconn(true));
        assert!(off <= 125 && (10..=25).contains(&(on - off)), "{off} {on}");
        let sent = to_sink(Control(DATA_RESET_COMPLETE));
        let complete = elapsed(&log, accepted, sent);
        assert!((200..=250).contains(&complete), "{complete}");
        still_ready(&mut s);
        // The plug has restarted: no Soft_Reset before the next question.
        s.command(Command::Query(Query::CableIdentity));
        s.until(60, asks_identity);
        let log = s.take_log();
        never(&log, "SOP′ Soft_Reset", to_plug(Control(SOFT_RESET)));
    }
}

#[test]
fn a_cable_without_electronics_gets_no_vconn_in_a_data_reset() {
    let mut s = contract();
    s.control(DATA_RESET);
    s.until(260, to_sink(Control(DATA_RESET_COMPLETE)));
    never(&s.take_log(), "VCONN", |op| matches!(op, Op::Vconn(_)));
    still_ready(&mut s);
}

// 7.1.2: the DFP "shall ... be sourcing VCONN" afterwards, even if it has failed
// to do so before
#[test]
fn a_data_reset_brings_up_vconn_that_has_failed() {
    let port = port_100w();
    port.data_reset.set(true);
    port.vconn_error.set(Some(TxError::Discarded));
    let config = config_100w(CableConnection::Marked);
    let mut s = settled(port, config, SINK.with(CABLE_ACTIVE));
    s.take_log();
    s.control(DATA_RESET);
    s.until(15, to_sink(Control(ACCEPT)));
    s.advance(260);
    let log = s.take_log();
    no_reset(&log);
    assert_eq!(times(&log, |op| *op == Op::Vconn(true)).len(), 1);
    assert_eq!(events(&log), [STARTED, Event::VconnSource(true), DONE]);
    let on = at(&log, "VCONN on", |op| *op == Op::Vconn(true));
    let done = at(&log, "the end", to_sink(Control(DATA_RESET_COMPLETE)));
    assert!(on < done);
    // Only now can the source find out who the plug is.
    s.until(60, asks_identity);
}

// 9.2.6.1.3, 4.6: the UFP turns VCONN off, the DFP on again
#[test]
fn a_dfp_takes_over_vconn_in_a_data_reset() {
    let mut s = cabled(CABLE_ACTIVE);
    give_vconn(&mut s);
    s.take_log();
    s.control(DATA_RESET);
    s.until(15, to_sink(Control(ACCEPT)));
    s.advance(100);
    never(&s.take_log(), "VCONN before PS_RDY", |op| {
        matches!(op, Op::Vconn(_))
    });
    s.control(PS_RDY);
    s.poll();
    let ready = embassy_time::Instant::now().as_millis();
    s.advance(130);
    let log = s.take_log();
    let on = elapsed(&log, ready, |op| *op == Op::Vconn(true));
    assert!((10..=25).contains(&on), "{on}");
    assert_eq!(events(&log), [Event::VconnSource(true), DONE]);
    no_reset(&log);
    // It may give VCONN away again.
    give_vconn(&mut s);
}

// 8.6.1.2.1: the port that has VCONN now looks for the plug
#[test]
fn a_dfp_that_got_vconn_in_a_data_reset_discovers_the_cable() {
    for own in [true, false] {
        let port = Port::default();
        port.data_reset.set(true);
        port.plug_absent.set(true);
        let mut s = Session::new(port, marked());
        serve_until(&mut s, SINK, 500, "a contract", contracted);
        serve_until(&mut s, SINK, 100, "Discover Identity", asks_identity);
        give_vconn(&mut s);
        if own {
            s.command(Command::ResetData);
            s.until(60, to_sink(Control(DATA_RESET)));
            s.control(ACCEPT);
        } else {
            s.control(DATA_RESET);
            s.until(15, to_sink(Control(ACCEPT)));
        }
        s.advance(3);
        s.control(PS_RDY);
        s.until(260, to_sink(Control(DATA_RESET_COMPLETE)));
        s.until(200, asks_identity);
    }
}

// Only a UFP with VCONN has something to say after the Accept (§4.6). Its
// PS_RDY proves that a displaced Accept has arrived.
#[test]
fn a_displaced_accept_of_a_data_reset_counts_if_ps_rdy_follows() {
    for own_vconn in [true, false] {
        let mut s = cabled(CABLE_ACTIVE);
        if !own_vconn {
            give_vconn(&mut s);
        }
        s.take_log();
        let displaced = (Sop::Sop, ACCEPT, TxError::Discarded);
        s.fail.borrow_mut().push(displaced);
        s.control(DATA_RESET);
        s.until(15, to_sink(Control(ACCEPT)));
        s.control(PS_RDY);
        if own_vconn {
            fails(&mut s, 5);
        } else {
            s.until(260, to_sink(Control(DATA_RESET_COMPLETE)));
            no_reset(&s.take_log());
        }
    }
}

// 7.1.3: the port with Rp supplies VCONN after a Hard Reset
#[test]
fn a_hard_reset_brings_vconn_back() {
    let mut s = contract();
    give_vconn(&mut s);
    s.hard_reset();
    serve_until(&mut s, SINK, 2_500, "a contract", contracted);
    serve(&mut s, SINK, 100);
    // So nobody has to send PS_RDY first.
    s.control(DATA_RESET);
    s.until(260, to_sink(Control(DATA_RESET_COMPLETE)));
    still_ready(&mut s);
}

// 9.2.6.2
#[test]
fn a_ufp_turns_vconn_off_and_waits_for_the_dfp() {
    let mut s = cabled(CABLE_ACTIVE);
    become_ufp(&mut s);
    s.command(Command::ResetData);
    s.until(60, to_sink(Control(DATA_RESET)));
    s.take_log();
    s.control(ACCEPT);
    s.until(5, to_sink(Control(PS_RDY)));
    let log = s.take_log();
    let off = at(&log, "VCONN off", |op| *op == Op::Vconn(false));
    assert!(off <= at(&log, "PS_RDY", to_sink(Control(PS_RDY))));
    s.advance(300);
    s.control(DATA_RESET_COMPLETE);
    s.advance(5);
    let log = [log, s.take_log()].concat();
    let expected = [STARTED, Event::VconnSource(false), DONE];
    assert_eq!(events(&log), expected);
    no_reset(&log);

    // Without VCONN there is nothing to do but wait.
    s.control(DATA_RESET);
    s.until(15, to_sink(Control(ACCEPT)));
    s.advance(225);
    never(&s.take_log(), "PS_RDY", to_sink(Control(PS_RDY)));
    s.control(DATA_RESET_COMPLETE);
    s.advance(5);
    assert_eq!(events(&s.take_log()), [DONE]);
    s.control(GET_REVISION);
    s.until(15, to_sink(Data(REVISION)));
}

/// Run until the engine gives up, and return how long it took.
#[track_caller]
fn fails(s: &mut Session, limit: u64) -> u64 {
    let start = embassy_time::Instant::now().as_millis();
    while s.exit().is_none() {
        let now = embassy_time::Instant::now().as_millis();
        assert!(now - start <= limit, "still running after {limit} ms");
        s.advance(1);
    }
    assert!(matches!(s.exit(), Some(Error::DataResetFailed)));
    no_reset(&s.take_log());
    embassy_time::Instant::now().as_millis() - start
}

// 9.2.6: every timeout and protocol error leads to ErrorRecovery
#[test]
fn a_data_reset_that_stops_halfway_ends_the_run() {
    let own = |s: &mut Session| {
        s.command(Command::ResetData);
        s.until(60, to_sink(Control(DATA_RESET)));
    };
    let accepted = |s: &mut Session| {
        s.control(DATA_RESET);
        s.until(15, to_sink(Control(ACCEPT)));
    };
    // tSenderResponse, and what is no answer.
    let mut s = contract();
    own(&mut s);
    let took = fails(&mut s, 50);
    assert!(took >= 27, "{took}");
    drop(s);
    for answer in [REJECT, WAIT, GET_REVISION, SOFT_RESET] {
        let mut s = contract();
        own(&mut s);
        s.control(answer);
        fails(&mut s, 5);
    }
    // tVconnSourceDischarge
    let mut s = cabled(CABLE_ACTIVE);
    give_vconn(&mut s);
    accepted(&mut s);
    let took = fails(&mut s, 240);
    assert!(took >= 160, "{took}");
    drop(s);
    // Foreign traffic in between.
    let mut s = contract();
    accepted(&mut s);
    s.advance(20);
    s.control(GET_REVISION);
    fails(&mut s, 5);
    drop(s);
    // tDataResetFailUFP
    let mut s = contract();
    become_ufp(&mut s);
    accepted(&mut s);
    at(&s.take_log(), "PS_RDY", to_sink(Control(PS_RDY)));
    let took = fails(&mut s, 550);
    assert!(took >= 445, "{took}");
    drop(s);
    // tVCONNZero
    let mut s = cabled(CABLE_ACTIVE);
    s.vconn_ms.set(130);
    accepted(&mut s);
    fails(&mut s, 135);
}

#[test]
fn a_hard_reset_ends_a_data_reset() {
    for signaled in [true, false] {
        let mut s = cabled(CABLE_ACTIVE);
        s.control(DATA_RESET);
        s.until(15, to_sink(Control(ACCEPT)));
        s.advance(50);
        if signaled {
            s.hard_reset();
        } else {
            s.command(Command::HardReset);
        }
        s.until(5, |op| *op == Op::Event(Event::HardReset));
        s.sink_id.set(0);
        s.plug_id.set(0);
        serve_until(&mut s, SINK, 2_500, "a contract", contracted);
    }
}

/// VCONN may be on already when the reset interrupts its switch.
#[test]
fn a_hard_reset_while_vconn_returns_turns_it_off_again() {
    let mut s = cabled(CABLE_ACTIVE);
    s.control(DATA_RESET);
    s.until(150, |op| *op == Op::Vconn(false));
    s.vconn_error.set(Some(TxError::HardReset));
    s.until(30, |op| *op == Op::Event(Event::HardReset));
    s.until(300, |op| *op == Op::Vconn(false));
}

#[test]
fn a_port_without_data_reset_says_so() {
    let mut s = contract();
    s.data_reset.set(false);
    refused(&mut s, Command::ResetData);
    for kind in [DATA_RESET, DATA_RESET_COMPLETE] {
        s.control(kind);
        s.until(15, to_sink(Control(NOT_SUPPORTED)));
        s.take_log();
    }
    s.data_reset.set(true);
    s.command(Command::ResetData);
    s.until(60, to_sink(Control(DATA_RESET)));
    s.control(NOT_SUPPORTED);
    s.advance(5);
    let log = s.take_log();
    assert_eq!(events(&log), [Event::NotSupported]);
    no_reset(&log);
    still_ready(&mut s);
    // Nobody waits for this one.
    s.control(DATA_RESET_COMPLETE);
    s.until(15, to_sink(Control(SOFT_RESET)));
}

// 7.1.2: "USB4 Mode capable ports Shall support the Data_Reset Message"
#[test]
fn a_usb4_port_needs_data_reset() {
    for data_reset in [true, false] {
        let port = Port::default();
        port.data_reset.set(data_reset);
        let usb = UsbData::Usb4 {
            speed: Usb4Speed::Gen3,
            usb3: None,
        };
        port.identity.set(Some(PortIdentity {
            ufp: Some(UfpProduct::Hub(usb)),
            ..identity(DfpProduct::Hub(usb))
        }));
        let config = Config {
            usb_communications: true,
            ..config()
        };
        let s = Session::new(port, config);
        assert_eq!(s.exit().is_none(), data_reset);
    }
}
