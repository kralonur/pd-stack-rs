//! Alternate Modes and vendor messages of a source as DFP (§§8.2 to 8.7).

use super::*;
use pd_message::message::Objects;
use pd_message::vdm::{ModeKinds, SvidModes, UfpModes, UfpProduct};
use pd_source::ModeEvent::{
    Answer as Answered, Attention, AttentionSent, Entered, Exited, Failed, VendorMessageSent,
};
use pd_source::{
    AltMode, ModeCommand, ModeDecision, ModeError, ModeEvent, ModeTarget, SvidCommand, VdmAnswer,
    VendorMessage,
};

const SVID: u32 = 0x8087 << 16;
/// SVDM 2.1 for the first mode (Table 6.33).
const ENTER_MODE: u32 = SVID | 0xa904;
const EXIT_MODE: u32 = SVID | 0xa905;
const ATTENTION: u32 = SVID | 0xa906;
const STATUS_UPDATE: u32 = SVID | 0xa910;
// Command Type (bits 7..6).
const ACK: u32 = 1 << 6;
const NAK: u32 = 2 << 6;
const BUSY: u32 = 3 << 6;

const MODE: AltMode = AltMode {
    target: ModeTarget::Partner,
    svid: 0x8087,
    position: 1,
};

fn at(plug: CablePlug) -> AltMode {
    AltMode {
        target: ModeTarget::Cable(plug),
        ..MODE
    }
}

fn mode_events(log: &Log) -> Vec<ModeEvent> {
    let events = events(log).into_iter();
    events
        .filter_map(|event| match event {
            Event::Mode(event) => Some(event),
            _ => None,
        })
        .collect()
}

/// Start a mode command and return its VDM.
#[track_caller]
fn start(s: &mut Session, command: ModeCommand) -> Vec<u32> {
    s.take_log();
    s.command(Command::Mode(command));
    s.until(
        60,
        |op| matches!(op, Op::Tx(_, frame) if msg(frame) == Data(VDM)),
    );
    let log = s.take_log();
    let sent = log.iter().rev().find_map(|(_, op)| match op {
        Op::Tx(_, frame) => Some(words(frame)),
        _ => None,
    });
    sent.expect("a VDM")
}

/// Like `refused`, but takes no time.
#[track_caller]
fn refused_at_once(s: &mut Session, command: ModeCommand) {
    s.take_log();
    s.command(Command::Mode(command));
    s.poll();
    assert_eq!(events(&s.take_log()), [Event::InvalidCommand]);
}

/// The partner has one mode under one SVID, and it is active.
#[track_caller]
fn active() -> Session {
    let mut s = modal(DiscoveryTarget::Partner);
    let svid = one_svid(&mut s, DiscoveryTarget::Partner);
    assert_eq!(
        start(&mut s, ModeCommand::Enter(svid.enter(1))),
        [ENTER_MODE]
    );
    s.data(VDM, &[ENTER_MODE | ACK]);
    s.advance(5);
    assert_eq!(mode_events(&s.take_log()), [Entered(MODE)]);
    s
}

// 8.6.4, 9.2.24.1, 7.31.11.4
#[test]
fn a_mode_is_active_only_after_an_ack() {
    type Reaction<'a> = &'a dyn Fn(&Session);
    let answers: [(Reaction, ModeEvent); 6] = [
        (&|s| s.data(VDM, &[ENTER_MODE | ACK]), Entered(MODE)),
        (
            &|s| s.data(VDM, &[ENTER_MODE | NAK]),
            Failed(MODE, ModeError::Nak),
        ),
        (
            &|s| s.data(VDM, &[ENTER_MODE | BUSY]),
            Failed(MODE, ModeError::Busy),
        ),
        (
            &|s| s.control(NOT_SUPPORTED),
            Failed(MODE, ModeError::NotSupported),
        ),
        // The object position has to be the same (8.6.4).
        (
            &|s| s.data(VDM, &[(ENTER_MODE + 0x100) | ACK]),
            Failed(MODE, ModeError::Interrupted),
        ),
        // Figure 9.84, note 3: another message is served afterwards.
        (
            &|s| s.control(GET_REVISION),
            Failed(MODE, ModeError::Interrupted),
        ),
    ];
    for (answer, expected) in answers {
        let mut s = modal(DiscoveryTarget::Partner);
        let svid = one_svid(&mut s, DiscoveryTarget::Partner);
        let entry = svid.enter(1).with_vdo(0x1234_5678);
        let sent = start(&mut s, ModeCommand::Enter(entry));
        assert_eq!(sent, [ENTER_MODE, 0x1234_5678]);
        answer(&s);
        s.advance(10);
        let log = s.take_log();
        assert_eq!(mode_events(&log), [expected]);
        no_reset(&log);
        if expected == Failed(MODE, ModeError::Busy) {
            refused(&mut s, Command::Mode(ModeCommand::Enter(entry)));
            s.advance(50);
            start(&mut s, ModeCommand::Enter(entry));
            s.data(VDM, &[ENTER_MODE | ACK]);
            s.advance(5);
        }
        if expected == Failed(MODE, ModeError::NotSupported) {
            s.advance(100);
        }
        let entered = matches!(expected, Entered(_) | Failed(_, ModeError::Busy));
        s.take_log();
        if entered {
            // It cannot be entered twice, nor can the data roles change.
            // It is active already, so the pins have to stay.
            refused_at_once(&mut s, ModeCommand::Enter(entry));
            refused(&mut s, Command::SwapDataRole);
        } else {
            // The partner may have entered it anyway.
            start(&mut s, ModeCommand::Exit(MODE));
            s.data(VDM, &[EXIT_MODE | NAK]);
            s.advance(5);
            assert_eq!(mode_events(&s.take_log()), [Exited(MODE)]);
        }
        still_ready(&mut s);
    }
}

// tVDMWaitModeEntry and tVDMWaitModeExit: 40 to 50 ms
#[test]
fn silence_ends_a_mode_request_after_40_to_50_ms() {
    let mut s = modal(DiscoveryTarget::Partner);
    let svid = one_svid(&mut s, DiscoveryTarget::Partner);
    start(&mut s, ModeCommand::Enter(svid.enter(1)));
    s.advance(39);
    assert_eq!(mode_events(&s.take_log()), []);
    s.advance(11);
    let expected = [Failed(MODE, ModeError::Timeout)];
    assert_eq!(mode_events(&s.take_log()), expected);
    still_ready(&mut s);
    drop(s);

    let mut s = active();
    start(&mut s, ModeCommand::Exit(MODE));
    s.advance(39);
    assert_eq!(mode_events(&s.take_log()), []);
    s.advance(11);
    assert_eq!(mode_events(&s.take_log()), [Exited(MODE)]);
    still_ready(&mut s);
}

// 8.6.5, 9.2.24.2.1: whatever the answer, the mode is over
#[test]
fn a_mode_ends_with_every_answer_to_exit_mode() {
    for (command, request) in [
        (ModeCommand::Exit(MODE), EXIT_MODE),
        // 111b names all modes.
        (ModeCommand::ExitAll(ModeTarget::Partner), SVID | 0xaf05),
    ] {
        for answer in [ACK, NAK, BUSY] {
            let mut s = active();
            assert_eq!(start(&mut s, command), [request]);
            s.data(VDM, &[request | answer]);
            s.advance(5);
            let log = s.take_log();
            assert_eq!(mode_events(&log), [Exited(MODE)]);
            no_reset(&log);
            let all = ModeCommand::ExitAll(ModeTarget::Partner);
            refused(&mut s, Command::Mode(all));
        }
    }
}

// The ACK proves that the request has arrived, even without its GoodCRC.
#[test]
fn an_ack_counts_without_goodcrc() {
    for error in [TxError::Discarded, TxError::NoGoodCrc] {
        let mut s = modal(DiscoveryTarget::Partner);
        let svid = one_svid(&mut s, DiscoveryTarget::Partner);
        s.tx_error.set(Some(error));
        start(&mut s, ModeCommand::Enter(svid.enter(1)));
        s.data(VDM, &[ENTER_MODE | ACK]);
        s.advance(5);
        let log = s.take_log();
        assert_eq!(mode_events(&log), [Entered(MODE)]);
        no_reset(&log);
    }
}

// Table 6.33: commands 16 to 31 belong to the SVID
#[test]
fn svid_commands_work_in_an_active_mode() {
    let vdos = |words: &[u32]| VdmAnswer::Ack(Objects::new(words).unwrap());
    let command = SvidCommand::new(MODE, 16, &[7]).unwrap();
    assert_eq!(SvidCommand::new(MODE, 15, &[]), None);
    assert_eq!(SvidCommand::new(MODE, 32, &[]), None);
    assert_eq!(SvidCommand::new(MODE, 16, &[0; 7]), None);
    for (reply, expected) in [
        (vec![STATUS_UPDATE | ACK, 8, 9], vdos(&[8, 9])),
        (vec![STATUS_UPDATE | NAK], VdmAnswer::Nak),
        (vec![STATUS_UPDATE | BUSY], VdmAnswer::Busy),
    ] {
        let mut s = active();
        let sent = start(&mut s, ModeCommand::Svid(command));
        assert_eq!(sent, [STATUS_UPDATE, 7]);
        s.data(VDM, &reply);
        s.advance(5);
        let log = s.take_log();
        assert_eq!(mode_events(&log), [Answered(MODE, 16, expected)]);
        no_reset(&log);
    }
    let mut s = active();
    start(&mut s, ModeCommand::Svid(command));
    s.control(NOT_SUPPORTED);
    s.advance(5);
    assert_eq!(events(&s.take_log()), [Event::NotSupported]);
    s.advance(100);
    start(&mut s, ModeCommand::Svid(command));
    s.advance(50);
    assert_eq!(events(&s.take_log()), [Event::QueryTimeout]);
    drop(s);
    refused(&mut contract(), Command::Mode(ModeCommand::Svid(command)));
}

// tAMSRepeat, 7.4.5
#[test]
fn a_mode_request_is_not_repeated_within_100_ms_after_not_supported() {
    let svid_command = SvidCommand::new(MODE, 16, &[]).unwrap();
    for case in 0..3 {
        let (mut s, command) = if case == 0 {
            let mut s = modal(DiscoveryTarget::Partner);
            let svid = one_svid(&mut s, DiscoveryTarget::Partner);
            (s, ModeCommand::Enter(svid.enter(1)))
        } else {
            let commands = [ModeCommand::Svid(svid_command), ModeCommand::Exit(MODE)];
            (active(), commands[case - 1])
        };
        start(&mut s, command);
        s.control(NOT_SUPPORTED);
        s.poll();
        let refused = embassy_time::Instant::now().as_millis();
        s.command(Command::Mode(command));
        let again = s.until(300, to_sink(Data(VDM)));
        assert!(again - refused >= 100, "{command:?}");
    }
}

// Table 7.1, 9.2.5.1.1: in PD 3.x only the answer may follow a request
#[test]
fn another_message_during_a_vdm_exchange_is_a_protocol_error() {
    let command = SvidCommand::new(MODE, 16, &[]).unwrap();
    let svid = Command::Mode(ModeCommand::Svid(command));
    let exit = Command::Mode(ModeCommand::Exit(MODE));
    for command in [svid, exit, Command::Query(Query::Identity)] {
        let mut s = active();
        s.command(command);
        s.until(60, to_sink(Data(VDM)));
        s.take_log();
        s.control(GET_REVISION);
        s.until(15, to_sink(Control(SOFT_RESET)));
        never(&s.take_log(), "Revision", to_sink(Data(REVISION)));
    }
}

/// The answer to a vendor message comes when the sink is done with it, maybe just
/// when the source has asked something else. That one still gets its answer.
#[test]
fn a_vendor_message_may_cross_another_exchange() {
    let command = SvidCommand::new(MODE, 16, &[]).unwrap();
    let asked = VendorMessage::new(MODE.svid, 1, &[]).unwrap();
    let answer = VendorMessage::new(MODE.svid, 2, &[9]).unwrap();
    let crossing = Event::Mode(ModeEvent::VendorMessage(ModeTarget::Partner, answer));
    let status_ack = [STATUS_UPDATE | ACK];
    let identity_ack = [0xff00_a841, 0x5440_1234, 0, 0];
    let cases: [(Command, u8, &[u32]); 7] = [
        (Command::Mode(ModeCommand::Svid(command)), VDM, &status_ack),
        (
            Command::Mode(ModeCommand::Exit(MODE)),
            VDM,
            &[EXIT_MODE | ACK],
        ),
        (Command::Query(Query::Identity), VDM, &identity_ack),
        (Command::Query(Query::Revision), REVISION, &[0x3310_0000]),
        (Command::SwapVconn, ACCEPT, &[]),
        (Command::SwapVconn, WAIT, &[]),
        (Command::UpdateOffer, REQUEST, &[SINK.spr]),
    ];
    for (command, kind, objects) in cases {
        let mut s = active();
        start(&mut s, ModeCommand::Vendor(ModeTarget::Partner, asked));
        s.advance(1);
        s.offer.set(Offer::new(&spr_100w()[..1], &[]).unwrap());
        s.take_log();
        s.command(command);
        s.until(60, |op| matches!(op, Op::Tx(..)));
        s.data(VDM, &[SVID | 2, 9]);
        s.advance(5);
        let log = s.take_log();
        assert!(!events(&log).contains(&crossing), "{command:?}: too early");
        match objects {
            [] => s.control(kind),
            _ => s.data(kind, objects),
        }
        if kind == ACCEPT {
            // Now the sink supplies VCONN.
            s.control(PS_RDY);
        }
        s.advance(300);
        let log = s.take_log();
        no_reset(&log);
        let events = events(&log);
        if command == Command::Mode(ModeCommand::Exit(MODE)) {
            assert_eq!(events, [crossing, Event::Mode(Exited(MODE))]);
        } else {
            assert!(events.contains(&crossing), "{command:?}: {events:?}");
            assert!(events.len() > 1, "{command:?}: {events:?}");
        }
        never(&log, "a refusal", to_sink(Control(NOT_SUPPORTED)));
        assert!(!events.contains(&Event::QueryTimeout), "{command:?}");
    }
}

#[test]
fn two_answers_that_cross_an_exchange_stay_in_order() {
    let mut s = active();
    let asked = VendorMessage::new(MODE.svid, 1, &[]).unwrap();
    for _ in 0..2 {
        start(&mut s, ModeCommand::Vendor(ModeTarget::Partner, asked));
        s.advance(1);
    }
    s.command(Command::Query(Query::Revision));
    s.until(60, to_sink(Control(GET_REVISION)));
    s.take_log();
    for number in [2, 3] {
        s.data(VDM, &[SVID | number, 9]);
        s.advance(1);
    }
    // They do not end the exchange.
    s.data(REVISION, &[0x3310_0000]);
    s.advance(5);
    let answer = |number| {
        let message = VendorMessage::new(MODE.svid, number, &[9]).unwrap();
        ModeEvent::VendorMessage(ModeTarget::Partner, message)
    };
    let log = s.take_log();
    assert_eq!(mode_events(&log), [answer(2), answer(3)]);
    assert!(
        events(&log)
            .iter()
            .any(|e| matches!(e, Event::Reply(Reply::Revision(_))))
    );
    still_ready(&mut s);
    // Attention needs no answer anyway.
    s.command(Command::Query(Query::Revision));
    s.until(60, to_sink(Control(GET_REVISION)));
    s.take_log();
    s.data(VDM, &[ATTENTION]);
    s.data(VDM, &[SVID | 4, 9]);
    s.data(REVISION, &[0x3310_0000]);
    s.advance(5);
    let expected = [Attention(MODE, None), answer(4)];
    assert_eq!(mode_events(&s.take_log()), expected);
    // Nor do they outlive their mode.
    start(&mut s, ModeCommand::Exit(MODE));
    s.take_log();
    for number in [2, 3] {
        s.data(VDM, &[SVID | number, 9]);
        s.advance(1);
    }
    s.data(VDM, &[EXIT_MODE | ACK]);
    s.advance(40);
    let log = s.take_log();
    let expected = [answer(2), answer(3), Exited(MODE)];
    assert_eq!(mode_events(&log), expected);
    drop(s);
    let mut s = active();
    start(&mut s, ModeCommand::Exit(MODE));
    s.data(VDM, &[ATTENTION]);
    s.data(VDM, &[EXIT_MODE | ACK]);
    s.advance(5);
    let expected = [Attention(MODE, None), Exited(MODE)];
    assert_eq!(mode_events(&s.take_log()), expected);
    never(&log, "a refusal", to_sink(Control(NOT_SUPPORTED)));
}

/// A PD 2.0 sink with a mode, and what the source has found out about it.
fn legacy_modal() -> (Session, ModeCommand) {
    let mut s = pd2_contract();
    for (query, answer) in [
        (Query::Identity, vec![0xff00_8041, 0x5440_1234, 0, 0]),
        (
            Query::Svids(DiscoveryTarget::Partner),
            vec![0xff00_8042, 0x8087_0000],
        ),
    ] {
        s.command(Command::Query(query));
        s.until(60, to_sink(Data(VDM)));
        s.take_log();
        s.data(VDM, &answer);
        s.advance(5);
    }
    let events = events(&s.take_log());
    let [Event::Reply(Reply::Svids(page))] = events[..] else {
        panic!("{events:?}")
    };
    let svid = page.iter().next().unwrap();
    (s, ModeCommand::Enter(svid.enter(1)))
}

/// SVDM 1.0.
const LEGACY: u32 = 0x8000;

// PD 2.0 6.4.4.2, 8.3.3.9.6.1, Table 6-19
#[test]
fn a_pd_2_source_follows_the_mode_rules_of_pd_2() {
    let version = |word: u32| word & !0xffff_u32 | LEGACY | word & 0x7ff;
    let (enter, exit) = (version(ENTER_MODE), version(EXIT_MODE));
    let command = SvidCommand::new(MODE, 16, &[]).unwrap();
    for answer in [None, Some(BUSY), Some(NAK), Some(ACK)] {
        let (mut s, entry) = legacy_modal();
        assert_eq!(start(&mut s, entry), [enter]);
        s.data(VDM, &[enter | ACK]);
        s.advance(5);
        // Only a UFP asks for attention.
        refused(&mut s, Command::Mode(ModeCommand::Attention(MODE, None)));
        // And only a UFP answers questions.
        let question = version(u32::from(MODE.svid) << 16 | 1 << 8 | 16);
        s.take_log();
        s.data(VDM, &[question]);
        s.until(15, to_sink(Data(VDM)));
        let sent = frames(&s.take_log(), Sop::Sop);
        assert_eq!(words(&sent[0]), [question | NAK]);
        // The partner may interrupt any VDM exchange.
        start(&mut s, ModeCommand::Svid(command));
        s.take_log();
        s.control(GET_SINK_CAP);
        s.until(15, to_sink(Control(REJECT)));
        assert_eq!(events(&s.take_log()), [Event::Interrupted]);
        assert_eq!(start(&mut s, ModeCommand::Exit(MODE)), [exit]);
        if let Some(answer) = answer {
            s.data(VDM, &[exit | answer]);
        }
        s.advance(50);
        let log = s.take_log();
        assert_eq!(mode_events(&log), [Exited(MODE)]);
        // Without ACK or NAK nobody knows in which state the partner is.
        let reset = log.iter().any(|(_, op)| *op == Op::HardReset);
        assert_eq!(reset, matches!(answer, None | Some(BUSY)), "{answer:?}");
    }
}

// Tables 6.1 and 6.33, PD 2.0 6.4.4.2.3: the version fits the revision of the
// message, also in the first message after the contract
#[test]
fn a_plug_gets_no_newer_vdm_than_the_partner_allows() {
    for early in [true, false] {
        let port = Port::default();
        port.revision.set(0b01);
        port.plug_absent.set(!early);
        let mut s = Session::new(port, marked());
        let peers = SINK.with(CABLE_ACTIVE);
        serve_until(&mut s, peers, 900, "a contract", contracted);
        s.plug_absent.set(false);
        s.take_log();
        if early {
            serve(&mut s, peers, 100);
            refused(&mut s, Command::Query(Query::CableRevision));
            s.command(Command::Query(Query::Svids(DiscoveryTarget::Cable)));
        }
        s.until(200, to_plug(Data(VDM)));
        let log = s.take_log();
        let sent = log.iter().rev().find_map(|(_, op)| match op {
            Op::Tx(Sop::SopPrime, frame) => Some(frame.clone()),
            _ => None,
        });
        let sent = sent.unwrap();
        assert_eq!(sent[0] >> 6, 0b01, "Revision 2.0");
        assert_eq!(words(&sent)[0] >> 11 & 0b1111, 0, "SVDM version 1.0");
    }
}

// tVDMBusy, 7.31.11.4
#[test]
fn a_busy_partner_gets_no_mode_request_for_50_ms() {
    let mut s = modal(DiscoveryTarget::Partner);
    let svid = one_svid(&mut s, DiscoveryTarget::Partner);
    start(&mut s, ModeCommand::Enter(svid.enter(1)));
    s.data(VDM, &[ENTER_MODE | ACK]);
    s.advance(5);
    let command = SvidCommand::new(MODE, 16, &[]).unwrap();
    start(&mut s, ModeCommand::Svid(command));
    s.data(VDM, &[STATUS_UPDATE | BUSY]);
    s.advance(5);
    // Neither the same request nor another one.
    refused_at_once(&mut s, ModeCommand::Svid(command));
    let second = ModeCommand::Enter(svid.enter(2));
    refused(&mut s, Command::Mode(second));
    s.advance(50);
    assert_eq!(start(&mut s, second), [ENTER_MODE + 0x100]);
}

// 6.4.12.2: up to six objects after the header
#[test]
fn six_vdos_fit_into_every_message() {
    let six = [1, 2, 3, 4, 5, 6];
    let whole = |header: u32| [[header].as_slice(), &six].concat();
    let mut s = active();
    let command = SvidCommand::new(MODE, 16, &six).unwrap();
    let sent = start(&mut s, ModeCommand::Svid(command));
    assert_eq!(sent, whole(STATUS_UPDATE));
    s.data(VDM, &whole(STATUS_UPDATE | ACK));
    s.advance(5);
    let answer = VdmAnswer::Ack(Objects::new(&six).unwrap());
    let expected = [Answered(MODE, 16, answer)];
    assert_eq!(mode_events(&s.take_log()), expected);

    let message = VendorMessage::new(0x8087, 1, &six).unwrap();
    assert_eq!(message.vdos(), six);
    let command = ModeCommand::Vendor(ModeTarget::Partner, message);
    s.command(Command::Mode(command));
    s.advance(60);
    let log = s.take_log();
    let sent = VendorMessageSent(ModeTarget::Partner);
    assert_eq!(mode_events(&log), [sent]);
    assert_eq!(words(&frames(&log, Sop::Sop)[0]), whole(0x8087_0001));
}

// 9.2.6: a Data Reset ends what is known about the partner. 8.5: so does the
// time as UFP, in which the partner may have changed.
#[test]
fn old_svids_end_with_a_data_reset_and_a_data_role_swap() {
    for swap in [false, true] {
        let mut s = modal(DiscoveryTarget::Partner);
        let svid = one_svid(&mut s, DiscoveryTarget::Partner);
        if swap {
            become_ufp(&mut s);
            s.command(Command::SwapDataRole);
            s.until(160, to_sink(Control(DR_SWAP)));
            s.control(ACCEPT);
            s.advance(5);
            s.sink_dfp.set(false);
        } else {
            s.data_reset.set(true);
            s.control(14); // Data_Reset
            s.until(15, to_sink(Control(ACCEPT)));
            s.advance(260);
        }
        no_reset(&s.take_log());
        refused(&mut s, Command::Mode(ModeCommand::Enter(svid.enter(1))));
        still_ready(&mut s);
    }
}

// 8.6.6: no answer, in either direction
#[test]
fn attention_goes_both_ways_without_an_answer() {
    let mut s = active();
    s.data(VDM, &[ATTENTION, 0x55]);
    s.data(VDM, &[ATTENTION]);
    s.data(VDM, &[ATTENTION + 0x100]); // not active
    s.data(VDM, &[ATTENTION & 0xffff | 0x1234_0000]); // unknown
    s.advance(30);
    let log = s.take_log();
    let expected = [Attention(MODE, Some(0x55)), Attention(MODE, None)];
    assert_eq!(mode_events(&log), expected);
    never(&log, "an answer to Attention", to_sink(Data(VDM)));

    let sent = start(&mut s, ModeCommand::Attention(MODE, Some(3)));
    assert_eq!(sent, [ATTENTION, 3]);
    s.advance(5);
    s.control(GET_REVISION);
    s.until(15, to_sink(Data(REVISION)));
    drop(s);

    let mut s = active();
    s.command(Command::Mode(ModeCommand::Attention(MODE, None)));
    s.advance(30);
    assert_eq!(mode_events(&s.take_log()), [AttentionSent(MODE)]);
    let second = AltMode {
        position: 2,
        ..MODE
    };
    let inactive = ModeCommand::Attention(second, None);
    refused(&mut s, Command::Mode(inactive));
}

// 7.12.1, 8.7.3
#[test]
fn a_data_role_swap_with_an_active_mode_is_reset() {
    let mut s = active();
    s.accept_data.set(true);
    s.control(DR_SWAP);
    s.until(15, |op| *op == Op::HardReset);
    s.advance(5);
    let log = s.take_log();
    assert_eq!(events(&log), [Event::HardReset, Event::Mode(Exited(MODE))]);
}

#[test]
fn a_mode_outlives_a_soft_reset_but_no_hard_reset() {
    let mut s = active();
    s.control(SOFT_RESET);
    s.sink_id.set(0);
    serve(&mut s, SINK, 100);
    assert_eq!(mode_events(&s.take_log()), []);
    start(&mut s, ModeCommand::Exit(MODE));
    drop(s);

    let mut s = active();
    s.hard_reset();
    s.advance(5);
    assert_eq!(mode_events(&s.take_log()), [Exited(MODE)]);
}

// 8.4: only a DFP, and only for an active mode
#[test]
fn vendor_messages_need_an_active_mode() {
    assert_eq!(VendorMessage::new(1, 0x8000, &[]), None);
    assert_eq!(VendorMessage::new(1, 0, &[0; 7]), None);
    let message = VendorMessage::new(0x8087, 0x7abc, &[5]).unwrap();
    assert_eq!((message.svid(), message.data()), (0x8087, 0x7abc));
    assert_eq!(message.vdos(), [5]);
    let command = ModeCommand::Vendor(ModeTarget::Partner, message);
    refused(&mut contract(), Command::Mode(command));

    let mut s = active();
    let other = VendorMessage::new(0x1234, 0, &[]).unwrap();
    let other = ModeCommand::Vendor(ModeTarget::Partner, other);
    refused(&mut s, Command::Mode(other));
    assert_eq!(start(&mut s, command), [0x8087_7abc, 5]);
    s.data(VDM, &[0x8087_0001, 6]);
    s.advance(5);
    let answer = VendorMessage::new(0x8087, 1, &[6]).unwrap();
    let log = s.take_log();
    let expected = ModeEvent::VendorMessage(ModeTarget::Partner, answer);
    assert_eq!(mode_events(&log).last(), Some(&expected));
    // A vendor ID that no active mode uses is still unsupported.
    s.data(VDM, &[0x1234_0000]);
    s.until(15, to_sink(Control(NOT_SUPPORTED)));
}

// ---- Modes of the cable, 8.7.2 ----

/// Let a plug answer modes and Soft_Reset at once. Returns the VDMs it got and
/// the events.
fn plug_answers(s: &mut Session, sop: Sop, answer: u32) -> (Vec<Vec<u32>>, Vec<Event>) {
    let mut sent = Vec::new();
    let mut events = Vec::new();
    let mut far_id = 0;
    for _ in 0..120 {
        s.advance(1);
        for (_, op) in s.take_log() {
            match op {
                Op::Tx(on, frame) if on == sop => {
                    let (kind, objects) = match msg(&frame) {
                        Control(SOFT_RESET) => {
                            far_id = 0;
                            (ACCEPT, vec![])
                        }
                        _ => {
                            sent.push(words(&frame));
                            (VDM, vec![words(&frame)[0] | answer])
                        }
                    };
                    if sop == Sop::SopPrime {
                        s.plug(kind, &objects);
                        continue;
                    }
                    let mut reply = vec![0x80 | kind, 1 | far_id << 1 | (objects.len() as u8) << 4];
                    reply.extend(objects.iter().flat_map(|o| o.to_le_bytes()));
                    far_id += 1;
                    s.raw(sop, &reply);
                }
                Op::Event(event) => events.push(event),
                _ => {}
            }
        }
    }
    (sent, events)
}

#[test]
fn both_plugs_enter_and_exit_modes() {
    for (plug, sop) in [
        (CablePlug::Near, Sop::SopPrime),
        (CablePlug::Far, Sop::SopDoublePrime),
    ] {
        let mut s = modal(DiscoveryTarget::Cable);
        let svid = one_svid(&mut s, DiscoveryTarget::Cable);
        s.take_log();
        let enter = Command::Mode(ModeCommand::Enter(svid.enter(1).at(plug)));
        s.command(enter);
        let (sent, events) = plug_answers(&mut s, sop, ACK);
        assert_eq!(sent, [[ENTER_MODE]]);
        assert_eq!(events, [Event::Mode(Entered(at(plug)))]);

        // 7.12.1: exit the cable's modes before accepting a DR_Swap.
        refused(&mut s, Command::SwapDataRole);
        s.accept_data.set(true);
        s.control(DR_SWAP);
        s.until(15, to_sink(Control(WAIT)));
        s.take_log();

        s.command(Command::Mode(ModeCommand::Exit(at(plug))));
        let (sent, events) = plug_answers(&mut s, sop, ACK);
        assert_eq!(sent, [[EXIT_MODE]]);
        assert_eq!(events, [Event::Mode(Exited(at(plug)))]);
        s.control(DR_SWAP);
        s.until(15, to_sink(Control(ACCEPT)));
    }
}

#[test]
fn a_plug_may_refuse_or_ignore_a_mode() {
    let near = at(CablePlug::Near);
    for (answer, error) in [(NAK, ModeError::Nak), (BUSY, ModeError::Busy)] {
        let mut s = modal(DiscoveryTarget::Cable);
        let svid = one_svid(&mut s, DiscoveryTarget::Cable);
        s.take_log();
        s.command(Command::Mode(ModeCommand::Enter(svid.enter(1))));
        let (sent, events) = plug_answers(&mut s, Sop::SopPrime, answer);
        assert_eq!(sent, [[ENTER_MODE]]);
        assert_eq!(events, [Event::Mode(Failed(near, error))]);
        still_ready(&mut s);
    }
    let mut s = modal(DiscoveryTarget::Cable);
    let svid = one_svid(&mut s, DiscoveryTarget::Cable);
    start(&mut s, ModeCommand::Enter(svid.enter(1)));
    s.advance(50);
    let log = s.take_log();
    assert_eq!(mode_events(&log), [Failed(near, ModeError::Timeout)]);
    no_reset(&log);
    drop(s);

    let mut s = modal(DiscoveryTarget::Cable);
    let svid = one_svid(&mut s, DiscoveryTarget::Cable);
    start(&mut s, ModeCommand::Enter(svid.enter(1)));
    s.plug(NOT_SUPPORTED, &[]);
    s.advance(5);
    let log = s.take_log();
    assert_eq!(mode_events(&log), [Failed(near, ModeError::NotSupported)]);
    no_reset(&log);
    drop(s);

    // After nonsense the plug has to be synchronized first, but is gone.
    let mut s = modal(DiscoveryTarget::Cable);
    let svid = one_svid(&mut s, DiscoveryTarget::Cable);
    s.payload.set(&[1]);
    let target = ModeTarget::Cable(CablePlug::Near);
    let kind = pd_source::PayloadKind::FirmwareUpdateRequest;
    s.command(Command::SendPayload(target, kind));
    s.until(60, to_plug(Extended(FIRMWARE_UPDATE_REQUEST)));
    s.plug(ACCEPT, &[]);
    s.advance(30);
    s.take_log();
    s.plug_absent.set(true);
    s.command(Command::Mode(ModeCommand::Enter(svid.enter(1))));
    s.until(60, to_plug(Control(SOFT_RESET)));
    s.advance(5);
    let log = s.take_log();
    never(&log, "Enter Mode", to_plug(Data(VDM)));
    at_least(&log, Event::Interrupted);
    let expected = Failed(near, ModeError::Interrupted);
    assert_eq!(mode_events(&log), [expected]);
}

#[track_caller]
fn at_least(log: &Log, event: Event) {
    assert!(events(log).contains(&event), "no {event:?}: {log:?}");
}

/// A command that the sink was faster than is repeated, unless another one
/// waits already. The application has to know that then.
#[test]
fn a_command_that_cannot_be_repeated_is_reported() {
    let mut s = contract();
    s.payload.set(&[1]);
    let kind = pd_source::PayloadKind::SecurityRequest;
    s.command(Command::SendPayload(ModeTarget::Partner, kind));
    s.advance(3);
    s.command(Command::Query(Query::Revision));
    s.poll();
    s.control(GET_REVISION);
    s.until(15, to_sink(Data(REVISION)));
    let failed = Event::PayloadFailed(ModeTarget::Partner, kind);
    assert_eq!(events(&s.take_log()), [Event::Interrupted, failed]);
    s.until(60, to_sink(Control(GET_REVISION)));
    drop(s);

    for second in [false, true] {
        let mut s = modal(DiscoveryTarget::Partner);
        let svid = one_svid(&mut s, DiscoveryTarget::Partner);
        s.take_log();
        s.command(Command::Mode(ModeCommand::Enter(svid.enter(1))));
        s.advance(3); // SinkTxNG, but too early to send
        if second {
            s.command(Command::Query(Query::Revision));
            s.poll();
        }
        s.control(GET_REVISION);
        s.until(15, to_sink(Data(REVISION)));
        let log = s.take_log();
        if second {
            let failed = Failed(MODE, ModeError::Interrupted);
            assert_eq!(mode_events(&log), [failed]);
            at_least(&log, Event::Interrupted);
            s.until(60, to_sink(Control(GET_REVISION)));
        } else {
            assert_eq!(events(&log), []);
            s.until(60, to_sink(Data(VDM)));
        }
    }
}

// 7.1.4, 8.7.3
#[test]
fn a_cable_reset_ends_the_modes_of_the_plugs() {
    let mut s = modal(DiscoveryTarget::Cable);
    let svid = one_svid(&mut s, DiscoveryTarget::Cable);
    s.take_log();
    s.command(Command::Mode(ModeCommand::Enter(svid.enter(1))));
    plug_answers(&mut s, Sop::SopPrime, ACK);
    s.plug_absent.set(true);
    s.command(Command::Query(Query::CableManufacturerInfo));
    s.until(100, |op| *op == Op::CableReset);
    s.advance(5);
    let log = s.take_log();
    assert_eq!(mode_events(&log), [Exited(at(CablePlug::Near))]);
    never(&log, "Hard Reset", |op| *op == Op::HardReset);
}

// 8.4: a plug's answer is only heard right after the request
#[test]
fn vendor_messages_reach_a_plug() {
    let mut s = modal(DiscoveryTarget::Cable);
    let svid = one_svid(&mut s, DiscoveryTarget::Cable);
    s.take_log();
    s.command(Command::Mode(ModeCommand::Enter(svid.enter(1))));
    plug_answers(&mut s, Sop::SopPrime, ACK);
    let target = ModeTarget::Cable(CablePlug::Near);
    let message = VendorMessage::new(0x8087, 1, &[]).unwrap();
    let command = Command::Mode(ModeCommand::Vendor(target, message));
    for answers in [true, false] {
        s.take_log();
        s.command(command);
        s.until(60, to_plug(Data(VDM)));
        if answers {
            s.plug(VDM, &[0x8087_0002, 9]);
        }
        s.advance(40);
        let log = s.take_log();
        let reply = VendorMessage::new(0x8087, 2, &[9]).unwrap();
        let mut expected = vec![VendorMessageSent(target)];
        expected.extend(answers.then_some(ModeEvent::VendorMessage(target, reply)));
        assert_eq!(mode_events(&log), expected);
        no_reset(&log);
    }
    // Somebody else's message is no answer.
    s.command(command);
    s.until(60, to_plug(Data(VDM)));
    s.plug(VDM, &[0x1234_0002, 9]);
    s.advance(40);
    assert_eq!(mode_events(&s.take_log()), [VendorMessageSent(target)]);
}

// ---- The source as UFP, after a data role swap ----

const LOCAL: SvidModes = SvidModes {
    svid: 0x8087,
    vdos: &[0x11, 0x22],
};

fn dual_role() -> Session {
    let mut port = Port::default();
    port.modes = vec![LOCAL];
    port.identity.set(Some(PortIdentity {
        ufp: Some(UfpProduct::Peripheral(UsbData::Usb2)),
        ufp_modes: UfpModes {
            kinds: ModeKinds {
                other: true,
                ..ModeKinds::NONE
            },
            ..UfpModes::default()
        },
        ..identity(DfpProduct::Host(UsbData::Usb2))
    }));
    let config = Config {
        usb_communications: true,
        dual_role_data: true,
        ..config()
    };
    settled(port, config, SINK)
}

#[test]
fn a_source_is_the_responder_only_as_ufp() {
    let mut s = dual_role();
    s.mode_decision.set(ModeDecision::Entered);
    let ask = |s: &mut Session, request: u32| {
        s.take_log();
        s.data(VDM, &[request]);
        s.until(25, to_sink(Data(VDM)));
        s.advance(1);
        let log = s.take_log();
        let sent = log.iter().find_map(|(_, op)| match op {
            Op::Tx(Sop::Sop, frame) => Some(words(frame)),
            _ => None,
        });
        (sent.unwrap(), mode_events(&log))
    };
    // Discovery works in either role, entry does not (8.5).
    assert_eq!(ask(&mut s, 0xff00_a802).0, [0xff00_a842, SVID]);
    assert_eq!(ask(&mut s, SVID | 0xa803).0, [SVID | 0xa843, 0x11, 0x22]);
    assert_eq!(ask(&mut s, ENTER_MODE), (vec![ENTER_MODE | NAK], vec![]));
    become_ufp(&mut s);
    let entered = (vec![ENTER_MODE | ACK], vec![Entered(MODE)]);
    assert_eq!(ask(&mut s, ENTER_MODE), entered);
    let exited = (vec![EXIT_MODE | ACK], vec![Exited(MODE)]);
    assert_eq!(ask(&mut s, EXIT_MODE), exited);

    // The ACK means that the pins are safe (§8.6.5).
    assert_eq!(ask(&mut s, ENTER_MODE), entered);
    s.pins_ms.set(8);
    s.data(VDM, &[EXIT_MODE]);
    s.advance(7);
    never(&s.take_log(), "an early ACK", to_sink(Data(VDM)));
    s.until(5, to_sink(Data(VDM)));
}

// PD 2.0 V1.3, Table 6-41: in this revision only the UFP answers
#[test]
fn a_dfp_describes_no_modes_in_revision_2() {
    let mut s = dual_role();
    s.hard_reset();
    s.revision.set(0b01);
    let log = serve(&mut s, SINK, 2_500);
    at_least_one_contract(&log);
    let acks = |s: &mut Session| {
        s.take_log();
        let mut acks = 0;
        // SVDM 1.0: Discover SVIDs and Discover Modes
        for request in [0xff00_8002, SVID | 0x8003] {
            s.data(VDM, &[request]);
            s.advance(30);
            let sent = frames(&s.take_log(), Sop::Sop);
            let ack = |frame: &Vec<u8>| words(frame).first() == Some(&(request | ACK));
            acks += sent.iter().filter(|frame| ack(frame)).count();
        }
        acks
    };
    assert_eq!(acks(&mut s), 0);
    become_ufp(&mut s);
    assert_eq!(acks(&mut s), 2);
}

fn at_least_one_contract(log: &Log) {
    super::at(log, "a contract", contracted);
}

// 6.4.12.3.1, B26; Table 6.36
#[test]
fn modes_and_identity_must_describe_the_port() {
    let modal = |both: bool| PortIdentity {
        ufp: both.then_some(UfpProduct::Peripheral(UsbData::Usb2)),
        ufp_modes: UfpModes {
            kinds: ModeKinds {
                other: both,
                ..ModeKinds::NONE
            },
            ..UfpModes::default()
        },
        ..identity(DfpProduct::Host(UsbData::Usb2))
    };
    for (identity, modes, dual_role_data, valid) in [
        (Some(modal(true)), vec![LOCAL], true, true),
        (Some(modal(true)), vec![], true, false),
        (None, vec![LOCAL], true, false),
        (Some(modal(false)), vec![], false, true),
        // A port that can be the UFP has to say what it is then.
        (Some(modal(false)), vec![], true, false),
    ] {
        let mut port = Port::default();
        port.modes = modes;
        port.identity.set(identity);
        let config = Config {
            usb_communications: true,
            dual_role_data,
            ..config()
        };
        let s = Session::new(port, config);
        assert_eq!(s.exit().is_none(), valid, "{identity:?}");
    }
}

// 6.4.12.3, Figure 6.5: UFP VDO, pad, DFP VDO
#[test]
fn a_dual_role_port_describes_both_roles() {
    let mut s = dual_role();
    let ack = identity_ack(&mut s, IDENTITY_REQ);
    assert_eq!(ack.len(), 7);
    assert_eq!(ack[1] >> 23 & 0x1ff, 0b1_1010_1010);
    assert_eq!(ack[4..], [0x6100_0020, 0, 0x6100_0003]);
}
