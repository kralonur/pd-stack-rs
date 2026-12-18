//! Security, firmware update and extended vendor messages, whose content PD
//! does not define (§§6.5.9 to 6.5.12, 6.5.20, 7.27, 7.28).

use super::*;
use pd_source::PayloadKind::{
    FirmwareUpdateRequest, FirmwareUpdateResponse, SecurityRequest, SecurityResponse, Vendor,
};
use pd_source::{ModeTarget, PayloadAnswer, PayloadKind};

const SECURITY_RESPONSE: u8 = 9;
const FIRMWARE_UPDATE_RESPONSE: u8 = 11;

const PARTNER: ModeTarget = ModeTarget::Partner;
const NEAR: ModeTarget = ModeTarget::Cable(CablePlug::Near);
const FAR: ModeTarget = ModeTarget::Cable(CablePlug::Far);

/// The longest block, with a different value in every byte of a chunk.
const DATA: [u8; 260] = {
    let mut data = [0; 260];
    let mut i = 0;
    while i < data.len() {
        data[i] = (i % 251) as u8 + 1;
        i += 1;
    }
    data
};
const REQUESTS: [(PayloadKind, u8, u8, PayloadKind); 3] = [
    (
        SecurityRequest,
        SECURITY_REQUEST,
        SECURITY_RESPONSE,
        SecurityResponse,
    ),
    (
        FirmwareUpdateRequest,
        FIRMWARE_UPDATE_REQUEST,
        FIRMWARE_UPDATE_RESPONSE,
        FirmwareUpdateResponse,
    ),
    (
        Vendor,
        VENDOR_DEFINED_EXTENDED,
        VENDOR_DEFINED_EXTENDED,
        Vendor,
    ),
];

fn data(len: usize) -> &'static [u8] {
    &DATA[..len]
}

fn chunk_of(block: &[u8], number: usize) -> &[u8] {
    &block[26 * number..block.len().min(26 * number + 26)]
}

fn send(s: &mut Session, target: ModeTarget, kind: PayloadKind, block: &'static [u8]) {
    s.take_log();
    s.payload.set(block);
    s.command(Command::SendPayload(target, kind));
}

/// The sink takes every chunk of a block. Returns the events.
#[track_caller]
fn take_block(s: &mut Session, kind: u8, block: &[u8]) -> Vec<Event> {
    let mut log = Vec::new();
    for number in 0..block.len().div_ceil(26) {
        if number != 0 {
            s.chunk_request(kind, number as u8);
        }
        s.until(60, to_sink(Extended(kind)));
        let part = s.take_log();
        let sent = frames(&part, Sop::Sop);
        let expected = source_chunk(kind, number as u16, block.len(), chunk_of(block, number));
        assert_eq!(sent.len(), 1);
        assert_eq!(plain(&sent[0]), expected);
        log.extend(part);
    }
    s.advance(5);
    log.extend(s.take_log());
    no_reset(&log);
    events(&log)
}

/// The sink sends a block in chunks. Returns the log without the requests for
/// them.
fn give_block(s: &mut Session, kind: u8, block: &[u8]) -> Log {
    let mut log = Vec::new();
    for number in 0..block.len().div_ceil(26) {
        if number != 0 {
            let mut part = s.take_log();
            let Some((_, Op::Tx(Sop::Sop, request))) = part.pop() else {
                panic!("expected a chunk request")
            };
            assert_eq!(chunk_header(&request), (number as u8, 0));
            log.extend(part);
        }
        s.chunk(kind, number as u8, block.len(), chunk_of(block, number));
        s.poll();
    }
    s.advance(5);
    log.extend(s.take_log());
    log
}

#[test]
fn a_payload_of_any_size_goes_out_in_chunks() {
    for (kind, message, ..) in REQUESTS {
        for len in [2, 26, 27, 52, 260] {
            let mut s = contract();
            send(&mut s, PARTNER, kind, data(len));
            let events = take_block(&mut s, message, data(len));
            assert_eq!(events, [Event::PayloadSent(PARTNER, kind)]);
            still_ready(&mut s);
        }
    }
    // A response that took longer than the request could wait.
    for (kind, message) in [
        (SecurityResponse, SECURITY_RESPONSE),
        (FirmwareUpdateResponse, FIRMWARE_UPDATE_RESPONSE),
    ] {
        let mut s = contract();
        send(&mut s, PARTNER, kind, data(30));
        let events = take_block(&mut s, message, data(30));
        assert_eq!(events, [Event::PayloadSent(PARTNER, kind)]);
    }
}

#[test]
fn only_a_sensible_payload_is_sent() {
    static TOO_LONG: [u8; 261] = [1; 261];
    for (kind, block) in [
        (SecurityRequest, &[] as &[u8]),
        (SecurityRequest, &TOO_LONG),
        // Table 6.73: two bytes for the SVID, which is never zero.
        (Vendor, &[1]),
        (Vendor, &[0, 0, 1]),
    ] {
        let mut s = contract();
        s.payload.set(block);
        refused(&mut s, Command::SendPayload(PARTNER, kind));
    }
    for block in [&[1u8, 0], &[0, 1]] {
        let mut s = contract();
        send(&mut s, PARTNER, Vendor, block);
        take_block(&mut s, VENDOR_DEFINED_EXTENDED, block);
    }
    // 6.7.1: PD 2.0 has no extended messages.
    let mut s = pd2_contract();
    s.payload.set(data(4));
    refused(&mut s, Command::SendPayload(PARTNER, SecurityRequest));
}

// Figures 9.54 and 9.57; tReceiverResponse
#[test]
fn a_request_is_answered_as_the_application_likes() {
    for (kind, request, response, reply) in REQUESTS {
        for len in [4, 30, 260] {
            let mut s = contract();
            s.payload.set(data(40));
            s.payload_answer.set(PayloadAnswer::Reply);
            give_first_chunks(&mut s, request, data(len));
            let events = take_block(&mut s, response, data(40));
            assert_eq!(events, [Event::PayloadSent(PARTNER, reply)]);
            assert_eq!(s.payloads.take(), [(PARTNER, kind, data(len).to_vec())]);
            still_ready(&mut s);
        }
        let mut s = contract();
        s.payload_answer.set(PayloadAnswer::Received);
        let log = give_block(&mut s, request, data(4));
        assert!(frames(&log, Sop::Sop).is_empty());
        still_ready(&mut s);
        drop(s);

        // Nothing to reply with, or no idea what this is.
        for answer in [PayloadAnswer::Reply, PayloadAnswer::NotSupported] {
            let mut s = contract();
            s.payload_answer.set(answer);
            let log = give_block(&mut s, request, data(4));
            let sent = frames(&log, Sop::Sop);
            assert_eq!(sent.len(), 1);
            assert_eq!(msg(&sent[0]), Control(NOT_SUPPORTED));
            assert_eq!(events(&log), []);
            still_ready(&mut s);
        }
    }
}

/// [`give_block`] without the wait that follows.
fn give_first_chunks(s: &mut Session, kind: u8, block: &[u8]) {
    s.take_log();
    for number in 0..block.len().div_ceil(26) {
        if number != 0 {
            s.take_log();
        }
        s.chunk(kind, number as u8, block.len(), chunk_of(block, number));
        if number + 1 != block.len().div_ceil(26) {
            s.poll();
        }
    }
    s.take_log();
}

// Figures 9.55 and 9.58
#[test]
fn a_response_gets_no_reply() {
    for (kind, message) in [
        (SecurityResponse, SECURITY_RESPONSE),
        (FirmwareUpdateResponse, FIRMWARE_UPDATE_RESPONSE),
    ] {
        for answer in [PayloadAnswer::Received, PayloadAnswer::Reply] {
            let mut s = contract();
            s.payload.set(data(4));
            s.payload_answer.set(answer);
            let log = give_block(&mut s, message, data(70));
            assert!(frames(&log, Sop::Sop).is_empty());
            assert_eq!(s.payloads.take(), [(PARTNER, kind, data(70).to_vec())]);
            still_ready(&mut s);
        }
    }
}

// 9.1.2.1.3.8: Not_Supported or silence after the first chunk
#[test]
fn a_partner_without_support_is_no_error() {
    let failed = Event::PayloadFailed(PARTNER, SecurityRequest);
    let sent = Event::PayloadSent(PARTNER, SecurityRequest);
    for (len, answers, expected) in [
        (60, true, vec![Event::NotSupported, failed]),
        (60, false, vec![failed]),
        (20, true, vec![sent, Event::NotSupported]),
        (20, false, vec![sent]),
    ] {
        let mut s = contract();
        send(&mut s, PARTNER, SecurityRequest, data(len));
        s.until(60, to_sink(Extended(SECURITY_REQUEST)));
        if answers {
            s.control(NOT_SUPPORTED);
        }
        s.advance(60);
        let log = s.take_log();
        no_reset(&log);
        assert_eq!(events(&log), expected, "{len} bytes, answer: {answers}");
        still_ready(&mut s);
    }
}

// Table 6.57, 9.1.2.1.3
#[test]
fn a_broken_transfer_is_a_protocol_error() {
    let wrong_chunk = |s: &Session| s.chunk_request(SECURITY_REQUEST, 3);
    let other_kind = |s: &Session| s.chunk_request(FIRMWARE_UPDATE_REQUEST, 2);
    let silence = |_: &Session| {};
    for (what, act) in [
        ("wrong chunk", &wrong_chunk as &dyn Fn(&Session)),
        ("other kind", &other_kind),
        ("silence", &silence),
    ] {
        let mut s = contract();
        send(&mut s, PARTNER, SecurityRequest, data(100));
        s.until(60, to_sink(Extended(SECURITY_REQUEST)));
        s.chunk_request(SECURITY_REQUEST, 1);
        s.poll();
        act(&s);
        s.advance(60);
        let log = s.take_log();
        at(&log, what, to_sink(Control(SOFT_RESET)));
        let events = events(&log);
        assert_eq!(events[0], Event::PayloadFailed(PARTNER, SecurityRequest));
        assert!(!events.contains(&Event::PayloadSent(PARTNER, SecurityRequest)));
    }
}

#[test]
fn another_message_ends_a_transfer() {
    let mut s = contract();
    send(&mut s, PARTNER, SecurityRequest, data(100));
    s.until(60, to_sink(Extended(SECURITY_REQUEST)));
    s.take_log();
    s.control(GET_REVISION);
    s.advance(5);
    let log = s.take_log();
    no_reset(&log);
    at(&log, "Revision", to_sink(Data(REVISION)));
    let failed = Event::PayloadFailed(PARTNER, SecurityRequest);
    assert_eq!(events(&log), [failed, Event::Interrupted]);
}

#[test]
fn a_displaced_request_is_repeated_but_not_a_reply() {
    let mut s = contract();
    s.tx_error.set(Some(TxError::Discarded));
    send(&mut s, PARTNER, SecurityRequest, data(4));
    s.until(150, |op| {
        *op == Op::Event(Event::PayloadSent(PARTNER, SecurityRequest))
    });
    let log = s.take_log();
    assert_eq!(frames(&log, Sop::Sop).len(), 2);
    assert_eq!(events(&log).len(), 1);
    drop(s);

    // Like every other reply.
    let failed = Event::PayloadFailed(PARTNER, SecurityResponse);
    let ask_revision = |s: &Session| s.control(GET_REVISION);
    let ask_security = |s: &Session| s.chunk(SECURITY_REQUEST, 0, 4, data(4));
    for (ask, expected) in [
        (&ask_revision as &dyn Fn(&Session), vec![Event::SoftReset]),
        (&ask_security, vec![failed, Event::SoftReset]),
    ] {
        let mut s = contract();
        s.payload.set(data(4));
        s.payload_answer.set(PayloadAnswer::Reply);
        s.take_log();
        s.tx_error.set(Some(TxError::Discarded));
        ask(&s);
        s.control(GET_STATUS);
        s.advance(5);
        let log = s.take_log();
        assert_eq!(events(&log), expected);
        at(&log, "Soft_Reset", to_sink(Control(SOFT_RESET)));
    }
}

/// An answer that takes its time may arrive just after another question.
#[test]
fn a_response_may_cross_a_query() {
    for len in [4, 60] {
        let mut s = contract();
        s.payload_answer.set(PayloadAnswer::Received);
        s.take_log();
        s.command(Command::Query(Query::Revision));
        s.until(60, to_sink(Control(GET_REVISION)));
        s.take_log();
        let log = give_block(&mut s, SECURITY_RESPONSE, data(len));
        no_reset(&log);
        let received = (PARTNER, SecurityResponse, data(len).to_vec());
        if len == 60 {
            // The sink waits for chunk requests, so it cannot answer meanwhile.
            assert_eq!(events(&log), [Event::QueryTimeout]);
        } else {
            assert!(events(&log).is_empty() && s.payloads.borrow().is_empty());
            s.data(REVISION, &[0x3310_0000]);
            s.advance(1);
            let log = s.take_log();
            no_reset(&log);
            assert!(matches!(events(&log)[..], [Event::Reply(_)]));
        }
        assert_eq!(s.payloads.take(), [received]);
        still_ready(&mut s);
    }
}

/// tReceiverResponse (7.31.2): afterwards the sink takes an answer for something
/// new.
#[test]
fn a_response_that_had_to_wait_gets_no_late_answer() {
    for (kind, answer, supply_ms) in [
        (SECURITY_RESPONSE, PayloadAnswer::NotSupported, 150),
        (VENDOR_DEFINED_EXTENDED, PayloadAnswer::Reply, 150),
        (VENDOR_DEFINED_EXTENDED, PayloadAnswer::Reply, 0),
    ] {
        let mut s = contract();
        s.payload_answer.set(answer);
        s.payload.set(data(4));
        s.move_ms.set(supply_ms);
        s.command(Command::UpdateOffer);
        s.until(60, to_sink(Data(SOURCE_CAPABILITIES)));
        s.take_log();
        s.chunk(kind, 0, 4, data(4));
        s.data(REQUEST, &[SINK.spr]);
        s.advance(400);
        assert_eq!(s.payloads.take().len(), 1);
        let log = s.take_log();
        no_reset(&log);
        never(&log, "a refusal", to_sink(Control(NOT_SUPPORTED)));
        never(&log, "a reply", to_sink(Extended(VENDOR_DEFINED_EXTENDED)));
        let failed = Event::PayloadFailed(PARTNER, Vendor);
        let reported = events(&log).contains(&failed);
        assert_eq!(reported, answer == PayloadAnswer::Reply);
        // That goes for this message only.
        s.payload_answer.set(PayloadAnswer::NotSupported);
        s.chunk(kind, 0, 4, data(4));
        s.until(15, to_sink(Control(NOT_SUPPORTED)));
    }
    // There is still time after a short exchange.
    let mut s = contract();
    s.payload_answer.set(PayloadAnswer::NotSupported);
    s.command(Command::Query(Query::Revision));
    s.until(60, to_sink(Control(GET_REVISION)));
    s.chunk(SECURITY_RESPONSE, 0, 4, data(4));
    s.advance(5);
    s.data(REVISION, &[0x3310_0000]);
    s.until(5, to_sink(Control(NOT_SUPPORTED)));
}

/// There is room for one message at a time, so the policy gets the first of two
/// early. Each keeps its own data.
#[test]
fn two_responses_that_cross_an_exchange_do_not_end_it() {
    let mut s = contract();
    s.payload_answer.set(PayloadAnswer::Reply);
    s.payload.set(data(4));
    s.command(Command::Query(Query::Revision));
    s.until(60, to_sink(Control(GET_REVISION)));
    s.take_log();
    s.chunk(VENDOR_DEFINED_EXTENDED, 0, 4, data(4));
    s.advance(1);
    s.chunk(SECURITY_RESPONSE, 0, 2, data(2));
    s.advance(1);
    let log = s.take_log();
    assert_eq!(events(&log), [Event::PayloadFailed(PARTNER, Vendor)]);
    s.data(REVISION, &[0x3310_0000]);
    s.advance(5);
    let log = s.take_log();
    no_reset(&log);
    assert!(matches!(events(&log)[0], Event::Reply(Reply::Revision(_))));
    let received = s.payloads.take();
    let received: Vec<_> = received.iter().map(|(_, _, data)| &data[..]).collect();
    assert_eq!(received, [data(4), data(2)]);
}

/// A Hard Reset ends everything, also what is still waiting for its turn.
#[test]
fn a_response_that_crossed_a_query_does_not_outlive_a_hard_reset() {
    let mut s = contract();
    s.payload_answer.set(PayloadAnswer::Received);
    s.command(Command::Query(Query::Revision));
    s.until(60, to_sink(Control(GET_REVISION)));
    s.chunk(SECURITY_RESPONSE, 0, 4, data(4));
    s.advance(1);
    s.take_log();
    s.hard_reset();
    serve_until(&mut s, SINK, 2_500, "a new contract", contracted);
    s.advance(100);
    assert!(s.payloads.borrow().is_empty());
}

#[test]
fn unchunked_payloads_go_in_one_piece() {
    let port = Port::default();
    port.unchunked.set(true);
    let peers = Peers {
        spr: SINK.spr | UNCHUNKED_SINK,
        ..SINK
    };
    let mut s = settled(port, config(), peers);
    s.payload_answer.set(PayloadAnswer::Reply);
    let whole = |len: usize| {
        let mut body = (len as u16).to_le_bytes().to_vec();
        body.extend(data(len));
        body
    };
    for len in [4, 60, 260] {
        send(&mut s, PARTNER, SecurityRequest, data(len));
        s.advance(60);
        let log = s.take_log();
        let sent = frames(&log, Sop::Sop);
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0][2..], whole(len));
        assert_eq!(events(&log), [Event::PayloadSent(PARTNER, SecurityRequest)]);

        let id = s.sink_id.replace((s.sink_id.get() + 1) % 8);
        let mut frame = header(SECURITY_REQUEST, 0b10, id, 0, true);
        frame.extend(whole(len));
        s.raw(Sop::Sop, &frame);
        s.advance(15);
        let sent = frames(&s.take_log(), Sop::Sop);
        assert_eq!(sent.len(), 1);
        assert_eq!(msg(&sent[0]), Extended(SECURITY_RESPONSE));
        assert_eq!(sent[0][2..], whole(len));
        let received = (PARTNER, SecurityRequest, data(len).to_vec());
        assert_eq!(s.payloads.take(), [received]);
    }
    still_ready(&mut s);
}

// ---- Cable plugs, Table 7.5 ----

fn plug_header(kind: u8, id: u8, extended_header: u16, data: &[u8]) -> Vec<u8> {
    let mut body = extended_header.to_le_bytes().to_vec();
    body.extend(data);
    body.resize(body.len().next_multiple_of(4), 0);
    let mut frame = header(kind, 0b10, id, body.len() / 4, true);
    frame.extend(body);
    frame
}

/// A plug on either end that takes requests in chunks.
struct Plug {
    sop: Sop,
    id: u8,
}

impl Plug {
    fn new(target: ModeTarget, s: &Session) -> Self {
        match target {
            FAR => Self {
                sop: Sop::SopDoublePrime,
                id: 0,
            },
            _ => Self {
                sop: Sop::SopPrime,
                id: s.plug_id.get(),
            },
        }
    }

    fn frame(&mut self, s: &Session, mut frame: Vec<u8>) {
        frame[1] = frame[1] & !0x0e | self.id << 1 | 1;
        self.id = (self.id + 1) % 8;
        s.raw(self.sop, &frame);
        if self.sop == Sop::SopPrime {
            s.plug_id.set(self.id);
        }
    }

    fn control(&mut self, s: &Session, kind: u8) {
        self.frame(s, header(kind, 0b10, 0, 0, false));
    }

    fn chunk_request(&mut self, s: &Session, kind: u8, number: u16) {
        self.frame(s, plug_header(kind, 0, 0x8400 | number << 11, &[]));
    }

    fn chunk(&mut self, s: &Session, kind: u8, number: usize, block: &[u8]) {
        let head = 0x8000 | (number as u16) << 11 | block.len() as u16;
        self.frame(s, plug_header(kind, 0, head, chunk_of(block, number)));
    }

    fn sees(&self, kind: Msg) -> impl Fn(&Op) -> bool {
        let sop = self.sop;
        move |op| matches!(op, Op::Tx(to, frame) if *to == sop && msg(frame) == kind)
    }

    /// Take every chunk of a request. Returns the events.
    #[track_caller]
    fn take_block(&mut self, s: &mut Session, kind: u8, block: &[u8]) -> Vec<Event> {
        for number in 0..block.len().div_ceil(26) {
            if number != 0 {
                self.chunk_request(s, kind, number as u16);
            }
            s.until(60, self.sees(Extended(kind)));
            let log = s.take_log();
            let sent = frames(&log, self.sop);
            let head = 0x8000 | (number as u16) << 11 | block.len() as u16;
            // B8 and B5 are 0 from a port (Table 6.2).
            let expected = plug_header(kind, 0, head, chunk_of(block, number));
            assert_eq!(sent.len(), 1);
            let mut got = sent[0].clone();
            got[1] &= !0x0e;
            assert_eq!(got, expected);
            if number + 1 == block.len().div_ceil(26) {
                return events(&log);
            }
        }
        unreachable!()
    }
}

#[test]
fn a_plug_gets_requests_and_answers_later() {
    for (target, kind, request, response, reply) in [
        (
            NEAR,
            SecurityRequest,
            SECURITY_REQUEST,
            SECURITY_RESPONSE,
            SecurityResponse,
        ),
        (
            NEAR,
            FirmwareUpdateRequest,
            FIRMWARE_UPDATE_REQUEST,
            FIRMWARE_UPDATE_RESPONSE,
            FirmwareUpdateResponse,
        ),
        (
            FAR,
            FirmwareUpdateRequest,
            FIRMWARE_UPDATE_REQUEST,
            FIRMWARE_UPDATE_RESPONSE,
            FirmwareUpdateResponse,
        ),
        (
            FAR,
            Vendor,
            VENDOR_DEFINED_EXTENDED,
            VENDOR_DEFINED_EXTENDED,
            Vendor,
        ),
    ] {
        for (len, answer_len, delay) in [(4, 4, 1), (60, 4, 200), (26, 100, 40), (260, 260, 1)] {
            let mut s = modal(DiscoveryTarget::Cable);
            s.payload_answer.set(PayloadAnswer::Reply);
            let mut plug = Plug::new(target, &s);
            send(&mut s, target, kind, data(len));
            let sent = plug.take_block(&mut s, request, data(len));
            assert_eq!(sent, [Event::PayloadSent(target, kind)]);
            s.advance(delay);
            let answer = data(answer_len);
            for number in 0..answer_len.div_ceil(26) {
                s.take_log();
                plug.chunk(&s, response, number, answer);
                s.advance(1);
            }
            // Nobody answers a plug.
            let log = s.take_log();
            never(&log, "an answer to a plug", |op| matches!(op, Op::Tx(..)));
            assert_eq!(s.payloads.take(), [(target, reply, answer.to_vec())]);
            // Only one answer was due.
            plug.chunk(&s, response, 0, data(4));
            s.advance(5);
            assert_eq!(s.payloads.take(), []);
            no_reset(&s.take_log());
            still_ready(&mut s);
        }
    }
}

/// A source whose near plug has just got a short Security_Request.
fn asked_plug() -> (Session, Plug) {
    let mut s = cabled(CABLE_ACTIVE);
    let mut plug = Plug::new(NEAR, &s);
    send(&mut s, NEAR, SecurityRequest, data(4));
    let events = plug.take_block(&mut s, SECURITY_REQUEST, data(4));
    assert_eq!(events, [Event::PayloadSent(NEAR, SecurityRequest)]);
    (s, plug)
}

/// A signature takes the plug some time, and meanwhile life goes on. Whatever
/// the ports are doing when it is done, the answer must not get lost.
#[test]
fn an_answer_of_the_plug_waits_for_its_turn() {
    let answer = |len: usize| (NEAR, SecurityResponse, data(len).to_vec());
    // In the middle of a power transition, and once more because its GoodCRC
    // got lost.
    let (mut s, mut plug) = asked_plug();
    s.data(REQUEST, &[SINK.spr]);
    s.until(15, to_sink(Control(ACCEPT)));
    plug.chunk(&s, SECURITY_RESPONSE, 0, data(20));
    plug.id = (plug.id + 7) % 8;
    s.advance(2);
    plug.chunk(&s, SECURITY_RESPONSE, 0, data(20));
    s.advance(2);
    assert!(s.payloads.borrow().is_empty());
    s.until(300, |op| matches!(op, Op::Event(Event::Contract(_))));
    s.advance(1);
    assert_eq!(s.payloads.take(), [answer(20)]);
    no_reset(&s.take_log());
    drop(s);

    // While the sink has a question to answer. There is time for the rest.
    let (mut s, mut plug) = asked_plug();
    s.command(Command::Query(Query::Revision));
    s.until(60, to_sink(Control(GET_REVISION)));
    plug.chunk(&s, SECURITY_RESPONSE, 0, data(40));
    s.advance(5);
    s.data(REVISION, &[0x3310_0000]);
    s.until(5, plug.sees(Extended(SECURITY_RESPONSE)));
    plug.chunk(&s, SECURITY_RESPONSE, 1, data(40));
    s.poll();
    assert_eq!(s.payloads.take(), [answer(40)]);
    no_reset(&s.take_log());
    drop(s);

    // Too late to ask for the rest (tChunkReceiverRequest, 15 ms). The plug has
    // done nothing wrong, so the next request goes out at once.
    let (mut s, mut plug) = asked_plug();
    s.command(Command::Query(Query::Revision));
    s.until(60, to_sink(Control(GET_REVISION)));
    plug.chunk(&s, SECURITY_RESPONSE, 0, data(40));
    s.advance(16);
    s.data(REVISION, &[0x3310_0000]);
    s.advance(50);
    let log = s.take_log();
    never(&log, "a message to the plug", |op| {
        matches!(op, Op::Tx(Sop::SopPrime, _))
    });
    assert!(s.payloads.take().is_empty());
    send(&mut s, NEAR, SecurityRequest, data(4));
    plug.take_block(&mut s, SECURITY_REQUEST, data(4));
    plug.chunk(&s, SECURITY_RESPONSE, 0, data(20));
    s.poll();
    assert_eq!(s.payloads.take(), [answer(20)]);
}

// 7.4.5, 7.31.4.2: also if the refusal comes just before the next request
#[test]
fn a_plug_that_refuses_gets_a_pause() {
    let (mut s, mut plug) = asked_plug();
    s.command(Command::SendPayload(NEAR, SecurityRequest));
    s.advance(5);
    plug.control(&s, NOT_SUPPORTED);
    s.poll();
    let refused = embassy_time::Instant::now().as_millis();
    let again = s.until(300, plug.sees(Extended(SECURITY_REQUEST)));
    assert!(again - refused >= 100, "{} ms", again - refused);
    let log = s.take_log();
    let sent = Event::PayloadSent(NEAR, SecurityRequest);
    assert_eq!(events(&log), [Event::NotSupported, sent]);
}

#[test]
fn some_payloads_never_go_to_a_plug() {
    for (target, kind) in [
        // Only SOP' takes part in authentication.
        (FAR, SecurityRequest),
        // A plug never asks.
        (NEAR, SecurityResponse),
        (NEAR, FirmwareUpdateResponse),
    ] {
        let mut s = modal(DiscoveryTarget::Cable);
        s.payload.set(data(4));
        refused(&mut s, Command::SendPayload(target, kind));
    }
    // Without VCONN or an identified plug, with a second plug that is none, or
    // with one that only knows PD 2.0.
    let mut s = contract();
    s.payload.set(data(4));
    refused(&mut s, Command::SendPayload(NEAR, SecurityRequest));
    drop(s);
    let mut s = cabled(CABLE_3A);
    s.payload.set(data(4));
    refused(&mut s, Command::SendPayload(FAR, FirmwareUpdateRequest));
    drop(s);
    let port = Port::default();
    port.plug_revision.set(0b01);
    let mut s = Session::new(port, marked());
    s.until(100, asks_identity);
    // Structured VDM Version 1.0.
    let mut ack = CABLE_3A.ack();
    ack[0] = 0xff00_8041;
    s.plug(VDM, &ack);
    serve_until(&mut s, SINK, 500, "a contract", contracted);
    s.advance(900);
    s.payload.set(data(4));
    refused(&mut s, Command::SendPayload(NEAR, SecurityRequest));
}

#[test]
fn a_plug_without_support_is_no_error() {
    let failed = Event::PayloadFailed(NEAR, SecurityRequest);
    let sent = Event::PayloadSent(NEAR, SecurityRequest);
    for (len, answers, expected) in [
        (60, true, vec![Event::NotSupported, failed]),
        (60, false, vec![failed]),
        (20, true, vec![sent, Event::NotSupported]),
        (20, false, vec![sent]),
    ] {
        let mut s = cabled(CABLE_3A);
        let mut plug = Plug::new(NEAR, &s);
        send(&mut s, NEAR, SecurityRequest, data(len));
        s.until(60, plug.sees(Extended(SECURITY_REQUEST)));
        if answers {
            plug.control(&s, NOT_SUPPORTED);
        }
        s.advance(60);
        let log = s.take_log();
        no_reset(&log);
        assert_eq!(events(&log), expected, "{len} bytes, answer: {answers}");
        still_ready(&mut s);
    }
}

// 9.2.26.2.3
#[test]
fn a_plug_that_breaks_off_is_reset() {
    let wrong = |s: &Session, plug: &mut Plug| plug.chunk_request(s, SECURITY_REQUEST, 3);
    let control = |s: &Session, plug: &mut Plug| plug.control(s, ACCEPT);
    let silence = |_: &Session, _: &mut Plug| {};
    type Act<'a> = &'a dyn Fn(&Session, &mut Plug);
    for act in [&wrong as Act, &control, &silence] {
        let mut s = cabled(CABLE_3A);
        let mut plug = Plug::new(NEAR, &s);
        send(&mut s, NEAR, SecurityRequest, data(100));
        s.until(60, plug.sees(Extended(SECURITY_REQUEST)));
        plug.chunk_request(&s, SECURITY_REQUEST, 1);
        s.poll();
        act(&s, &mut plug);
        s.until(60, plug.sees(Control(SOFT_RESET)));
        let log = s.take_log();
        let failed = Event::PayloadFailed(NEAR, SecurityRequest);
        assert_eq!(events(&log), [failed, Event::Interrupted]);
        never(&log, "a reset of the port", |op| {
            *op == Op::HardReset || to_sink(Control(SOFT_RESET))(op)
        });
    }
}

/// The plug stays out of step until it is needed again.
#[test]
fn a_wrong_answer_of_a_plug_costs_a_soft_reset_later() {
    let nonsense = |s: &Session, plug: &mut Plug| plug.control(s, ACCEPT);
    let other = |s: &Session, plug: &mut Plug| plug.chunk(s, MANUFACTURER_INFO, 0, data(4));
    let other_more = |s: &Session, plug: &mut Plug| plug.chunk(s, MANUFACTURER_INFO, 0, data(60));
    let late_chunk = |s: &Session, plug: &mut Plug| plug.chunk(s, SECURITY_RESPONSE, 1, data(60));
    let half = |s: &Session, plug: &mut Plug| plug.chunk(s, SECURITY_RESPONSE, 0, data(60));
    let request = |s: &Session, plug: &mut Plug| plug.chunk_request(s, SECURITY_REQUEST, 1);
    type Act<'a> = &'a dyn Fn(&Session, &mut Plug);
    for act in [
        &nonsense as Act,
        &other,
        &other_more,
        &late_chunk,
        &half,
        &request,
    ] {
        let mut s = cabled(CABLE_3A);
        let mut plug = Plug::new(NEAR, &s);
        send(&mut s, NEAR, SecurityRequest, data(4));
        plug.take_block(&mut s, SECURITY_REQUEST, data(4));
        act(&s, &mut plug);
        s.advance(60);
        no_reset(&s.take_log());
        assert_eq!(s.payloads.take(), []);
        still_ready(&mut s);
        s.take_log();
        s.command(Command::Query(Query::CableManufacturerInfo));
        s.until(60, plug.sees(Control(SOFT_RESET)));
    }
}

/// The partner comes first. The plug's answer is lost then.
#[test]
fn the_partner_may_interrupt_a_plug() {
    let mut s = cabled(CABLE_3A);
    let mut plug = Plug::new(NEAR, &s);
    send(&mut s, NEAR, SecurityRequest, data(4));
    plug.take_block(&mut s, SECURITY_REQUEST, data(4));
    plug.chunk(&s, SECURITY_RESPONSE, 0, data(60));
    s.poll();
    s.take_log();
    still_ready(&mut s);
    s.advance(60);
    no_reset(&s.take_log());
    assert_eq!(s.payloads.take(), []);

    // The same if its message displaces the request for the next chunk.
    for silent in [true, false] {
        send(&mut s, NEAR, SecurityRequest, data(4));
        plug.take_block(&mut s, SECURITY_REQUEST, data(4));
        let displaced = (Sop::SopPrime, SECURITY_RESPONSE, TxError::Discarded);
        s.fail.borrow_mut().push(displaced);
        plug.chunk(&s, SECURITY_RESPONSE, 0, data(60));
        if silent {
            // What displaced it was a repeated message.
            s.advance(60);
        } else {
            s.control(GET_REVISION);
            s.advance(5);
        }
        let log = s.take_log();
        if !silent {
            at(&log, "Revision", to_sink(Data(REVISION)));
        }
        no_reset(&log);
        still_ready(&mut s);
        s.take_log();
    }

    // In the middle of a request as well.
    send(&mut s, NEAR, SecurityRequest, data(60));
    s.until(60, plug.sees(Extended(SECURITY_REQUEST)));
    s.take_log();
    s.control(GET_REVISION);
    s.advance(5);
    let log = s.take_log();
    at(&log, "Revision", to_sink(Data(REVISION)));
    let failed = Event::PayloadFailed(NEAR, SecurityRequest);
    assert_eq!(events(&log), [failed, Event::Interrupted]);
    no_reset(&log);
}
