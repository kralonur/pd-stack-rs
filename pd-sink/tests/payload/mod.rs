//! Security, firmware update and extended vendor messages of a sink. The tests
//! of `pd-source` cover the shared transfer in depth.

use super::*;
use pd_sink::PayloadKind::{SecurityRequest, SecurityResponse, Vendor};

const SECURITY_REQUEST: u8 = 8;
const SECURITY_RESPONSE: u8 = 9;
const VENDOR_DEFINED_EXTENDED: u8 = 30;
const NEAR: ModeTarget = ModeTarget::Cable(CablePlug::Near);
const DATA: [u8; 40] = [7; 40];

/// One chunk. `head` has the revision and the roles, without the type.
fn chunk(head: [u8; 2], kind: u8, number: usize, block: &[u8]) -> Vec<u8> {
    let part = &block[26 * number..block.len().min(26 * number + 26)];
    extended(
        head,
        kind,
        0x8000 | (number as u16) << 11 | block.len() as u16,
        part,
    )
}

fn chunk_request(head: [u8; 2], kind: u8, number: u16) -> Vec<u8> {
    extended(head, kind, 0x8400 | number << 11, &[])
}

fn extended(head: [u8; 2], kind: u8, extended_header: u16, data: &[u8]) -> Vec<u8> {
    let mut body = extended_header.to_le_bytes().to_vec();
    body.extend(data);
    body.resize(body.len().next_multiple_of(4), 0);
    let count = (body.len() / 4) as u8;
    let mut frame = vec![head[0] | kind, head[1] | 0x80 | count << 4];
    frame.extend(body);
    frame
}

/// Headers of the source and the sink on SOP, of the plug and the port on SOP′.
fn source(id: u8) -> [u8; 2] {
    [0xa0, 1 | id << 1]
}

fn sink(id: u8) -> [u8; 2] {
    [0x80, id << 1]
}

fn plug(id: u8) -> [u8; 2] {
    [0x80, 1 | id << 1]
}

#[test]
fn a_sink_sends_and_answers_payloads() {
    replay(|port, poll| {
        port.contract(poll);
        port.payload.set(&DATA);
        port.payload_answer.set(Some(PayloadAnswer::Reply));
        let partner = ModeTarget::Partner;
        port.command
            .set(Some(Command::SendPayload(partner, SecurityRequest)));
        poll();
        let first = chunk(sink(1), SECURITY_REQUEST, 0, &DATA);
        assert_eq!(port.take_tx(), [first]);
        port.feed(&[&chunk_request(source(3), SECURITY_REQUEST, 1)]);
        poll();
        let second = chunk(sink(2), SECURITY_REQUEST, 1, &DATA);
        assert_eq!(port.take_tx(), [second]);
        let sent = |kind| Event::PayloadSent(partner, kind);
        assert_eq!(port.events.take(), [sent(SecurityRequest)]);

        port.feed(&[&chunk(source(4), SECURITY_RESPONSE, 0, &DATA)]);
        poll();
        let request = chunk_request(sink(3), SECURITY_RESPONSE, 1);
        assert_eq!(port.take_tx(), [request]);
        port.feed(&[&chunk(source(5), SECURITY_RESPONSE, 1, &DATA)]);
        poll();
        let received = (partner, SecurityResponse, DATA.to_vec());
        assert_eq!(port.payloads.take(), [received]);
        assert!(port.take_tx().is_empty());

        // The source asks too. Its request does not wait for Rp.
        port.blocked.set(true);
        port.payload.set(&DATA[..3]);
        port.feed(&[&chunk(source(6), VENDOR_DEFINED_EXTENDED, 0, &DATA[..9])]);
        poll();
        let reply = chunk(sink(4), VENDOR_DEFINED_EXTENDED, 0, &DATA[..3]);
        assert_eq!(port.take_tx(), [reply]);
        assert_eq!(port.events.take(), [sent(Vendor)]);
        port.payload_answer.set(None);
        port.feed(&[&chunk(source(7), VENDOR_DEFINED_EXTENDED, 0, &DATA[..9])]);
        poll();
        assert_eq!(port.take_tx(), [[0x90, 5 << 1]]); // Not_Supported
        let received = (partner, Vendor, DATA[..9].to_vec());
        assert_eq!(port.payloads.take(), [received.clone(), received]);
    });
}

#[test]
fn a_payload_that_cannot_start_is_reported() {
    let command = Command::SendPayload(ModeTarget::Partner, SecurityRequest);
    let failed = Event::PayloadFailed(ModeTarget::Partner, SecurityRequest);
    replay(|port, poll| {
        port.contract(poll);
        port.command.set(Some(command));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand, failed]);
        port.payload.set(&DATA);

        port.deny_start.set(true);
        port.command.set(Some(command));
        poll();
        assert_eq!(port.events.take(), [Event::Deferred(command)]);
        port.deny_start.set(false);
        assert!(port.take_tx().is_empty());

        port.tx_error.set(Some(TxError::Discarded));
        port.command.set(Some(command));
        poll();
        assert_eq!(port.events.take(), [Event::Interrupted, failed]);
        assert_eq!(port.take_tx().len(), 1);
    });
}

#[test]
fn a_sink_with_vconn_talks_to_the_plug() {
    replay(|port, poll| {
        active_cable(port, poll, true);
        port.payload.set(&DATA);
        let command = Command::SendPayload(NEAR, SecurityRequest);
        // The source may forbid the first chunk, but not the next one.
        port.deny_start.set(true);
        port.command.set(Some(command));
        poll();
        assert_eq!(port.events.take(), [Event::Deferred(command)]);
        assert!(port.cable_tx.take().is_empty());
        port.deny_start.set(false);
        port.command.set(Some(command));
        poll();
        port.deny_start.set(true);
        let port_head = |id: u8| [0x80, id << 1];
        let first = chunk(port_head(2), SECURITY_REQUEST, 0, &DATA);
        assert_eq!(port.cable_tx.take(), [first]);
        port.cable(&chunk_request(plug(2), SECURITY_REQUEST, 1));
        poll();
        let second = chunk(port_head(3), SECURITY_REQUEST, 1, &DATA);
        assert_eq!(port.cable_tx.take(), [second]);
        let sent = Event::PayloadSent(NEAR, SecurityRequest);
        assert_eq!(port.events.take(), [sent]);

        advance(100);
        poll();
        port.cable(&chunk(plug(3), SECURITY_RESPONSE, 0, &DATA));
        poll();
        let request = chunk_request(port_head(4), SECURITY_RESPONSE, 1);
        assert_eq!(port.cable_tx.take(), [request]);
        port.cable(&chunk(plug(4), SECURITY_RESPONSE, 1, &DATA));
        poll();
        let received = (NEAR, SecurityResponse, DATA.to_vec());
        assert_eq!(port.payloads.take(), [received]);
        assert!(port.events.take().is_empty());
        assert!(port.take_tx().is_empty());
        assert_eq!(port.hard_resets.get(), 0);
    });
}

/// The answer of a plug comes when it is ready, also while the sink waits for
/// Rp or for an answer of the source.
#[test]
fn an_answer_of_the_plug_waits_for_its_turn() {
    let received = (NEAR, SecurityResponse, DATA[..20].to_vec());
    let answer = chunk(plug(2), SECURITY_RESPONSE, 0, &DATA[..20]);
    let asked = |script: &dyn Fn(&Port, &mut dyn FnMut())| {
        replay(|port, poll| {
            active_cable(port, poll, true);
            port.payload.set(&DATA[..4]);
            let command = Command::SendPayload(NEAR, SecurityRequest);
            port.command.set(Some(command));
            poll();
            assert_eq!(port.cable_tx.take().len(), 1);
            port.events.take();
            script(port, poll);
        });
    };
    asked(&|port, poll| {
        port.blocked.set(true);
        port.command.set(Some(Command::GetRevision));
        poll();
        port.cable(&answer);
        poll();
        assert_eq!(port.payloads.take(), core::slice::from_ref(&received));
        assert_eq!(port.events.take(), [Event::Interrupted]);
        assert!(port.take_tx().is_empty());
    });
    asked(&|port, poll| {
        port.command.set(Some(Command::GetRevision));
        poll();
        assert_eq!(port.take_tx().len(), 1);
        port.cable(&answer);
        poll();
        assert!(port.payloads.borrow().is_empty());
        port.feed(&[&[0xac, 0x19, 0, 0, 0x10, 0x33]]);
        poll();
        assert_eq!(port.payloads.take(), core::slice::from_ref(&received));
        assert!(matches!(port.events.take()[..], [Event::Revision(_)]));
    });
    // After a refusal nothing is repeated for 100 ms.
    asked(&|port, poll| {
        port.blocked.set(true);
        let command = Command::SendPayload(NEAR, SecurityRequest);
        port.command.set(Some(command));
        poll();
        port.cable(&[0x90, plug(2)[1]]);
        poll();
        let failed = Event::PayloadFailed(NEAR, SecurityRequest);
        let events = port.events.take();
        assert_eq!(events, [Event::Interrupted, failed, Event::NotSupported]);
        port.blocked.set(false);
        port.command.set(Some(command));
        poll();
        advance(99);
        poll();
        assert!(port.cable_tx.take().is_empty());
        advance(1);
        poll();
        assert_eq!(port.cable_tx.take().len(), 1);
    });
}

/// A command that the source displaces before it starts has an outcome as well.
#[test]
fn a_payload_that_waits_for_rp_may_be_displaced() {
    replay(|port, poll| {
        port.contract(poll);
        port.payload.set(&DATA);
        port.blocked.set(true);
        let partner = ModeTarget::Partner;
        port.command
            .set(Some(Command::SendPayload(partner, SecurityRequest)));
        poll();
        port.feed(&[&[0xa8, 7]]); // Get_Sink_Cap
        poll();
        assert_eq!(port.take_tx()[0][0], 0x84);
        let failed = Event::PayloadFailed(partner, SecurityRequest);
        assert_eq!(port.events.take(), [Event::Interrupted, failed]);
    });
}

/// The source interrupts a plug that answers in chunks: the request for the next one
/// never leaves.
#[test]
fn a_source_may_interrupt_the_answer_of_a_plug() {
    replay(|port, poll| {
        active_cable(port, poll, true);
        port.payload.set(&DATA[..4]);
        port.command
            .set(Some(Command::SendPayload(NEAR, SecurityRequest)));
        poll();
        assert_eq!(port.cable_tx.take().len(), 1);
        port.events.take();
        port.cable(&chunk(plug(2), SECURITY_RESPONSE, 0, &DATA));
        port.cable_displaced.set(true);
        poll();
        port.feed(&[&[0xa8, 9]]); // Get_Sink_Cap
        poll();
        let sent = port.take_tx();
        assert_eq!((sent.len(), sent[0][0]), (1, 0x84));
        assert_eq!(port.events.take(), [Event::Interrupted]);
        assert_eq!(port.hard_resets.get(), 0);
    });
}

/// §9.2.26.2.4: only the plug is reset, and only before it is needed again.
#[test]
fn a_plug_that_answers_with_nonsense_is_reset_later() {
    replay(|port, poll| {
        active_cable(port, poll, true);
        port.payload.set(&DATA[..4]);
        port.command
            .set(Some(Command::SendPayload(NEAR, SecurityRequest)));
        poll();
        assert_eq!(port.cable_tx.take().len(), 1);
        port.cable(&[0x83, plug(2)[1]]); // Accept
        poll();
        assert!(port.cable_tx.take().is_empty());
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]); // Soft_Reset
        port.cable(&[0x83, plug(0)[1]]);
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 2]]);
        assert!(port.take_tx().is_empty());
    });
}
