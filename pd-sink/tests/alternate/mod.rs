//! Alternate Modes and vendor messages of a sink, first as UFP (§9.2.25), then
//! as DFP after a data role swap.

use super::*;
use pd_message::message::Objects;
use pd_message::vdm::{ConnectorType, ModeKinds, UfpModes, UfpProduct, UsbData};
use pd_sink::ModeEvent::{Answer, Attention, AttentionSent, Entered, Exited, Failed};
use pd_sink::{ModeCommand, ModeError, ModeEvent, ModeTarget, SvidCommand};

const VDM: u8 = 0x0f;
const SVID: u32 = 0x8087 << 16;
/// SVDM 2.1 for the first mode (Table 6.33).
const ENTER_MODE: u32 = SVID | 0xa904;
const EXIT_MODE: u32 = SVID | 0xa905;
const ATTENTION: u32 = SVID | 0xa906;
const STATUS_UPDATE: u32 = SVID | 0xa910;
const DISCOVER_SVIDS: u32 = 0xff00_a802;
const ACK: u32 = 1 << 6;
const NAK: u32 = 2 << 6;
const BUSY: u32 = 3 << 6;

const MODE: AltMode = AltMode {
    target: ModeTarget::Partner,
    svid: 0x8087,
    position: 1,
};
const LOCAL: SvidModes = SvidModes {
    svid: 0x8087,
    vdos: &[0x11, 0x22],
};

/// The partner's side of the message counters.
struct Dfp {
    id: u8,
    /// Bits 7..5 of the first header byte: revision and data role.
    role: u8,
}

impl Dfp {
    fn frame(&mut self, kind: u8, words: &[u32]) -> Vec<u8> {
        let count = words.len() as u8;
        let mut frame = vec![self.role | kind, 1 | self.id << 1 | count << 4];
        frame.extend(words.iter().flat_map(|w| w.to_le_bytes()));
        self.id = (self.id + 1) % 8;
        frame
    }

    fn feed(&mut self, port: &Port, words: &[u32]) {
        port.feed(&[&self.frame(VDM, words)]);
    }

    fn control(&mut self, port: &Port, kind: u8) {
        port.feed(&[&self.frame(kind, &[])]);
    }

    /// Send a VDM and return the words of the answer.
    #[track_caller]
    fn ask(&mut self, port: &Port, poll: &mut dyn FnMut(), words: &[u32]) -> Vec<u32> {
        self.feed(port, words);
        poll();
        sent(port)
    }
}

/// The only VDM that the sink has just sent.
#[track_caller]
fn sent(port: &Port) -> Vec<u32> {
    let tx = port.take_tx();
    assert_eq!(tx.len(), 1, "{tx:x?}");
    assert_eq!(tx[0][0] & 0x1f, VDM, "{tx:x?}");
    let (words, _) = tx[0][2..].as_chunks::<4>();
    words.iter().map(|w| u32::from_le_bytes(*w)).collect()
}

fn mode_events(port: &Port) -> Vec<ModeEvent> {
    let events = port.events.take().into_iter();
    events
        .filter_map(|event| match event {
            Event::Mode(event) => Some(event),
            _ => None,
        })
        .collect()
}

fn identity() -> PortIdentity {
    PortIdentity {
        ufp_modes: UfpModes {
            kinds: ModeKinds {
                other: true,
                ..ModeKinds::NONE
            },
            ..UfpModes::default()
        },
        ..PortIdentity::ufp(
            UfpProduct::Peripheral(UsbData::Usb2),
            ConnectorType::Receptacle,
            0,
        )
    }
}

const FIVE: [SinkPdo; 1] = [SinkPdo::Fixed(
    SinkFixed::new(Mv(5_000), Ma(2_000)).with_usb_communications_capable(true),
)];

fn modal_config() -> Config<'static> {
    Config {
        spr: &FIVE,
        epr: &[],
        extended: SinkCapsExtended {
            spr_pdp_w: [1, 10, 10],
            ..Default::default()
        },
        no_usb_suspend: true,
    }
}

/// A sink that offers `modes`, in a contract.
fn modal(modes: Vec<SvidModes<'static>>, script: impl FnOnce(&Port, &mut dyn FnMut(), &mut Dfp)) {
    let port = Port {
        identity: Some(identity()),
        modes,
        ..Port::default()
    };
    replay_on(port, modal_config(), |port, poll| {
        port.contract(poll);
        // CAPS, ACCEPT and PS_RDY had the IDs 0 to 2.
        script(port, poll, &mut Dfp { id: 3, role: 0xa0 });
    });
}

/// The DFP has entered the first mode.
fn active(script: impl FnOnce(&Port, &mut dyn FnMut(), &mut Dfp)) {
    modal(vec![LOCAL], |port, poll, dfp| {
        port.mode_decision.set(Some(ModeDecision::Entered));
        assert_eq!(dfp.ask(port, poll, &[ENTER_MODE]), [ENTER_MODE | ACK]);
        assert_eq!(port.events.take(), [Event::Mode(Entered(MODE))]);
        port.asked.take();
        script(port, poll, dfp);
    });
}

// 6.4.12.4, 8.6.2: twelve SVIDs per page, and a new start with the identity
#[test]
fn svids_are_reported_in_pages() {
    let list = |count: u16| -> Vec<_> {
        (1..=count)
            .map(|svid| SvidModes {
                svid,
                vdos: &[0x11],
            })
            .collect()
    };
    let ack = DISCOVER_SVIDS | ACK;
    let full: Vec<u32> = [ack]
        .into_iter()
        .chain((0..6).map(|i| (2 * i + 1) << 16 | (2 * i + 2)))
        .collect();
    for (count, pages) in [
        (1, vec![vec![ack, 0x1_0000]]),
        (2, vec![vec![ack, 0x1_0002, 0]]),
        (3, vec![vec![ack, 0x1_0002, 0x3_0000]]),
        (12, vec![full.clone(), vec![ack, 0]]),
        (13, vec![full.clone(), vec![ack, 0xd_0000]]),
    ] {
        modal(list(count), |port, poll, dfp| {
            // The list starts again after its end.
            for page in pages.iter().chain(&pages) {
                assert_eq!(dfp.ask(port, poll, &[DISCOVER_SVIDS]), *page);
            }
            dfp.ask(port, poll, &[DISCOVER_SVIDS]);
            dfp.ask(port, poll, &[0xff00_a801]);
            assert_eq!(dfp.ask(port, poll, &[DISCOVER_SVIDS]), pages[0]);
        });
    }
    // Both kinds of reset start it again as well.
    for hard in [true, false] {
        modal(list(13), |port, poll, dfp| {
            let page = dfp.ask(port, poll, &[DISCOVER_SVIDS]);
            if hard {
                port.signaled.set(true);
                poll();
                advance(1_000);
                poll();
                port.contract(poll);
                dfp.id = 3;
            } else {
                dfp.control(port, 14); // Data_Reset
                poll();
                advance(230);
                dfp.control(port, 15); // Data_Reset_Complete
                poll();
                assert_eq!(port.take_tx().len(), 1);
            }
            assert_eq!(dfp.ask(port, poll, &[DISCOVER_SVIDS]), page);
        });
    }
}

// 8.6.3, 8.6
#[test]
fn modes_are_reported_for_known_svids_only() {
    modal(vec![LOCAL], |port, poll, dfp| {
        let ack = [SVID | 0xa843, 0x11, 0x22];
        assert_eq!(dfp.ask(port, poll, &[SVID | 0xa803]), ack);
        // SVDM 1.0 for a PD 2.0 style request.
        let ack = [SVID | 0x8043, 0x11, 0x22];
        assert_eq!(dfp.ask(port, poll, &[SVID | 0x8003]), ack);
        // The request has no objects.
        let extra = [SVID | 0xa803, 5];
        assert_eq!(dfp.ask(port, poll, &extra), [SVID | 0xa883]);
        for (request, nak) in [
            (0x1234_a803, 0x1234_a883),
            (0xff00_a803, 0xff00_a883),
            (SVID | 0xa802, SVID | 0xa882),
        ] {
            assert_eq!(dfp.ask(port, poll, &[request]), [nak]);
        }
    });
}

// 9.2.25.1, Table 8.1
#[test]
fn the_policy_decides_about_a_mode() {
    modal(vec![LOCAL], |port, poll, dfp| {
        let second = ENTER_MODE + 0x100;
        for (decision, answer) in [(ModeDecision::Nak, NAK), (ModeDecision::Busy, BUSY)] {
            port.mode_decision.set(Some(decision));
            assert_eq!(dfp.ask(port, poll, &[second, 0x55]), [second | answer]);
            assert_eq!(port.asked.take(), [[SVID | 2, 0x55]]);
            assert_eq!(port.events.take(), []);
        }
        // Not even a question for the policy: no such mode, or a bad request.
        port.mode_decision.set(Some(ModeDecision::Entered));
        for request in [
            [ENTER_MODE & !0x700].as_slice(),
            &[ENTER_MODE + 0x200],
            &[ENTER_MODE | 0x700],
            &[ENTER_MODE & 0xffff | 0x1234_0000],
            &[ENTER_MODE, 1, 2],
        ] {
            let answer = dfp.ask(port, poll, request);
            assert_eq!(answer, [request[0] | NAK]);
        }
        assert!(port.asked.take().is_empty());
        assert_eq!(port.events.take(), []);
        // Modes in parallel.
        assert_eq!(dfp.ask(port, poll, &[ENTER_MODE]), [ENTER_MODE | ACK]);
        assert_eq!(dfp.ask(port, poll, &[second]), [second | ACK]);
        let both = [
            Entered(MODE),
            Entered(AltMode {
                position: 2,
                ..MODE
            }),
        ];
        assert_eq!(mode_events(port), both);
    });
}

// tVDMEnterMode, tVDMExitMode: 25 ms. tVDMReceiverResponse: 15 ms
#[test]
fn slow_application_costs_the_mode_but_not_the_deadline() {
    active(|port, poll, dfp| {
        port.mode_ms.set(500);
        port.svid_answer.set(Some(VdmAnswer::Nak));
        let mut late = |limit: u64, request: u32, answer: u32| {
            dfp.feed(port, &[request]);
            for _ in 0..limit {
                poll();
                if !port.tx.borrow().is_empty() {
                    assert_eq!(sent(port), [answer]);
                    return;
                }
                advance(1);
            }
            panic!("no answer to {request:#x} within {limit} ms");
        };
        late(15, STATUS_UPDATE, STATUS_UPDATE | BUSY);
        late(25, EXIT_MODE, EXIT_MODE | ACK);
        late(25, ENTER_MODE, ENTER_MODE | BUSY);
        assert_eq!(mode_events(port), [Exited(MODE)]);
        port.mode_ms.set(5);
        dfp.feed(port, &[ENTER_MODE]);
        poll();
        assert!(port.take_tx().is_empty(), "the pins are not ready yet");
        advance(5);
        poll();
        assert_eq!(sent(port), [ENTER_MODE | ACK]);
    });
}

/// SVDM 1.0.
const LEGACY_ENTER: u32 = SVID | 0x8104;

/// A sink with modes in a contract with a PD 2.0 source.
fn legacy(script: impl FnOnce(&Port, &mut dyn FnMut(), &mut Dfp)) {
    let port = Port {
        identity: Some(identity()),
        modes: vec![LOCAL],
        ..Port::default()
    };
    replay_on(port, modal_config(), |port, poll| {
        port.feed(&[&[0x61, 0x11, 0x2c, 0x91, 1, 0], &[0x63, 3], &[0x66, 5]]);
        poll();
        assert!(matches!(
            port.events.take().last(),
            Some(Event::Contract(_))
        ));
        port.take_tx();
        script(port, poll, &mut Dfp { id: 3, role: 0x60 });
    });
}

// PD 2.0 6.4.4.2, 6.4.4.3.4 and 6.4.4.3.6
#[test]
fn a_pd_2_sink_follows_the_mode_rules_of_pd_2() {
    legacy(|port, poll, dfp| {
        // PD 2.0 forbids BUSY here.
        port.mode_decision.set(Some(ModeDecision::Busy));
        let answer = dfp.ask(port, poll, &[LEGACY_ENTER]);
        assert_eq!(answer, [LEGACY_ENTER | NAK]);
        port.mode_decision.set(Some(ModeDecision::Entered));
        let answer = dfp.ask(port, poll, &[LEGACY_ENTER]);
        assert_eq!(answer, [LEGACY_ENTER | ACK]);
        assert_eq!(port.events.take(), [Event::Mode(Entered(MODE))]);
        // Only the DFP may ask for anything.
        let command = SvidCommand::new(MODE, 16, &[]).unwrap();
        port.command
            .set(Some(Command::Mode(ModeCommand::Svid(command))));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        // Attention: 250 ms apart, and at most ten in ten seconds.
        let mut attention = |allowed: bool| {
            let command = ModeCommand::Attention(MODE, None);
            port.command.set(Some(Command::Mode(command)));
            poll();
            if allowed {
                assert_eq!(sent(port), [SVID | 0x8106]);
                assert_eq!(port.events.take(), [Event::Mode(AttentionSent(MODE))]);
            } else {
                assert_eq!(port.events.take(), [Event::InvalidCommand]);
            }
        };
        for _ in 0..10 {
            attention(true);
            advance(249);
            attention(false);
            advance(1);
        }
        advance(7_499);
        attention(false);
        advance(1);
        attention(true);
    });
}

// PD 2.0 6.4.4.2: a VDM exchange may be interrupted at any time
#[test]
fn a_pd_2_source_may_interrupt_the_application() {
    legacy(|port, poll, dfp| {
        port.mode_ms.set(10);
        dfp.feed(port, &[LEGACY_ENTER]);
        poll();
        advance(5);
        dfp.control(port, 8); // Get_Sink_Cap
        poll();
        assert_eq!(port.take_tx()[0][0], 0x44); // Sink_Capabilities
        assert_eq!(port.events.take(), [Event::Interrupted]);
        advance(20);
        poll();
        assert!(port.take_tx().is_empty());
    });
}

// PD 2.0 6.4.4.2.3: version 1.0 from the first message on
#[test]
fn a_pd_2_source_gets_no_newer_vdms() {
    legacy(|port, poll, dfp| {
        port.accept_data.set(true);
        dfp.control(port, 9); // DR_Swap
        poll();
        port.take_tx();
        port.command.set(Some(Command::DiscoverIdentity));
        poll();
        assert_eq!(sent(port), [0xff00_8001]);
    });
}

// The application needs time, but neither a reset nor the partner waits.
#[test]
fn the_line_is_heard_while_the_application_works() {
    active(|port, poll, dfp| {
        port.mode_ms.set(10);
        // Anything else from the DFP is an error now (Table 7.1).
        dfp.feed(port, &[ENTER_MODE + 0x100]);
        poll();
        advance(5);
        dfp.control(port, 24); // Get_Revision
        poll();
        assert_eq!(port.take_tx(), [[0x8d, 0]]); // Soft_Reset
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
    active(|port, poll, dfp| {
        port.mode_ms.set(10);
        for request in [ENTER_MODE + 0x100, STATUS_UPDATE, EXIT_MODE] {
            port.events.take();
            dfp.feed(port, &[request]);
            poll();
            advance(5);
            port.signaled.set(true);
            poll();
            let events = port.events.take();
            assert!(events.contains(&Event::HardReset), "{events:?}");
            assert!(port.take_tx().is_empty());
            advance(1_000);
            poll();
            port.contract(poll);
            port.mode_ms.set(0);
            dfp.id = 3;
            dfp.ask(port, poll, &[ENTER_MODE]);
            port.mode_ms.set(10);
        }
    });
}

// 9.2.25.2, 8.6.5: NAK only for a mode that is not active
#[test]
fn modes_are_exited_one_by_one_or_all_at_once() {
    active(|port, poll, dfp| {
        let second = AltMode {
            position: 2,
            ..MODE
        };
        dfp.ask(port, poll, &[ENTER_MODE + 0x100]);
        port.events.take();
        assert_eq!(dfp.ask(port, poll, &[EXIT_MODE]), [EXIT_MODE | ACK]);
        assert_eq!(port.events.take(), [Event::Mode(Exited(MODE))]);
        assert_eq!(dfp.ask(port, poll, &[EXIT_MODE]), [EXIT_MODE | NAK]);
        dfp.ask(port, poll, &[ENTER_MODE]);
        port.events.take();
        let all = EXIT_MODE | 0x700;
        assert_eq!(dfp.ask(port, poll, &[all]), [all | ACK]);
        let mut ended = mode_events(port);
        ended.sort_by_key(|event| format!("{event:?}"));
        assert_eq!(ended, [Exited(MODE), Exited(second)]);
        assert_eq!(dfp.ask(port, poll, &[all]), [all | NAK]);
    });
}

// 8.6.4: the mode is entered before the ACK, and only the DFP ends it
#[test]
fn a_lost_goodcrc_does_not_undo_the_entry() {
    modal(vec![LOCAL], |port, poll, dfp| {
        port.mode_decision.set(Some(ModeDecision::Entered));
        port.tx_error.set(Some(TxError::NoGoodCrc));
        dfp.feed(port, &[ENTER_MODE]);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::Mode(Entered(MODE)), Event::SoftReset]
        );
    });
    // The DFP tries again if it missed the ACK, and starts afresh.
    active(|port, poll, dfp| {
        assert_eq!(dfp.ask(port, poll, &[ENTER_MODE]), [ENTER_MODE | ACK]);
        assert_eq!(mode_events(port), [Exited(MODE), Entered(MODE)]);
    });
}

#[test]
fn no_more_modes_than_can_be_tracked() {
    let list = (1..=9).map(|svid| SvidModes { svid, vdos: &[1] });
    modal(list.collect(), |port, poll, dfp| {
        port.mode_decision.set(Some(ModeDecision::Entered));
        for svid in 1..=8 {
            let request = svid << 16 | 0xa904;
            assert_eq!(dfp.ask(port, poll, &[request]), [request | ACK]);
        }
        let request = 9 << 16 | 0xa904;
        assert_eq!(dfp.ask(port, poll, &[request]), [request | BUSY]);
    });
}

// 8.6.6; 8.5: a UFP may start anything but Enter Mode and Exit Mode
#[test]
fn a_ufp_uses_a_mode_but_does_not_control_it() {
    active(|port, poll, dfp| {
        port.command
            .set(Some(Command::Mode(ModeCommand::Attention(MODE, Some(5)))));
        poll();
        assert_eq!(sent(port), [ATTENTION, 5]);
        assert_eq!(port.events.take(), [Event::Mode(AttentionSent(MODE))]);
        let command = SvidCommand::new(MODE, 16, &[]).unwrap();
        port.command
            .set(Some(Command::Mode(ModeCommand::Svid(command))));
        poll();
        assert_eq!(sent(port), [STATUS_UPDATE]);
        dfp.feed(port, &[STATUS_UPDATE | ACK, 6]);
        poll();
        let answer = VdmAnswer::Ack(Objects::new(&[6]).unwrap());
        assert_eq!(mode_events(port), [Answer(MODE, 16, answer)]);
        let vendor = VendorMessage::new(0x8087, 0, &[]).unwrap();
        for command in [
            ModeCommand::Exit(MODE),
            ModeCommand::ExitAll(ModeTarget::Partner),
            ModeCommand::Vendor(ModeTarget::Partner, vendor),
        ] {
            port.command.set(Some(Command::Mode(command)));
            poll();
            assert_eq!(port.events.take(), [Event::InvalidCommand]);
        }
        // Attention without an active mode means nothing.
        dfp.feed(port, &[ATTENTION + 0x100, 1]);
        dfp.feed(port, &[ATTENTION, 1]);
        poll();
        assert!(port.take_tx().is_empty());
        assert_eq!(mode_events(port), [Attention(MODE, Some(1))]);
    });
}

// 8.5: NAK for what is not recognized
#[test]
fn svid_commands_reach_the_policy_with_their_vdos() {
    active(|port, poll, dfp| {
        let answer = VdmAnswer::Ack(Objects::new(&[7, 8]).unwrap());
        port.svid_answer.set(Some(answer));
        // The SVID owns the minor version and the object position.
        let request = SVID | 0xb312;
        assert_eq!(dfp.ask(port, poll, &[request, 3]), [request | ACK, 7, 8]);
        assert_eq!(port.asked.take(), [[request, 3]]);
        port.svid_answer.set(Some(VdmAnswer::Busy));
        assert_eq!(dfp.ask(port, poll, &[request]), [request | BUSY]);
        port.asked.take();
        let unknown = 0x1234_a910;
        assert_eq!(dfp.ask(port, poll, &[unknown]), [unknown | NAK]);
        assert!(port.asked.take().is_empty());
        let six = [1, 2, 3, 4, 5, 6];
        let answer = VdmAnswer::Ack(Objects::new(&six).unwrap());
        port.svid_answer.set(Some(answer));
        let whole = [[request | ACK].as_slice(), &six].concat();
        assert_eq!(dfp.ask(port, poll, &[request]), whole);
    });
    // The SVID decides which commands work before a mode is entered.
    modal(vec![LOCAL], |port, poll, dfp| {
        port.svid_answer.set(Some(VdmAnswer::Busy));
        let answer = dfp.ask(port, poll, &[STATUS_UPDATE]);
        assert_eq!(answer, [STATUS_UPDATE | BUSY]);
        assert_eq!(port.asked.take(), [[STATUS_UPDATE]]);
    });
}

// 8.4, Table 7.2
#[test]
fn vendor_messages_are_answered_for_active_modes_only() {
    active(|port, poll, dfp| {
        let reply = VendorMessage::new(0x8087, 2, &[9]).unwrap();
        port.vendor_answer.set(Some(VendorAnswer::Reply(reply)));
        assert_eq!(dfp.ask(port, poll, &[0x8087_0001, 4]), [0x8087_0002, 9]);
        assert_eq!(port.asked.take(), [[0x8087_0001, 4]]);
        port.vendor_answer.set(Some(VendorAnswer::Received));
        dfp.feed(port, &[0x8087_0001]);
        poll();
        assert!(port.take_tx().is_empty());
        port.vendor_answer.set(None);
        port.asked.take();
        for svid in [0x8087, 0x1234] {
            dfp.feed(port, &[svid << 16]);
            poll();
            assert_eq!(port.take_tx()[0][0], 0x90); // Not_Supported
        }
        assert_eq!(port.asked.take(), [[0x8087_0000]]);
    });
}

// 7.12.1, 8.7.3
#[test]
fn resets_and_swaps_end_modes_as_the_specification_says() {
    active(|port, poll, dfp| {
        dfp.id = 0;
        dfp.control(port, 13); // Soft_Reset
        port.feed(&[CAPS, ACCEPT, PS_RDY]);
        poll();
        assert_eq!(mode_events(port), []);
        port.accept_data.set(true);
        dfp.id = 3;
        dfp.control(port, 9); // DR_Swap
        poll();
        assert_eq!(port.hard_resets.get(), 1);
        assert_eq!(
            port.events.take(),
            [Event::HardReset, Event::Mode(Exited(MODE))]
        );
    });
}

// ---- As DFP ----

#[test]
fn a_sink_controls_modes_as_dfp() {
    replay(|port, poll| {
        port.contract(poll);
        port.accept_data.set(true);
        let mut source = Dfp { id: 3, role: 0xa0 };
        source.control(port, 9);
        poll();
        // From now on the source is the UFP.
        let mut source = Dfp { id: 4, role: 0x80 };
        port.take_tx();
        port.events.take();
        port.command.set(Some(Command::DiscoverIdentity));
        poll();
        source.feed(port, &[0xff00_a841, 0x5440_1234, 0, 0, 0x6100_0010]);
        poll();
        port.events.take();
        let discover = Command::DiscoverSvids(DiscoveryTarget::Partner);
        port.command.set(Some(discover));
        poll();
        source.feed(port, &[DISCOVER_SVIDS | ACK, SVID]);
        poll();
        let [Event::Svids(page)] = port.events.take()[..] else {
            panic!("expected Svids")
        };
        let entry = page.iter().next().unwrap().enter(1);
        port.take_tx();
        let enter = Command::Mode(ModeCommand::Enter(entry));

        // Lost arbitration: nothing was sent, and the pins go back to USB.
        port.tx_error.set(Some(TxError::Discarded));
        port.command.set(Some(enter));
        poll();
        port.take_tx();
        let failed = Event::Mode(Failed(MODE, ModeError::Interrupted));
        source.control(port, 24); // Get_Revision
        poll();
        assert_eq!(port.events.take(), [Event::Interrupted, failed]);
        assert_eq!(port.take_tx()[0][0], 0xac); // Revision

        port.command.set(Some(enter));
        poll();
        assert_eq!(sent(port), [ENTER_MODE]);
        source.feed(port, &[ENTER_MODE | ACK]);
        poll();
        assert_eq!(port.events.take(), [Event::Mode(Entered(MODE))]);

        // A DFP does not follow anybody.
        source.feed(port, &[ENTER_MODE]);
        poll();
        assert_eq!(sent(port), [ENTER_MODE | NAK]);
        port.command.set(Some(Command::SwapDataRole));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);

        let exit = ModeCommand::ExitAll(ModeTarget::Partner);
        port.command.set(Some(Command::Mode(exit)));
        poll();
        assert_eq!(sent(port), [EXIT_MODE | 0x700]);
        advance(50);
        poll();
        assert_eq!(port.events.take(), [Event::Mode(Exited(MODE))]);
    });
}

/// The plug does not know that the partner's message came first. Nobody can
/// tell whether it has left the mode, so the application asks again.
#[test]
fn a_displaced_exit_can_be_repeated() {
    replay(|port, poll| {
        active_cable(port, poll, true);
        port.accept_data.set(true);
        // CAPS, ACCEPT, PS_RDY and the Accept of VCONN_Swap had the IDs 0 to 3.
        Dfp { id: 4, role: 0xa0 }.control(port, 9); // DR_Swap
        poll();
        let mut source = Dfp { id: 5, role: 0x80 };
        let mut plug = Dfp { id: 2, role: 0x80 };
        port.take_tx();
        port.events.take();
        let request = |port: &Port| {
            let sent = port.cable_tx.take();
            assert_eq!(sent.len(), 1, "{sent:x?}");
            u32::from_le_bytes(sent[0][2..6].try_into().unwrap())
        };
        let mut answer = |port: &Port, poll: &mut dyn FnMut(), words: &[u32]| {
            port.cable(&plug.frame(VDM, words));
            poll();
        };
        let discover = Command::DiscoverSvids(DiscoveryTarget::Cable);
        port.command.set(Some(discover));
        poll();
        let asked = request(port);
        answer(port, poll, &[asked | ACK, SVID]);
        let [Event::Svids(page)] = port.events.take()[..] else {
            panic!("expected Svids")
        };
        let entry = page.iter().next().unwrap().enter(1);
        let mode = AltMode {
            target: ModeTarget::Cable(CablePlug::Near),
            ..MODE
        };
        port.command
            .set(Some(Command::Mode(ModeCommand::Enter(entry))));
        poll();
        assert_eq!(request(port), ENTER_MODE);
        answer(port, poll, &[ENTER_MODE | ACK]);
        assert_eq!(port.events.take(), [Event::Mode(Entered(mode))]);

        let exit = Command::Mode(ModeCommand::Exit(mode));
        port.cable_displaced.set(true);
        port.command.set(Some(exit));
        poll();
        assert_eq!(request(port), EXIT_MODE);
        assert_eq!(port.events.take(), [Event::Interrupted]);
        source.control(port, 24); // Get_Revision
        poll();
        assert_eq!(port.take_tx()[0][0], 0xac); // Revision
        // Too late to be an answer. The mode counts as active until then.
        answer(port, poll, &[EXIT_MODE | ACK]);
        assert_eq!(port.events.take(), []);
        port.command.set(Some(Command::SwapDataRole));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);

        port.command.set(Some(exit));
        poll();
        assert_eq!(request(port), EXIT_MODE);
        answer(port, poll, &[EXIT_MODE | NAK]);
        assert_eq!(port.events.take(), [Event::Mode(Exited(mode))]);
        assert_eq!(port.hard_resets.get(), 0);
    });
}

// 6.4.12.3.1, B26; 6.4.12.4
#[test]
fn modes_and_identity_must_agree() {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    let entry = |svid, vdos| SvidModes { svid, vdos };
    for (identity, modes, valid) in [
        (Some(identity()), vec![LOCAL], true),
        (None, vec![], true),
        (Some(identity()), vec![], false),
        (None, vec![LOCAL], false),
        (Some(identity()), vec![LOCAL, LOCAL], false),
        (Some(identity()), vec![entry(0, &[1])], false),
        (Some(identity()), vec![entry(0xff00, &[1])], false),
        (Some(identity()), vec![entry(1, &[])], false),
        (Some(identity()), vec![entry(1, &[0; 7])], false),
    ] {
        let port = Port {
            identity,
            modes,
            ..Port::default()
        };
        let (mut phy, mut policy) = (&port, &port);
        let mut engine = std::pin::pin!(run(&mut phy, &mut policy, modal_config()));
        let result = engine
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()));
        assert_eq!(result.is_pending(), valid, "{:?}", port.modes);
    }
    // A sink that can be the DFP has to say what it is then.
    let SinkPdo::Fixed(first) = FIVE[0] else {
        unreachable!()
    };
    let spr = [SinkPdo::Fixed(first.with_dual_role_data(true))];
    let port = Port {
        identity: Some(identity()),
        modes: vec![LOCAL],
        ..Port::default()
    };
    let config = Config {
        spr: &spr,
        ..modal_config()
    };
    let (mut phy, mut policy) = (&port, &port);
    let mut engine = std::pin::pin!(run(&mut phy, &mut policy, config));
    let result = engine
        .as_mut()
        .poll(&mut Context::from_waker(Waker::noop()));
    assert!(matches!(
        result,
        Poll::Ready(Err(pd_sink::Error::InvalidConfig))
    ));
}
