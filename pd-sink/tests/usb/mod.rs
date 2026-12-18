//! Enter_USB (§§7.29, 9.2.17) and Data Reset (§§7.1.2, 4.6, 9.2.6) of a sink.

use super::*;
use pd_message::enter_usb::UsbMode;
use pd_message::vdm::{ConnectorType, DfpProduct, UfpProduct, Usb4Speed, UsbData};
use pd_sink::{DataReset, Error, ModeTarget, UsbAnswer};

const ENTER_USB: u8 = 8;
const STARTED: Event = Event::DataReset(DataReset::Started);
const DONE: Event = Event::DataReset(DataReset::Done);
const USB4: EnterUsb = EnterUsb::host(UsbMode::Usb4);

/// A control message from the source with this MessageID, as DFP or UFP.
fn from(role: u8, id: u8, kind: u8) -> [u8; 2] {
    [role | kind, 1 | id << 1]
}

const DFP: u8 = 0xa0;
const UFP: u8 = 0x80;
const ACCEPTED: u8 = 3;
const READY: u8 = 6;
const RESET: u8 = 14;
const COMPLETE: u8 = 15;

fn kinds(port: &Port) -> Vec<u8> {
    port.take_tx().iter().map(|frame| frame[0] & 0x1f).collect()
}

/// The sink becomes the DFP. The source's next MessageID is 4.
fn become_dfp(port: &Port, poll: &mut dyn FnMut()) {
    port.accept_data.set(true);
    port.feed(&[&from(DFP, 3, 9)]);
    poll();
    port.take_tx();
    assert_eq!(port.events.take(), [Event::DataRole(DataRole::Dfp)]);
}

#[test]
fn a_sink_answers_enter_usb_as_ufp_only() {
    replay(|port, poll| {
        port.contract(poll);
        let raw = USB4.raw().to_le_bytes();
        let ask = |role: u8, id: u8| {
            let mut frame = vec![role | ENTER_USB, 0x11 | id << 1];
            frame.extend(raw);
            port.feed(&[&frame]);
        };
        for (id, decision, answer) in [
            (3, UsbDecision::Accept, 3),
            (4, UsbDecision::Reject, 4),
            (5, UsbDecision::Wait, 12),
            (6, UsbDecision::NotSupported, 16),
        ] {
            port.usb_decision.set(Some(decision));
            ask(DFP, id);
            poll();
            assert_eq!(kinds(port), [answer]);
            assert_eq!(port.usb_request.take(), Some(USB4));
        }
        let command = Command::EnterUsb(ModeTarget::Partner, USB4);
        port.command.set(Some(command));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
    });
    replay(|port, poll| {
        port.contract(poll);
        become_dfp(port, poll);
        port.usb_decision.set(Some(UsbDecision::Accept));
        port.command
            .set(Some(Command::EnterUsb(ModeTarget::Partner, USB4)));
        poll();
        let sent = port.take_tx();
        assert_eq!(sent[0][0] & 0x3f, 0x20 | ENTER_USB);
        assert_eq!(sent[0][2..], USB4.raw().to_le_bytes());
        port.feed(&[&from(UFP, 4, ACCEPTED)]);
        poll();
        let accepted = Event::EnterUsb(ModeTarget::Partner, UsbAnswer::Accepted);
        assert_eq!(port.events.take(), [accepted]);
    });
}

// 7.4.5 (tAMSRepeat)
#[test]
fn a_refused_enter_usb_is_not_repeated_within_100_ms() {
    for refusal in [4, 12, 16] {
        replay(|port, poll| {
            port.contract(poll);
            become_dfp(port, poll);
            let command = Command::EnterUsb(ModeTarget::Partner, USB4);
            port.command.set(Some(command));
            poll();
            assert_eq!(kinds(port), [ENTER_USB]);
            port.feed(&[&from(UFP, 4, refusal)]);
            poll();
            port.command.set(Some(command));
            poll();
            advance(99);
            poll();
            assert!(port.take_tx().is_empty(), "{refusal}");
            advance(1);
            poll();
            assert_eq!(kinds(port), [ENTER_USB]);
        });
    }
}

/// A PHY that cannot supply VCONN.
struct WithoutVconn<'a>(&'a Port);

impl Phy for WithoutVconn<'_> {
    type Error = ();

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        self.0.receive(buf).await
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        mode: TxMode,
    ) -> Result<Instant, TxError<()>> {
        self.0.transmit(sop, frame, mode).await
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        self.0.transmit_hard_reset().await
    }
}

impl SinkPhy for WithoutVconn<'_> {
    async fn wait_for_vbus(&mut self, present: bool) -> Result<(), ()> {
        self.0.wait_for_vbus(present).await
    }

    async fn sink_tx_ok(&mut self) -> Result<bool, ()> {
        self.0.sink_tx_ok().await
    }
}

// Table 7.4: VCONN Swap is "Required for ports that support the Data Reset AMS"
#[test]
fn a_port_with_data_reset_never_ignores_vconn_swap() {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    for (no_data_reset, answer) in [(false, 4), (true, 16)] {
        MockDriver::get().reset();
        let port = Port::default();
        port.no_data_reset.set(no_data_reset);
        let config = Config {
            spr: &[SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000)))],
            epr: &[],
            extended: SinkCapsExtended {
                spr_pdp_w: [1, 5, 10],
                ..Default::default()
            },
            no_usb_suspend: true,
        };
        let (mut phy, mut policy) = (WithoutVconn(&port), &port);
        let mut run = std::pin::pin!(run(&mut phy, &mut policy, config));
        port.feed(&[CAPS, ACCEPT, PS_RDY, &from(DFP, 3, 11)]);
        let polled = run.as_mut().poll(&mut Context::from_waker(Waker::noop()));
        assert!(polled.is_pending());
        assert_eq!(kinds(&port).last(), Some(&answer));
    }
}

// 9.2.6.2: the usual case, the source is DFP and sources VCONN
#[test]
fn a_sink_waits_for_the_end_of_a_data_reset() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&from(DFP, 3, RESET)]);
        poll();
        assert_eq!(kinds(port), [ACCEPTED]);
        assert_eq!(port.events.take(), [STARTED]);
        advance(230);
        port.feed(&[&from(DFP, 4, COMPLETE)]);
        poll();
        assert_eq!(port.events.take(), [DONE]);

        port.command.set(Some(Command::ResetData));
        poll();
        assert_eq!(kinds(port), [RESET]);
        port.feed(&[&from(DFP, 5, ACCEPTED)]);
        poll();
        advance(230);
        port.feed(&[&from(DFP, 6, COMPLETE)]);
        poll();
        assert_eq!(port.events.take(), [STARTED, DONE]);
        assert!(port.take_tx().is_empty() && port.vconn.borrow().is_empty());
    });
}

fn take_vconn(port: &Port, poll: &mut dyn FnMut(), role: u8, id: u8) {
    port.accept_vconn.set(true);
    port.feed(&[&from(role, id, 11)]);
    poll();
    assert_eq!(kinds(port), [ACCEPTED, READY]);
    assert_eq!(port.vconn.take(), [true]);
    port.events.take();
}

#[test]
fn a_ufp_with_vconn_turns_it_off_first() {
    replay(|port, poll| {
        port.contract(poll);
        take_vconn(port, poll, DFP, 3);
        port.feed(&[&from(DFP, 4, RESET)]);
        poll();
        assert_eq!(kinds(port), [ACCEPTED, READY]);
        assert_eq!(port.vconn.take(), [false]);
        advance(230);
        port.feed(&[&from(DFP, 5, COMPLETE)]);
        poll();
        assert_eq!(
            port.events.take(),
            [STARTED, Event::VconnSource(false), DONE]
        );
    });
}

// 9.2.6.1.3, 4.6: as DFP the sink ends up with VCONN
#[test]
fn a_sink_as_dfp_performs_the_data_reset() {
    for own in [true, false] {
        replay(|port, poll| {
            port.contract(poll);
            become_dfp(port, poll);
            if own {
                port.command.set(Some(Command::ResetData));
                poll();
                assert_eq!(kinds(port), [RESET]);
                port.feed(&[&from(UFP, 4, ACCEPTED)]);
            } else {
                port.feed(&[&from(UFP, 4, RESET)]);
            }
            poll();
            port.take_tx();
            advance(60);
            poll();
            assert!(port.vconn.borrow().is_empty());
            port.feed(&[&from(UFP, 5, READY)]);
            poll();
            advance(9);
            poll();
            assert!(port.vconn.borrow().is_empty(), "tVCONNReapplied");
            advance(10);
            poll();
            assert_eq!(port.vconn.take(), [true]);
            advance(120);
            poll();
            assert!(port.take_tx().is_empty(), "tDataReset");
            advance(35);
            poll();
            assert_eq!(kinds(port), [COMPLETE]);
            let expected = [STARTED, Event::VconnSource(true), DONE];
            assert_eq!(port.events.take(), expected);

            // The next one starts with this port as the VCONN Source.
            port.feed(&[&from(UFP, 6, RESET)]);
            poll();
            assert_eq!(kinds(port), [ACCEPTED]);
            assert_eq!(port.vconn.take(), [false]);
            advance(20);
            poll();
            assert_eq!(port.vconn.take(), [true]);
            advance(210);
            poll();
            assert_eq!(kinds(port), [COMPLETE]);
            assert_eq!(port.events.take(), [STARTED, DONE]);
        });
    }
}

// 9.2.6: ErrorRecovery instead of a Soft or Hard Reset
#[test]
fn a_data_reset_that_stops_halfway_ends_the_run() {
    let failed = |exit: Exit| matches!(exit, Poll::Ready(Err(Error::DataResetFailed)));
    let attached = |poll: &mut dyn FnMut() -> Exit, port: &Port| {
        port.feed(&[CAPS, ACCEPT, PS_RDY]);
        assert!(poll().is_pending());
        port.take_tx();
    };
    for answer in [None, Some(4), Some(12), Some(24), Some(13)] {
        let port = Port::default();
        replay_to_exit(&port, |poll| {
            attached(poll, &port);
            port.command.set(Some(Command::ResetData));
            assert!(poll().is_pending());
            match answer {
                Some(kind) => port.feed(&[&from(DFP, 3, kind)]),
                None => advance(50),
            }
            assert!(failed(poll()), "{answer:?}");
        });
        assert_eq!(port.hard_resets.get(), 0);
    }
    // tDataResetFailUFP, and a message that has no place here.
    for (ms, stray) in [(440, None), (560, None), (20, Some(24))] {
        let port = Port::default();
        replay_to_exit(&port, |poll| {
            attached(poll, &port);
            port.feed(&[&from(DFP, 3, RESET)]);
            assert!(poll().is_pending());
            advance(ms);
            if let Some(kind) = stray {
                port.feed(&[&from(DFP, 4, kind)]);
            }
            assert_eq!(failed(poll()), ms != 440, "{ms} {stray:?}");
        });
    }
}

#[test]
fn a_sink_without_data_reset_says_so() {
    replay(|port, poll| {
        port.contract(poll);
        port.no_data_reset.set(true);
        port.command.set(Some(Command::ResetData));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        port.feed(&[&from(DFP, 3, RESET), &from(DFP, 4, COMPLETE)]);
        poll();
        assert_eq!(kinds(port), [16, 16]);
        port.no_data_reset.set(false);
        port.command.set(Some(Command::ResetData));
        poll();
        port.feed(&[&from(DFP, 5, 16)]);
        poll();
        assert_eq!(port.events.take(), [Event::NotSupported]);
    });
}

// 7.1.2: "USB4 Mode capable ports Shall support the Data_Reset Message"
#[test]
fn a_usb4_sink_needs_data_reset() {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    let usb = UsbData::Usb4 {
        speed: Usb4Speed::Gen3,
        usb3: None,
    };
    for data_reset in [true, false] {
        let port = Port {
            identity: Some(PortIdentity {
                ufp: Some(UfpProduct::Hub(usb)),
                ..PortIdentity::dfp(DfpProduct::Hub(usb), ConnectorType::Receptacle, 0x0100)
            }),
            ..Port::default()
        };
        port.no_data_reset.set(!data_reset);
        let first = SinkFixed::new(Mv(5_000), Ma(1_000))
            .with_usb_communications_capable(true)
            .with_dual_role_data(true);
        let config = Config {
            spr: &[SinkPdo::Fixed(first)],
            epr: &[],
            extended: SinkCapsExtended {
                spr_pdp_w: [1, 5, 15],
                ..Default::default()
            },
            no_usb_suspend: true,
        };
        let (mut phy, mut policy) = (&port, &port);
        let mut run = std::pin::pin!(run(&mut phy, &mut policy, config));
        let polled = run.as_mut().poll(&mut Context::from_waker(Waker::noop()));
        let refused = matches!(polled, Poll::Ready(Err(Error::InvalidConfig)));
        assert_eq!(refused, !data_reset, "{polled:?}");
    }
}
