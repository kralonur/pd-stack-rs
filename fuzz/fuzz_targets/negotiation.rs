//! Fuzz SOP traffic, timeout races and recovery with a single outstanding RX.
//! Each step is a delay index (top 3 bits) and frame length (low 5 bits):
//! 0 advances time only, 1..30 carries raw bytes, 31 signals Hard Reset.
#![no_main]

use std::cell::Cell;
use std::future::poll_fn;
use std::task::{Context, Poll, Waker};

use critical_section as _;
use embassy_time::{Duration, Instant, MockDriver};
use libfuzzer_sys::fuzz_target;
use pd_message::header::{ControlType as C, DataType as D};
use pd_message::pdo::{Pps, SinkFixed, SinkPdo};
use pd_message::status::SinkCapsExtended;
use pd_message::units::{Milliamps as Ma, Millivolts as Mv};
use pd_message::{Header, Message, MessageType, SpecRevision};
use pd_phy::{Phy, Received, RxError, SinkPhy, Sop, TxError, TxMode};
use pd_sink::{Capabilities, Config, Demand, Error, Event, Policy, Request, run};

// Synthetic 5 V fixed and 5–11 V PPS, 3 A each. Start waiting for Accept.
const CAPS: &[u8] = &[0xa1, 0x21, 0x2c, 0x91, 1, 0, 0x3c, 0x32, 0xdc, 0xc0];
// Independent expectations in ms for the engine's tSenderResponse and
// SPR tPSTransition (PD 2.0 §6.5.2 and PD 3.3 Table 7.10).
const LEGACY_MS: u64 = 27;
const RESPONSE_MS: u64 = 40;
const TRANSITION_MS: u64 = 500;
// Probe deadlines on both sides, including the local four-second PPS refresh.
const DELAYS: [u64; 8] = [
    0,
    1,
    LEGACY_MS,
    RESPONSE_MS - 1,
    RESPONSE_MS,
    TRANSITION_MS - 1,
    TRANSITION_MS,
    4_000,
];

#[derive(Default)]
struct Port<'a> {
    frame: Cell<Option<&'a [u8]>>,
    received: Cell<Option<Header>>,
    last_rx_id: Cell<Option<u8>>,
    tx_id: Cell<u8>,
    hard_reset: Cell<bool>,
    requested: Cell<Option<(u32, Instant)>>,
    accepted: Cell<Option<(Request, Instant)>>,
}

impl Phy for &Port<'_> {
    type Error = ();

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        let frame = poll_fn(|_| self.frame.take().map_or(Poll::Pending, Poll::Ready)).await;
        if frame.is_empty() {
            return Err(RxError::HardReset);
        }
        buf[..frame.len()].copy_from_slice(frame);
        // §9.1.2.3.4 compares consecutive MessageIDs. Ignored messages
        // can wrap the counter between Accept and PS_RDY.
        self.received.set(None);
        if let Some(header) = frame.first_chunk().copied().map(Header::from_bytes)
            && !(frame.len() == pd_message::HEADER_LEN
                && header.message_type() == MessageType::Control(C::GoodCrc))
        {
            // Even if it crosses our own, the partner's Soft_Reset restarts
            // the count for the Accept that answers it (§9.2.5.2.2).
            if frame.len() == pd_message::HEADER_LEN
                && header.message_type() == MessageType::Control(C::SoftReset)
            {
                self.tx_id.set(0);
            }
            // An ignored reserved chunk still consumes an ID. Only an
            // exact two-byte control frame can grant power.
            let id = header.message_id();
            if self.last_rx_id.replace(Some(id)) != Some(id)
                && frame.len() == pd_message::HEADER_LEN
            {
                self.received.set(Some(header));
            }
        }
        Ok(Received {
            sop: Sop::Sop,
            len: frame.len(),
            acknowledged_at: Instant::now(),
        })
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        _: TxMode,
    ) -> Result<Instant, TxError<()>> {
        let msg = Message::parse(frame).unwrap();
        assert_eq!(sop, Sop::Sop);
        assert_eq!(msg.header.message_id(), self.tx_id.get());
        self.tx_id.set((self.tx_id.get() + 1) % 8);
        let now = Instant::now();
        if msg.message_type() == MessageType::Data(D::Request) {
            let &[rdo] = msg.objects() else {
                panic!("invalid SPR request")
            };
            let timeout_ms = match msg.header.revision().unwrap() {
                SpecRevision::Rev2 => LEGACY_MS,
                SpecRevision::Rev3 => RESPONSE_MS,
            };
            self.requested
                .set(Some((rdo, now + Duration::from_millis(timeout_ms))));
        }
        Ok(now)
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        Ok(())
    }
}

impl SinkPhy for &Port<'_> {
    async fn sink_tx_ok(&mut self) -> Result<bool, ()> {
        Ok(true)
    }
    async fn wait_for_vbus(&mut self, _: bool) -> Result<(), ()> {
        Ok(())
    }
}

impl Policy for &Port<'_> {
    fn select(&mut self, caps: &Capabilities) -> Option<Request> {
        caps.offers()
            .find_map(|(pos, _)| caps.request(pos, Demand::Pps(Mv(9_000), Ma(2_000)), false))
    }

    fn event(&mut self, event: Event) {
        match event {
            Event::Transition { request, .. } => {
                let accept = self.received.take().unwrap();
                assert_eq!(accept.message_type(), MessageType::Control(C::Accept));
                let (rdo, until) = self.requested.take().unwrap();
                assert_eq!(request.rdo().0, rdo);
                assert!(Instant::now() < until);
                assert!(self.accepted.get().is_none());
                self.accepted.set(Some((request, Instant::now())));
            }
            Event::Contract(request) => {
                let ready = self.received.take().unwrap();
                assert_eq!(ready.message_type(), MessageType::Control(C::PsRdy));
                let (expected, at) = self.accepted.take().unwrap();
                assert_eq!(request, expected);
                assert!(Instant::now() < at + Duration::from_millis(TRANSITION_MS));
            }
            Event::HardReset | Event::SoftReset => {
                self.hard_reset.set(event == Event::HardReset);
                self.tx_id.set(0);
                self.last_rx_id.set(None);
                self.requested.set(None);
                self.accepted.set(None);
            }
            Event::Rejected | Event::Wait => self.requested.set(None),
            _ => {}
        }
    }
}

fuzz_target!(|input: &[u8]| {
    let config = Config {
        spr: &[
            SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000))),
            SinkPdo::Pps(Pps::new(Mv(5_000), Mv(11_000), Ma(2_000))),
        ],
        epr: &[],
        extended: SinkCapsExtended {
            spr_pdp_w: [1, 10, 22],
            ..Default::default()
        },
        no_usb_suspend: true,
    };
    let clock = MockDriver::get();
    clock.reset();
    let port = Port::default();
    let (mut phy, mut policy) = (&port, &port);
    let mut engine = std::pin::pin!(run(&mut phy, &mut policy, config));
    let mut cx = Context::from_waker(Waker::noop());
    port.frame.set(Some(CAPS));
    assert!(engine.as_mut().poll(&mut cx).is_pending());
    assert!(port.requested.get().is_some());

    let mut bytes = input;
    while let Some((&step, rest)) = bytes.split_first() {
        bytes = rest;
        clock.advance(Duration::from_millis(DELAYS[usize::from(step >> 5)]));
        port.received.set(None);
        port.frame.set(match usize::from(step & 31) {
            0 => None,
            31 => Some(&[]),
            n => {
                let Some((frame, tail)) = bytes.split_at_checked(n) else {
                    break;
                };
                bytes = tail;
                Some(frame)
            }
        });
        // This PHY stamps a frame at poll time. Once a power deadline
        // expires, unrelated traffic must not downgrade recovery to Soft_Reset.
        let now = Instant::now();
        let expired = port.requested.get().is_some_and(|(_, until)| now >= until)
            || port
                .accepted
                .get()
                .is_some_and(|(_, at)| now >= at + Duration::from_millis(TRANSITION_MS));
        port.hard_reset.set(false);
        match engine.as_mut().poll(&mut cx) {
            Poll::Pending => assert!(!expired || port.hard_reset.get()),
            Poll::Ready(Err(Error::DataRoleConflict | Error::NoResponse)) => break,
            Poll::Ready(result) => panic!("unexpected engine exit: {result:?}"),
        }
    }
});
