//! Black-box exchanges: a premature contract event, stale RDO or missed reset
//! can put the wrong load on VBUS. No executor or wall-clock sleeps involved.

mod alternate;
mod captures;
mod information;
mod payload;
mod usb;

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::convert::Infallible;
use std::future::{pending, poll_fn};
use std::sync::Mutex;
use std::task::{Context, Poll, Waker};

use critical_section as _;
use embassy_time::{Duration, MockDriver, Timer};
use pd_message::country::CountryInfo;
use pd_message::enter_usb::EnterUsb;
use pd_message::epr_mode::EnterFailure;
use pd_message::pdo::{
    Battery, EprAvs, FrsCurrent, Pps, SinkFixed, SinkPdo, SourceFixed, SourcePdo, Variable,
};
use pd_message::rdo::ObjectPosition;
use pd_message::status::{
    Alert, BatteryCapacity, BatteryRef, BatterySnapshot, ChargeState, ManufacturerInfo, Revision,
    SinkAlert, SinkCapsExtended, SourceInfo, Status, sink_modes as modes,
};
use pd_message::units::{Milliamps as Ma, Millivolts as Mv, Milliwatts as Mw};
use pd_message::vdm::{PortIdentity, SvidModes, VdmHeader};
use pd_message::{Message, SpecRevision};
use pd_phy::{Instant, Phy, Received, Roles, RxError, SinkPhy, Sop, TxError, TxMode};
use pd_sink::{
    AltMode, CablePlug, CableSyncError, Capabilities, Command, Config, DataRole, Demand,
    DiscoveryTarget, Event, Mode, ModeCommand, ModeDecision, ModeError, ModeEvent, ModeTarget,
    PayloadAnswer, PayloadKind, Policy, Request, Standby, UsbDecision, VdmAnswer, VendorAnswer,
    VendorMessage, run,
};

// The mock driver is global. Serialize sessions, not operations within a session.
static CLOCK: Mutex<()> = Mutex::new(());
// Source/DFP, revision 3.x, ID 0: 5 V / 3 A with EPR Capable set.
const CAPS: &[u8] = &[0xa1, 0x11, 0x2c, 0x91, 0x81, 0];
// 5–11 V / 3 A PPS APDO at position 2.
const PPS_CAPS: &[u8] = &[0xa1, 0x21, 0x2c, 0x91, 0x01, 0, 0x3c, 0x32, 0xdc, 0xc0];
const ACCEPT: &[u8] = &[0xa3, 0x03];
const PS_RDY: &[u8] = &[0xa6, 0x05];

#[derive(Default)]
struct Port {
    rx: RefCell<VecDeque<(Sop, Vec<u8>)>>,
    cable_tx: RefCell<Vec<Vec<u8>>>,
    far_tx: RefCell<Vec<Vec<u8>>>,
    cable_no_ack: Cell<bool>,
    /// A message on SOP displaces the next one on SOP′, which the plug may have
    /// got all the same.
    cable_displaced: Cell<bool>,
    cable_resets: Cell<u8>,
    unchunked: bool,
    vconn: RefCell<Vec<bool>>,
    tx: RefCell<Vec<Vec<u8>>>,
    vbus: RefCell<Vec<bool>>,
    // A supply that never lets VBUS fall, whether or not it speaks PD.
    vbus_stuck: Cell<bool>,
    keep_silent_source: Cell<bool>,
    reset_queries: Cell<usize>,
    hard_resets: Cell<usize>,
    // Report Hard Reset Signaling from the source, once.
    signaled: Cell<bool>,
    status: Cell<Option<Status>>,
    identity: Option<PortIdentity>,
    modes: Vec<SvidModes<'static>>,
    // None refuses everything about modes.
    mode_decision: Cell<Option<ModeDecision>>,
    svid_answer: Cell<Option<VdmAnswer>>,
    usb_decision: Cell<Option<UsbDecision>>,
    usb_request: Cell<Option<EnterUsb>>,
    no_data_reset: Cell<bool>,
    vconn_ms: Cell<u64>,
    /// So many VCONN switches end with a Hard Reset.
    vconn_resets: Cell<u32>,
    vendor_answer: Cell<Option<VendorAnswer>>,
    // Time the application needs for a mode, and what it was asked.
    mode_ms: Cell<u64>,
    asked: RefCell<Vec<Vec<u32>>>,
    fixed: Option<BatterySnapshot>,
    swappable: Cell<Option<BatterySnapshot>>,
    countries: Vec<CountryInfo>,
    // What the application wants to send, for every target and kind.
    payload: Cell<&'static [u8]>,
    payload_answer: Cell<Option<PayloadAnswer>>,
    payloads: RefCell<Vec<(ModeTarget, PayloadKind, Vec<u8>)>>,
    tx_error: Cell<Option<TxError<()>>>,
    deny_start: Cell<bool>,
    // Simulate time between the GoodCRC interrupt and the driver's return.
    tx_delay_ms: Cell<u64>,
    rx_delay_ms: Cell<u64>,
    // The next frame was acknowledged this long ago.
    rx_age_ms: Cell<u64>,
    accept_vconn: Cell<bool>,
    accept_data: Cell<bool>,
    // What the PHY was told, oldest first.
    data_roles: RefCell<Vec<DataRole>>,
    manual_retry: Cell<bool>,
    blocked: Cell<bool>,
    events: RefCell<Vec<Event>>,
    command: Cell<Option<Command>>,
    source: Cell<Option<Capabilities>>,
    // Select this instead, whatever is on offer.
    stubborn: Cell<Option<Request>>,
}

impl Port {
    fn feed(&self, frames: &[&[u8]]) {
        self.rx
            .borrow_mut()
            .extend(frames.iter().map(|f| (Sop::Sop, f.to_vec())));
    }

    fn cable(&self, frame: &[u8]) {
        self.rx
            .borrow_mut()
            .push_back((Sop::SopPrime, frame.to_vec()));
    }

    fn far(&self, frame: &[u8]) {
        self.rx
            .borrow_mut()
            .push_back((Sop::SopDoublePrime, frame.to_vec()));
    }

    fn contract(&self, poll: &mut dyn FnMut()) {
        self.feed(&[CAPS, ACCEPT, PS_RDY]);
        poll();
        self.take_tx();
        assert!(matches!(
            self.events.take().last(),
            Some(Event::Contract(_))
        ));
    }

    fn send(&self, poll: &mut dyn FnMut(), cmd: Command, expected: &[u8]) {
        self.command.set(Some(cmd));
        poll();
        assert_eq!(self.take_tx(), [expected]);
    }

    fn take_tx(&self) -> Vec<Vec<u8>> {
        self.tx.take()
    }

    async fn work(&self) {
        // Even a timer of 0 ms is not ready at once.
        if self.mode_ms.get() != 0 {
            Timer::after_millis(self.mode_ms.get()).await;
        }
    }
}

impl Phy for &Port {
    type Error = ();
    const VCONN_SWAP: bool = true;
    const SOP_DOUBLE_PRIME: bool = true;
    const DATA_ROLE_SWAP: bool = true;

    async fn set_roles(&mut self, roles: Roles) -> Result<(), ()> {
        self.data_roles.borrow_mut().push(roles.data);
        Ok(())
    }

    fn supports_unchunked(&self) -> bool {
        self.unchunked
    }

    async fn set_vconn(&mut self, enabled: bool) -> Result<(), TxError<()>> {
        self.vconn.borrow_mut().push(enabled);
        advance(self.vconn_ms.take());
        let resets = self.vconn_resets.get();
        self.vconn_resets.set(resets.saturating_sub(1));
        if resets > 0 {
            return Err(TxError::HardReset);
        }
        Ok(())
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        let (sop, frame) = poll_fn(|_| {
            if self.signaled.take() {
                return Poll::Ready(Err(RxError::HardReset));
            }
            let frame = self.rx.borrow_mut().pop_front();
            frame.map_or(Poll::Pending, |frame| Poll::Ready(Ok(frame)))
        })
        .await?;
        buf[..frame.len()].copy_from_slice(&frame);
        let acknowledged_at = Instant::now() - Duration::from_millis(self.rx_age_ms.take());
        advance(self.rx_delay_ms.take());
        Ok(Received {
            acknowledged_at,
            sop,
            len: frame.len(),
        })
    }

    async fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        mode: TxMode,
    ) -> Result<Instant, TxError<()>> {
        if mode == TxMode::StartAms && self.deny_start.get() {
            return Err(TxError::Deferred);
        }
        match sop {
            Sop::Sop => {
                self.tx.borrow_mut().push(frame.to_vec());
                if let Some(error) = self.tx_error.take() {
                    return Err(error);
                }
            }
            Sop::SopPrime => {
                self.cable_tx.borrow_mut().push(frame.to_vec());
                if self.cable_no_ack.get() {
                    return Err(TxError::NoGoodCrc);
                }
                if self.cable_displaced.take() {
                    return Err(TxError::Discarded);
                }
            }
            Sop::SopDoublePrime => self.far_tx.borrow_mut().push(frame.to_vec()),
        }
        let acknowledged_at = Instant::now();
        advance(self.tx_delay_ms.take());
        Ok(acknowledged_at)
    }

    async fn transmit_cable_reset(&mut self) -> Result<(), TxError<()>> {
        self.cable_resets.set(self.cable_resets.get() + 1);
        Ok(())
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        self.hard_resets.set(self.hard_resets.get() + 1);
        self.rx.borrow_mut().clear();
        Ok(())
    }
}

impl SinkPhy for &Port {
    async fn wait_for_vbus(&mut self, present: bool) -> Result<(), ()> {
        self.vbus.borrow_mut().push(present);
        if self.vbus_stuck.get() && !present {
            pending::<()>().await;
        }
        Ok(())
    }

    async fn sink_tx_ok(&mut self) -> Result<bool, ()> {
        Ok(!self.blocked.get())
    }
}

impl Policy for &Port {
    fn select(&mut self, source: &Capabilities) -> Option<Request> {
        self.source.set(Some(*source));
        if self.stubborn.get().is_some() {
            return self.stubborn.get();
        }
        source
            .offers()
            .filter_map(|(pos, _)| {
                source
                    .request(pos, Demand::Pps(Mv(9_000), Ma(2_000)), false)
                    .or_else(|| source.request(pos, Demand::Fixed(Ma(2_000)), false))
            })
            .last()
    }

    fn event(&mut self, event: Event) {
        self.events.borrow_mut().push(event);
    }

    fn identity(&self) -> Option<PortIdentity> {
        self.identity
    }

    fn modes(&self) -> &[SvidModes<'_>] {
        &self.modes
    }

    async fn enter_mode(&mut self, mode: AltMode, vdo: Option<u32>) -> ModeDecision {
        let asked = [u32::from(mode.svid) << 16 | u32::from(mode.position)];
        let asked = asked.into_iter().chain(vdo).collect();
        self.asked.borrow_mut().push(asked);
        self.work().await;
        self.mode_decision.get().unwrap_or(ModeDecision::Nak)
    }

    async fn pins_safe(&mut self) {
        self.work().await;
    }

    async fn svid_command(&mut self, request: VdmHeader, vdos: &[u32]) -> VdmAnswer {
        let asked = [request.0].iter().chain(vdos).copied().collect();
        self.asked.borrow_mut().push(asked);
        self.work().await;
        self.svid_answer.get().unwrap_or(VdmAnswer::Nak)
    }

    fn vendor_message(&mut self, message: VendorMessage) -> VendorAnswer {
        let first = u32::from(message.svid()) << 16 | u32::from(message.data());
        let asked = [first].iter().chain(message.vdos()).copied().collect();
        self.asked.borrow_mut().push(asked);
        self.vendor_answer
            .get()
            .unwrap_or(VendorAnswer::NotSupported)
    }

    fn enter_usb(&mut self, request: EnterUsb) -> UsbDecision {
        self.usb_request.set(Some(request));
        self.usb_decision.get().unwrap_or(UsbDecision::NotSupported)
    }

    fn supports_data_reset(&self) -> bool {
        !self.no_data_reset.get()
    }

    fn manufacturer_name(&self) -> &[u8] {
        b"P"
    }

    fn country_info(&self) -> &[CountryInfo] {
        &self.countries
    }

    fn battery(&self, slot: BatteryRef) -> BatterySnapshot {
        match slot.get() {
            0 => self.fixed.unwrap_or(BatterySnapshot::EMPTY),
            4 => self.swappable.get().unwrap_or(BatterySnapshot::EMPTY),
            _ => panic!("unadvertised slot reached policy"),
        }
    }

    fn status(&self) -> Option<Status> {
        self.status.get()
    }

    fn payload(&self, _to: ModeTarget, _kind: PayloadKind) -> &[u8] {
        self.payload.get()
    }

    fn payload_received(
        &mut self,
        from: ModeTarget,
        kind: PayloadKind,
        data: &[u8],
    ) -> PayloadAnswer {
        let payload = (from, kind, data.to_vec());
        self.payloads.borrow_mut().push(payload);
        self.payload_answer
            .get()
            .unwrap_or(PayloadAnswer::NotSupported)
    }

    fn reset_silent_source(&mut self) -> bool {
        self.reset_queries.set(self.reset_queries.get() + 1);
        !self.keep_silent_source.get()
    }

    fn retry_after_wait(&mut self, _request: Request) -> bool {
        !self.manual_retry.get()
    }

    fn accept_data_role_swap(&mut self, _role: DataRole) -> bool {
        self.accept_data.get()
    }

    fn accept_vconn_swap(&mut self) -> bool {
        self.accept_vconn.get()
    }

    async fn command(&mut self) -> Command {
        poll_fn(|_| self.command.take().map_or(Poll::Pending, Poll::Ready)).await
    }
}

fn replay(script: impl FnOnce(&Port, &mut dyn FnMut())) {
    replay_port(Port::default(), script);
}

fn replay_port(port: Port, script: impl FnOnce(&Port, &mut dyn FnMut())) {
    let config = Config {
        spr: &[
            SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000))),
            SinkPdo::Pps(Pps::new(Mv(5_000), Mv(11_000), Ma(2_000))),
        ],
        epr: &[
            SinkPdo::Fixed(SinkFixed::new(Mv(28_000), Ma(2_000))),
            SinkPdo::EprAvs(EprAvs::new(Mv(15_000), Mv(28_000), Mw(56_000))),
        ],
        extended: SinkCapsExtended {
            spr_pdp_w: [1, 10, 22],
            epr_pdp_w: [1, 56, 56],
            ..Default::default()
        },
        no_usb_suspend: true,
    };
    replay_on(port, config, script);
}

fn replay_with(config: Config<'_>, script: impl FnOnce(&Port, &mut dyn FnMut())) {
    replay_on(Port::default(), config, script);
}

fn replay_on(port: Port, config: Config<'_>, script: impl FnOnce(&Port, &mut dyn FnMut())) {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    MockDriver::get().reset();
    let (mut phy, mut policy) = (&port, &port);
    let mut engine = std::pin::pin!(run(&mut phy, &mut policy, config));
    let mut poll = || {
        let result = engine
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()));
        assert!(result.is_pending(), "engine exited: {result:?}");
    };
    script(&port, &mut poll);
}

type Exit = Poll<Result<Infallible, pd_sink::Error<()>>>;

/// A 5 V sink for scripts that let the engine return.
fn replay_to_exit(port: &Port, script: impl FnOnce(&mut dyn FnMut() -> Exit)) {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    MockDriver::get().reset();
    let (mut phy, mut policy) = (port, port);
    let config = Config {
        spr: &[SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000)))],
        epr: &[],
        extended: SinkCapsExtended {
            spr_pdp_w: [1, 5, 10],
            ..Default::default()
        },
        no_usb_suspend: true,
    };
    let mut engine = std::pin::pin!(run(&mut phy, &mut policy, config));
    script(&mut || {
        engine
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
    });
}

/// What crossed a Hard Reset is discarded for this long while VBUS is off.
const DISCARD: u64 = 20;
/// How long the engine waits for the frame that displaced its message.
const EARLY_ANSWER: u64 = 10;

fn advance(ms: u64) {
    MockDriver::get().advance(Duration::from_millis(ms));
}

// Table 6.9, bit 25
#[test]
fn dual_role_data_is_advertised() {
    for dual_role_data in [false, true] {
        let first = SinkFixed::new(Mv(5_000), Ma(2_000)).with_dual_role_data(dual_role_data);
        let config = Config {
            spr: &[SinkPdo::Fixed(first)],
            epr: &[],
            extended: SinkCapsExtended {
                spr_pdp_w: [1, 5, 10],
                ..Default::default()
            },
            no_usb_suspend: true,
        };
        replay_with(config, |port, poll| {
            port.contract(poll);
            port.feed(&[&[0xa8, 7]]);
            poll();
            let caps = port.take_tx().pop().expect("the sink's capabilities");
            assert_eq!(caps[5] >> 1 & 1 == 1, dual_role_data);
        });
    }
}

#[test]
fn invalid_local_advertisements_fail_before_phy_access() {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    let fixed = |mv| SinkPdo::Fixed(SinkFixed::new(Mv(mv), Ma(1_000)));
    let first = fixed(5_000);
    let pps = SinkPdo::Pps(Pps::new(Mv(5_000), Mv(11_000), Ma(1_000)));
    let invalid = |spr: &[SinkPdo], epr: &[SinkPdo]| {
        let port = Port::default();
        let (mut phy, mut policy) = (&port, &port);
        let config = Config {
            spr,
            epr,
            extended: SinkCapsExtended {
                spr_pdp_w: [1, 5, 15],
                epr_pdp_w: if epr.is_empty() { [0; 3] } else { [5, 28, 28] },
                ..Default::default()
            },
            no_usb_suspend: true,
        };
        let mut run = std::pin::pin!(run(&mut phy, &mut policy, config));
        assert!(matches!(
            run.as_mut().poll(&mut Context::from_waker(Waker::noop())),
            Poll::Ready(Err(pd_sink::Error::InvalidConfig))
        ));
        assert!(port.vbus.borrow().is_empty());
    };
    invalid(&[first, first], &[]);
    // Only `pd_drp` can change the power role.
    let flags = SinkFixed::new(Mv(5_000), Ma(1_000));
    invalid(&[SinkPdo::Fixed(flags.with_dual_role_power(true))], &[]);
    let fast = flags.with_frs_current(FrsCurrent::Default);
    invalid(&[SinkPdo::Fixed(fast)], &[]);
    invalid(
        &[
            first,
            SinkPdo::Battery(Battery::new(Mv(0), Mv(5_000), Mw(5_000))),
        ],
        &[],
    );
    invalid(
        &[
            first,
            SinkPdo::Variable(Variable::new(Mv(0), Mv(5_000), Ma(1_000))),
        ],
        &[],
    );
    invalid(&[first, fixed(15_000), fixed(9_000)], &[]);
    invalid(&[first, pps, fixed(9_000)], &[]);
    invalid(&[first, fixed(20_000)], &[]); // SPR maximum 15 W
    invalid(&[first, SinkPdo::Pps(Pps(pps.raw() | (1 << 27)))], &[]); // source-only flag
    invalid(&[first], &[fixed(28_000)]); // missing AVS
    let avs = SinkPdo::EprAvs(EprAvs::new(Mv(15_000), Mv(28_000), Mw(29_000)));
    invalid(&[first], &[fixed(28_000), avs]); // EPR maximum 28 W
}

#[test]
fn vendor_messages_are_ignored_until_the_first_ps_rdy() {
    replay(|port, poll| {
        // §§8.1, 8.3: SOP Discover Identity, UVDM and VDEM. Do not
        // solicit chunk 1 or allow a duplicate ID to complete the transition.
        let mut vendor = [0; 30];
        vendor[..6].copy_from_slice(&[0xbe, 0xf7, 27, 0x80, 0x34, 0x12]);
        port.feed(&[
            &[0xaf, 0x1f, 1, 0xa8, 0, 0xff],
            CAPS,
            &[0xaf, 0x13, 0, 0, 0x34, 0x12],
            &[0xa3, 5],
            &vendor,
            &[0xa6, 7], // duplicate of the ignored VDEM
        ]);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x10, 0xc8, 0x20, 0x43, 0x11]]);
        assert!(matches!(port.events.take()[..], [Event::Transition { .. }]));
        port.feed(&[&[0xa6, 9], &[0xaf, 0x1b, 0, 0, 0x34, 0x12]]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::Contract(_)]));
        assert_eq!(port.take_tx(), [[0x90, 2]]); // now Not_Supported

        port.command.set(Some(Command::HardReset));
        poll();
        advance(DISCARD);
        poll();
        // Ignored again, also between the new offer and its PS_RDY.
        port.feed(&[
            &vendor,
            &[0xa1, 0x13, 0x2c, 0x91, 0x81, 0],
            &[0xaf, 0x15, 0, 0, 0x34, 0x12],
        ]);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert_eq!(port.take_tx(), [[0x82, 0x10, 0xc8, 0x20, 0x43, 0x11]]);
    });
}

#[test]
fn ignored_vendor_messages_do_not_restart_power_deadlines() {
    for (prefix, timeout) in [
        (&[][..], 465),             // SinkWaitCap
        (&[CAPS][..], 40),          // SenderResponse
        (&[CAPS, ACCEPT][..], 500), // PSTransition
    ] {
        replay(|port, poll| {
            port.feed(prefix);
            poll();
            port.take_tx();
            port.events.take();
            advance(timeout - 1);
            port.feed(&[&[0xaf, 0x15, 1, 0xa8, 0, 0xff]]);
            poll();
            assert!(port.events.take().is_empty());
            assert!(port.take_tx().is_empty());
            advance(1);
            poll();
            assert_eq!(port.events.take(), [Event::HardReset]);
        });
    }
}

#[test]
fn ignored_chunk_ids_cannot_be_reused_to_authorize_power() {
    replay(|port, poll| {
        // The PHY acknowledged ID 2. Table 6.57 ignores the reserved
        // chunk number (10), but §7.32.1.2 still drops the next ID 2.
        port.feed(&[CAPS, ACCEPT, &[0xa2, 0x95, 2, 0xd0, 0, 0], PS_RDY]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::Transition { .. }]));
        advance(500);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

/// A contract whose next Request gets `error` instead of a GoodCRC.
fn unacknowledged(error: TxError<()>, script: impl FnOnce(&Port, &mut dyn FnMut())) {
    replay(|port, poll| {
        port.feed(&[CAPS, ACCEPT, PS_RDY]);
        poll();
        port.take_tx();
        let [_, Event::Contract(active)] = port.events.take()[..] else {
            panic!()
        };
        advance(200);
        port.tx_error.set(Some(error));
        port.command.set(Some(Command::Request(active)));
        poll();
        assert_eq!(port.take_tx().len(), 1);
        script(port, poll);
    });
}

/// The source answers a Request whose GoodCRC was lost (§9.2.4.5).
#[test]
fn an_answer_without_goodcrc_still_counts() {
    for error in [TxError::Discarded, TxError::NoGoodCrc] {
        unacknowledged(error, |port, poll| {
            advance(9);
            port.feed(&[&[0xa3, 7]]);
            poll();
            assert!(matches!(port.events.take()[..], [Event::Transition { .. }]));
            port.feed(&[&[0xa6, 9]]);
            poll();
            assert!(matches!(port.events.take()[..], [Event::Contract(_)]));
            assert!(port.take_tx().is_empty());
        });
        for (refusal, event) in [(0xa4, Event::Rejected), (0xac, Event::Wait)] {
            unacknowledged(error, |port, poll| {
                port.feed(&[&[refusal, 7]]);
                poll();
                assert_eq!(port.events.take(), [event]);
                assert!(port.take_tx().is_empty());
            });
        }
    }
}

/// Without an answer the Soft_Reset is due within tProtErrSoftReset (15 ms).
#[test]
fn a_request_without_goodcrc_or_answer_is_a_protocol_error() {
    unacknowledged(TxError::NoGoodCrc, |port, poll| {
        advance(9);
        poll();
        assert!(port.events.take().is_empty());
        advance(1);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
    });
    // Get_Sink_Cap is no answer. After a collision it is served as usual.
    for (error, reply) in [
        (TxError::NoGoodCrc, 0x8d), // Soft_Reset
        (TxError::Discarded, 0x84), // Sink_Capabilities
    ] {
        unacknowledged(error, |port, poll| {
            port.feed(&[&[0xa8, 7]]);
            poll();
            assert_eq!(port.take_tx()[0][0], reply);
        });
    }
}

/// A Hard Reset or message that crossed ours must not start a second one.
#[test]
fn what_crosses_a_hard_reset_is_discarded() {
    replay(|port, poll| {
        port.contract(poll);
        port.command.set(Some(Command::HardReset));
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        port.signaled.set(true);
        port.feed(&[&[0xad, 1]]);
        advance(5);
        poll();
        advance(DISCARD);
        poll();
        assert!(port.events.take().is_empty());
        port.contract(poll);
        assert_eq!(port.hard_resets.get(), 1);
    });
}

#[test]
fn accept_is_not_a_contract_and_duplicate_accept_does_not_extend_transition() {
    replay(|port, poll| {
        port.feed(&[CAPS, ACCEPT]);
        poll();
        // Request ID 0, object 1, No USB Suspend, EPR capable, 200 x 10 mA twice.
        assert_eq!(port.take_tx(), [[0x82, 0x10, 0xc8, 0x20, 0x43, 0x11]]);
        assert!(matches!(
            port.events.take().as_slice(),
            [Event::Transition { standby: None, .. }]
        ));
        advance(490);
        port.feed(&[ACCEPT]);
        poll();
        assert!(port.events.take().is_empty());
        advance(10);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert_eq!(port.hard_resets.get(), 1);
        advance(DISCARD);
        poll();
        assert_eq!(port.vbus.take(), [true, false, true]);
        // Hard reset clears the revision and both MessageID counters.
        port.feed(&[&[0x61, 0x11, 0x2c, 0x91, 0x01, 0]]);
        poll();
        assert_eq!(port.source.get().unwrap().revision(), SpecRevision::Rev2);
        assert_eq!(port.take_tx(), [[0x42, 0x10, 0xc8, 0x20, 0x03, 0x11]]);
    });
}

#[test]
fn late_power_responses_cannot_win_a_race_with_their_expired_timers() {
    let legacy: &[u8] = &[0x61, 0x11, 0x2c, 0x91, 1, 0];
    for (sent, elapsed_ms, late) in [
        (&[PPS_CAPS, ACCEPT][..], 501, PS_RDY),
        (&[PPS_CAPS][..], 41, ACCEPT),
        (&[PPS_CAPS][..], 40, &[0xa1, 0x13][..]), // truncated data frame
        (&[legacy][..], 28, &[0x63, 3][..]),
    ] {
        replay(|port, poll| {
            port.feed(sent);
            poll();
            port.take_tx();
            port.events.take();
            // The task next runs with both the frame and the timeout ready.
            advance(elapsed_ms);
            port.feed(&[late]);
            poll();
            assert_eq!(port.events.take(), [Event::HardReset]);
            assert_eq!(port.hard_resets.get(), 1);
        });
    }
}

#[test]
fn late_soft_reset_cannot_cancel_a_mandatory_power_reset() {
    for (sent, timeout) in [
        (&[][..], 465), // capabilities after a Hard Reset
        (&[CAPS][..], 40),
        (&[CAPS, ACCEPT][..], 500),
    ] {
        replay(|port, poll| {
            // Only the wait after initial attach is optional (§9.2.4.3).
            port.command.set(Some(Command::HardReset));
            poll();
            advance(DISCARD);
            poll();
            port.feed(sent);
            poll();
            port.take_tx();
            port.events.take();
            advance(timeout);
            port.feed(&[&[0xad, 1]]);
            poll();
            assert_eq!(port.events.take(), [Event::HardReset]);
            assert!(port.take_tx().is_empty());
        });
    }
    replay(|port, poll| {
        port.feed(&[CAPS, ACCEPT]);
        poll();
        port.events.take();
        advance(499);
        port.rx_delay_ms.set(10);
        port.feed(&[&[0xad, 1]]); // reset was acknowledged in time
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
}

#[test]
fn crossing_soft_resets_are_accepted_instead_of_escalated() {
    // §9.2.5.2.2: Soft_Reset is served from any state, also while our own is
    // waiting for Accept.
    replay(|port, poll| {
        port.feed(&[CAPS, ACCEPT, PS_RDY]);
        poll();
        port.take_tx();
        port.events.take();
        port.feed(&[&[0xa3, 0x07]]); // an Accept nobody asked for
        poll();
        assert_eq!(port.take_tx(), [[0x8d, 0x00]]);
        port.feed(&[&[0xad, 0x01]]);
        poll();
        assert_eq!(port.take_tx(), [[0x83, 0x00]]);
        assert_eq!(port.events.take(), [Event::SoftReset]);
        // The new offer is negotiated as after any other Soft Reset.
        port.feed(&[&[0xa1, 0x13, 0x2c, 0x91, 0x81, 0]]);
        poll();
        let request = port.take_tx();
        assert_eq!(request.len(), 1);
        assert_eq!(request[0][..2], [0x82, 0x12]);
    });
}

#[test]
fn driver_latency_cannot_extend_the_request_or_transition_deadline() {
    replay(|port, poll| {
        port.tx_delay_ms.set(10);
        port.feed(&[CAPS]);
        poll();
        advance(30); // 40 ms since Request GoodCRC, not 30 ms.
        port.feed(&[ACCEPT, PS_RDY]);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
    replay(|port, poll| {
        port.feed(&[CAPS]);
        poll();
        port.rx_delay_ms.set(10);
        port.feed(&[ACCEPT]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::Transition { .. }]));
        advance(490); // 500 ms since Accept GoodCRC.
        port.feed(&[PS_RDY]);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
    replay(|port, poll| {
        port.feed(&[CAPS, ACCEPT]);
        poll();
        advance(499);
        port.rx_delay_ms.set(10);
        port.feed(&[PS_RDY]); // on time, despite late delivery
        poll();
        assert!(matches!(port.events.take()[..], [_, Event::Contract(_)]));
    });
}

#[test]
fn late_query_and_chunk_data_never_reach_policy() {
    replay(|port, poll| {
        port.contract(poll);
        port.tx_delay_ms.set(10);
        port.send(poll, Command::GetRevision, &[0x98, 2]);
        advance(30);
        port.feed(&[&[0xac, 0x17, 0, 0, 0x10, 0x33]]);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);

        port.send(poll, Command::GetSourceCapabilitiesExtended, &[0x91, 4]);
        let mut chunk = vec![0xa1, 0xf9, 27, 0x80];
        chunk.resize(30, 0);
        port.tx_delay_ms.set(10);
        port.feed(&[&chunk]);
        poll();
        assert_eq!(port.take_tx(), [[0x81, 0x96, 0, 0x8c, 0, 0]]);
        advance(17); // tChunkSenderResponse since Chunk Request GoodCRC.
        port.feed(&[&[0xa1, 0x9b, 27, 0x88, 1, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
}

#[test]
fn source_traffic_at_a_query_deadline_is_not_swallowed_as_a_late_reply() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::GetStatus, &[0x92, 2]);
        advance(40);
        port.feed(&[&[0xb8, 7]]); // Get_Revision starts a new source AMS.
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        assert_eq!(port.take_tx(), [[0x8c, 0x14, 0, 0, 0x10, 0x33]]);

        port.send(poll, Command::GetSourceCapabilities, &[0x87, 6]);
        advance(40);
        let mut updated = PPS_CAPS.to_vec();
        updated[1] = 0x29;
        port.feed(&[&updated]);
        poll();
        // Late or unsolicited, capabilities in the active mode require a Request.
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        assert_eq!(port.take_tx(), [[0x82, 0x18, 0x28, 0x84, 0x43, 0x21]]);
    });
}

#[test]
fn late_chunk_request_does_not_resume_an_expired_transfer() {
    replay(|port, poll| {
        port.contract(poll);
        port.tx_delay_ms.set(10);
        port.feed(&[&[0xb0, 0x97, 2, 0x80, 2, 0]]); // EPR_Get_Sink_Cap
        poll();
        assert_eq!(port.take_tx()[0].len(), 30);
        advance(17);
        port.feed(&[&[0xb2, 0x99, 0, 0x8c, 0, 0]]);
        poll();
        // A request after tChunkSenderRequest is an unexpected Chunk Request.
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
}

#[test]
fn unexpected_chunk_cannot_extend_the_transition_or_solicit_more_data() {
    replay(|port, poll| {
        port.feed(&[PPS_CAPS, ACCEPT]);
        poll();
        port.take_tx();
        port.events.take();
        advance(499);
        let mut chunk = vec![0xa1, 0xf5, 27, 0x80]; // Source_Capabilities_Extended
        chunk.resize(30, 0);
        port.feed(&[&chunk]);
        poll();
        assert!(port.take_tx().is_empty());
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

#[test]
fn unrelated_chunk_cannot_start_a_transfer_during_a_noninterruptible_ams() {
    // Chunk zero of Source_Capabilities_Extended, ID 5. None of these
    // exchanges expects that block, so recover without sending a Chunk Request.
    let mut other = [0; 30];
    other[..4].copy_from_slice(&[0xa1, 0xfb, 27, 0x80]);
    for command in [
        None,
        Some(Command::GetRevision),
        Some(Command::GetStatus),
        Some(Command::EnterEpr),
    ] {
        replay(|port, poll| {
            if command.is_some() {
                port.contract(poll);
                port.command.set(command);
                poll();
                assert_eq!(port.take_tx().len(), 1);
            }
            port.feed(&[&other]);
            poll();
            assert_eq!(port.take_tx(), [[0x8d, 0]], "{command:?}");
            assert_eq!(port.events.take(), [Event::SoftReset]);
        });
    }
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
        port.feed(&[&[0xaa, 0x17, 0, 0, 0, 2]]);
        poll();
        advance(499);
        port.feed(&[&other]);
        poll();
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
    replay(|port, poll| {
        enter_epr(port, poll);
        advance(375);
        poll();
        assert_eq!(port.take_tx(), [[0x90, 0x98, 2, 0x80, 3, 0]]);
        port.feed(&[&other]);
        poll();
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
}

#[test]
fn pps_refresh_obeys_rp_and_wait_then_soft_reset_bypasses_duplicate_filter() {
    replay(|port, poll| {
        port.feed(&[PPS_CAPS, ACCEPT, PS_RDY]);
        poll();
        let initial = port.take_tx();
        let request = Message::parse(&initial[0]).unwrap().objects()[0];
        assert_eq!(request, 0x2143_8428);
        assert!(
            matches!(port.events.take().as_slice(), [Event::Transition { request: a, standby: Some(Standby::Current(Ma(500))) }, Event::Contract(b)] if a == b)
        );
        let source = port.source.get().unwrap();
        let pos = ObjectPosition::from_index(1).unwrap();
        for (mv, ma) in [
            (9_001, 2_000),
            (11_020, 2_000),
            (9_000, 950),
            (9_000, 3_050),
            (11_000, 2_050), // within the APDO but over the sink's 22 W maximum
        ] {
            assert!(
                source
                    .request(pos, Demand::Pps(Mv(mv), Ma(ma)), false)
                    .is_none()
            );
        }
        // Both fit within the APDO and PDP, but exceed iPpsCLLoadStep.
        for ma in [1_450, 2_550] {
            let request = source
                .request(pos, Demand::Pps(Mv(8_000), Ma(ma)), false)
                .unwrap();
            port.command.set(Some(Command::Request(request)));
            poll();
            assert_eq!(port.events.take(), [Event::InvalidCommand]);
            assert!(port.take_tx().is_empty());
        }
        port.blocked.set(true);
        advance(4_000);
        poll();
        port.command.set(Some(Command::GetStatus));
        poll();
        advance(100);
        poll();
        // Automatic maintenance stays due, but a queued query cannot hang.
        assert_eq!(port.events.take(), [Event::Deferred(Command::GetStatus)]);
        assert!(port.take_tx().is_empty());
        port.blocked.set(false);
        advance(5);
        poll();
        assert_eq!(
            Message::parse(&port.take_tx()[0]).unwrap().objects(),
            [request]
        );
        port.feed(&[&[0xac, 0x07]]); // Wait
        poll();
        advance(99);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1);
        poll();
        assert_eq!(
            Message::parse(&port.take_tx()[0]).unwrap().objects(),
            [request]
        );
        port.feed(&[&[0xad, 0x07]]); // Soft_Reset reuses the Wait ID.
        poll();
        assert_eq!(port.take_tx(), [[0x83, 0x00]]);
        assert_eq!(port.events.take(), [Event::Wait, Event::SoftReset]);
    });
}

#[test]
fn pps_refresh_is_anchored_to_the_acknowledged_request_not_telemetry_or_a_refused_change() {
    replay(|port, poll| {
        port.feed(&[PPS_CAPS, ACCEPT]);
        poll();
        let initial = port.take_tx().pop().unwrap();
        advance(250);
        port.feed(&[PS_RDY]);
        poll();
        port.events.take();

        advance(2_750);
        let change = port
            .source
            .get()
            .unwrap()
            .request(
                ObjectPosition::from_index(1).unwrap(),
                Demand::Pps(Mv(8_000), Ma(2_000)),
                false,
            )
            .unwrap();
        port.command.set(Some(Command::Request(change)));
        poll();
        assert_ne!(port.take_tx()[0][2..], initial[2..]);
        port.feed(&[&[0xa4, 7]]); // Reject the change, not the active contract.
        poll();
        assert_eq!(port.events.take(), [Event::Rejected]);

        advance(900);
        port.send(poll, Command::GetPpsStatus, &[0x94, 4]);
        port.feed(&[&[0xac, 0xa9, 4, 0x80, 0xc2, 1, 40, 0, 0, 0]]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::PpsStatus(_)]));
        advance(99);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x16, 0x28, 0x84, 0x43, 0x21]]);
    });
}

#[test]
fn rejected_pps_refresh_needs_fresh_capabilities_before_reusing_the_rdo() {
    replay(|port, poll| {
        port.feed(&[PPS_CAPS, ACCEPT, PS_RDY]);
        poll();
        let [_, Event::Contract(active)] = port.events.take()[..] else {
            panic!()
        };
        port.take_tx();
        advance(4_000);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x12, 0x28, 0x84, 0x43, 0x21]]);
        port.feed(&[&[0xa4, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::Rejected]);
        port.command.set(Some(Command::Request(active)));
        advance(100);
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.take_tx().is_empty());

        // Maintenance must not replay the rejected RDO, nor spin if the
        // partner fails to answer Get_Source_Cap.
        advance(3_900);
        poll();
        assert_eq!(port.take_tx(), [[0x87, 4]]);
        advance(40);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        assert!(port.take_tx().is_empty());
        let mut fresh = PPS_CAPS.to_vec();
        fresh[1] = 0x29;
        port.feed(&[&fresh]);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x16, 0x28, 0x84, 0x43, 0x21]]);
    });
}

#[test]
fn pps_telemetry_requires_a_pps_contract_and_complete_measurements() {
    replay(|port, poll| {
        port.contract(poll);
        port.command.set(Some(Command::GetPpsStatus));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.take_tx().is_empty());

        // New capabilities add PPS at position 2. Enter it before querying.
        port.feed(&[
            &[0xa1, 0x27, 0x2c, 0x91, 1, 0, 0x3c, 0x32, 0xdc, 0xc0],
            &[0xa3, 9],
            &[0xa6, 11],
        ]);
        poll();
        assert_eq!(port.take_tx().len(), 1);
        assert!(matches!(
            port.events.take().last(),
            Some(Event::Contract(_))
        ));
        port.send(poll, Command::GetPpsStatus, &[0x94, 4]);
        port.feed(&[&[0xac, 0xad, 4, 0x80, 0xc2, 1, 40, 0x0c, 0, 0]]);
        poll();
        let [Event::PpsStatus(status)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(
            (status.output_voltage(), status.output_current()),
            (Some(Mv(9_000)), Some(Ma(2_000)))
        );
        assert!(status.current_limit());
        port.send(poll, Command::GetPpsStatus, &[0x94, 6]);
        port.feed(&[&[0xac, 0xaf, 4, 0x80, 0xff, 0xff, 0xff, 0, 0, 0]]);
        poll();
        let [Event::PpsStatus(status)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(
            (status.output_voltage(), status.output_current()),
            (None, None)
        );
        port.send(poll, Command::GetPpsStatus, &[0x94, 8]);
        port.feed(&[&[0xac, 0xa1, 3, 0x80, 0xc2, 1, 40, 0, 0, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
}

#[test]
fn fresh_capabilities_restart_the_hard_reset_budget_before_accept() {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    MockDriver::get().reset();
    let port = Port::default();
    let (mut phy, mut policy) = (&port, &port);
    let config = Config {
        spr: &[SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000)))],
        epr: &[],
        extended: SinkCapsExtended {
            spr_pdp_w: [1, 5, 10],
            ..Default::default()
        },
        no_usb_suspend: true,
    };
    let mut engine = std::pin::pin!(run(&mut phy, &mut policy, config));
    let mut poll = || {
        engine
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
    };
    assert!(poll().is_pending());

    // One initial reset plus nHardResetCount retries (§7.32.3).
    for _ in 0..3 {
        advance(465);
        assert!(poll().is_pending());
        advance(DISCARD);
        assert!(poll().is_pending());
    }
    assert_eq!(port.hard_resets.get(), 3);
    // Figure 9.18 clears the counter at evaluation, not at PS_RDY.
    port.feed(&[CAPS]);
    assert!(poll().is_pending());
    assert_eq!(port.take_tx().len(), 1);
    for delay in [40, 465, 465] {
        advance(delay);
        assert!(poll().is_pending());
        advance(DISCARD);
        assert!(poll().is_pending());
    }
    assert_eq!(port.hard_resets.get(), 6);
    advance(465);
    assert!(matches!(
        poll(),
        Poll::Ready(Err(pd_sink::Error::NoResponse))
    ));
    assert_eq!(port.hard_resets.get(), 6);
}

/// §9.2.4.8: the limit is for a silent source, not for the application.
#[test]
fn requested_hard_resets_are_not_counted_as_silence() {
    let port = Port::default();
    replay_to_exit(&port, |poll| {
        for n in 1..=5 {
            port.command.set(Some(Command::HardReset));
            assert!(poll().is_pending());
            assert_eq!(port.hard_resets.get(), n);
            advance(DISCARD);
            assert!(poll().is_pending());
        }
        port.feed(&[CAPS, ACCEPT, PS_RDY]);
        assert!(poll().is_pending());
        assert!(matches!(
            port.events.take().last(),
            Some(Event::Contract(_))
        ));
    });
}

/// tPSHardReset + tSafe0V: the longest a PD source may hold VBUS up.
const VBUS_OFF_MS: u64 = 685;

#[test]
fn a_supply_without_pd_exhausts_the_retries_instead_of_reporting_a_vbus_fault() {
    let port = Port::default();
    port.vbus_stuck.set(true);
    replay_to_exit(&port, |poll| {
        assert!(poll().is_pending());
        for resets in 1..=3 {
            advance(464);
            assert!(poll().is_pending());
            assert_eq!(port.hard_resets.get(), resets - 1);
            advance(1);
            assert!(poll().is_pending());
            assert_eq!(port.hard_resets.get(), resets);
            assert_eq!(port.events.take(), [Event::HardReset]);
            advance(VBUS_OFF_MS);
            assert!(poll().is_pending());
        }
        advance(465);
        assert!(matches!(
            poll(),
            Poll::Ready(Err(pd_sink::Error::NoResponse))
        ));
    });
    assert_eq!(port.hard_resets.get(), 3);
    // VBUS never fell, so its return is never awaited.
    assert_eq!(port.vbus.take(), [true, false, false, false]);
    assert!(port.take_tx().is_empty());
    // Local policy only governs the first reset; the retries are mandatory.
    assert_eq!(port.reset_queries.get(), 1);
}

#[test]
fn a_pd_source_that_missed_the_reset_can_still_negotiate() {
    let port = Port::default();
    port.vbus_stuck.set(true);
    replay_to_exit(&port, |poll| {
        assert!(poll().is_pending());
        advance(465);
        assert!(poll().is_pending());
        advance(VBUS_OFF_MS);
        assert!(poll().is_pending());
        port.feed(&[CAPS, ACCEPT, PS_RDY]);
        assert!(poll().is_pending());
        assert!(matches!(
            port.events.take()[..],
            [
                Event::HardReset,
                Event::Transition { .. },
                Event::Contract(_)
            ]
        ));
    });
}

/// The sink reads nothing while it waits for VBUS to fall. An offer from that
/// time is only answered within tReceiverResponse: the source gave up on it.
#[test]
fn an_offer_from_the_time_of_an_ignored_reset_may_be_overdue() {
    for (age, answered) in [(14, true), (16, false)] {
        let port = Port::default();
        port.vbus_stuck.set(true);
        replay_to_exit(&port, |poll| {
            assert!(poll().is_pending());
            advance(465);
            assert!(poll().is_pending());
            advance(VBUS_OFF_MS);
            port.rx_age_ms.set(age);
            port.feed(&[CAPS]);
            assert!(poll().is_pending());
            assert_eq!(port.take_tx().len(), usize::from(answered));
            if !answered {
                port.feed(&[CAPS]);
                assert!(poll().is_pending());
                assert_eq!(port.take_tx().len(), 1);
            }
        });
    }
}

#[test]
fn a_source_that_made_an_offer_must_cycle_vbus() {
    // Accept could be lost while VBUS is already moving: an offer is enough
    // to doubt that a steady VBUS is still 5 V.
    for sent in [&[CAPS][..], &[CAPS, ACCEPT], &[CAPS, ACCEPT, PS_RDY]] {
        let port = Port::default();
        port.vbus_stuck.set(true);
        replay_to_exit(&port, |poll| {
            port.feed(sent);
            assert!(poll().is_pending());
            port.command.set(Some(Command::HardReset));
            assert!(poll().is_pending());
            assert_eq!(port.events.take().last(), Some(&Event::HardReset));
            advance(VBUS_OFF_MS - 1);
            assert!(poll().is_pending());
            advance(1);
            assert!(matches!(
                poll(),
                Poll::Ready(Err(pd_sink::Error::VbusTimeout))
            ));
        });
    }
    // So must a source that signals Hard Reset itself, even before any offer.
    let port = Port::default();
    port.vbus_stuck.set(true);
    replay_to_exit(&port, |poll| {
        port.tx_error.set(Some(TxError::HardReset));
        port.feed(&[&[0xad, 1]]); // the reset collides with our Accept
        assert!(poll().is_pending());
        assert_eq!(port.hard_resets.get(), 0);
        advance(VBUS_OFF_MS);
        assert!(matches!(
            poll(),
            Poll::Ready(Err(pd_sink::Error::VbusTimeout))
        ));
    });
}

#[test]
fn policy_can_keep_type_c_power_and_wait_for_a_late_source() {
    replay(|port, poll| {
        port.keep_silent_source.set(true);
        poll();
        for queries in 1..=20 {
            advance(465);
            poll();
            assert_eq!(port.reset_queries.get(), queries);
        }
        assert_eq!(port.hard_resets.get(), 0);
        assert!(port.take_tx().is_empty() && port.events.take().is_empty());
        port.contract(poll);
    });
    // The same choice applies while a rejected first Request leaves no contract.
    replay(|port, poll| {
        port.keep_silent_source.set(true);
        port.feed(&[CAPS, &[0xa4, 3]]);
        poll();
        port.take_tx();
        for _ in 0..3 {
            advance(465);
            poll();
        }
        assert_eq!(port.reset_queries.get(), 3);
        assert_eq!(port.events.take(), [Event::Rejected]);
        port.feed(&[&[0xa1, 0x15, 0x2c, 0x91, 0x81, 0]]);
        poll();
        assert_eq!(port.take_tx()[0][..2], [0x82, 0x12]);
    });
    // A battery can delay the reset until it can carry the load.
    replay(|port, poll| {
        port.keep_silent_source.set(true);
        poll();
        advance(465);
        poll();
        port.keep_silent_source.set(false);
        advance(464);
        poll();
        assert!(port.events.take().is_empty());
        advance(1);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        // From here on expiry is mandatory, whatever the policy prefers.
        port.keep_silent_source.set(true);
        advance(DISCARD);
        poll();
        advance(465);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert_eq!(port.reset_queries.get(), 2);
    });
}

#[test]
fn an_initial_offer_that_races_the_optional_reset_is_answered() {
    replay(|port, poll| {
        poll();
        advance(465);
        port.feed(&[CAPS]);
        poll();
        assert_eq!(port.take_tx()[0][..2], [0x82, 0x10]);
        assert!(port.events.take().is_empty());
        assert_eq!(port.reset_queries.get(), 0);
    });
}

#[test]
fn first_negative_response_starts_the_capability_wait_at_goodcrc() {
    for response in [0xa4, 0xac] {
        // Reject or Wait, no explicit contract
        replay(|port, poll| {
            port.feed(&[CAPS]);
            poll();
            port.rx_delay_ms.set(10);
            port.feed(&[&[response, 3]]);
            poll();
            port.events.take();
            advance(455);
            poll();
            assert_eq!(port.events.take(), [Event::HardReset]);
        });
    }
}

#[test]
fn startup_soft_reset_uses_the_senders_revision_only_for_accept() {
    for (reset, accept, caps, request) in [
        (0x6d, 0x43, CAPS, 0x82),
        (0xad, 0x83, &[0x61, 0x11, 0x2c, 0x91, 1, 0], 0x42),
    ] {
        replay(|port, poll| {
            port.feed(&[&[reset, 1], caps]);
            poll();
            let frames = port.take_tx();
            assert_eq!(frames[0], [accept, 0]);
            assert_eq!(frames[1][..2], [request, 0x12]);
            assert_eq!(port.events.take(), [Event::SoftReset]);
        });
    }
}

#[test]
fn startup_soft_reset_waits_from_accept_goodcrc_not_driver_return() {
    replay(|port, poll| {
        port.tx_delay_ms.set(10);
        port.feed(&[&[0xad, 1]]);
        poll();
        assert_eq!(port.take_tx(), [[0x83, 0]]);
        advance(455);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset, Event::HardReset]);
    });
}

#[test]
fn local_soft_reset_stores_the_accept_id_before_fresh_capabilities() {
    replay(|port, poll| {
        port.contract(poll);
        // Unexpected Accept (ID 0) triggers Soft_Reset. The reset Accept
        // can reuse ID 0, but the next ID 0 is a duplicate (§7.32.1).
        port.feed(&[&[0xa3, 1], &[0xa3, 1], CAPS]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
        port.feed(&[&[0xa1, 0x13, 0x2c, 0x91, 0x81, 0]]);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x12, 0xc8, 0x20, 0x43, 0x11]]);
    });
}

#[test]
fn soft_reset_recovery_escalates_until_renegotiation_finishes() {
    for renegotiating in [false, true] {
        replay(|port, poll| {
            port.contract(poll);
            port.feed(&[&[0xa3, 7], &[0xa3, 1]]); // unexpected Accept, then reset Accept
            poll();
            assert_eq!(port.take_tx(), [[0x8d, 0]]);
            if renegotiating {
                let mut caps = CAPS.to_vec();
                caps[1] = 0x13; // first post-Accept MessageID
                port.feed(&[&caps]);
                poll();
                assert_eq!(port.take_tx()[0][..2], [0x82, 0x12]);
            }
            port.feed(&[PS_RDY]); // unexpected before either capabilities or Accept
            poll();
            assert_eq!(port.events.take(), [Event::SoftReset, Event::HardReset]);
            assert_eq!(port.hard_resets.get(), 1);
            assert!(port.take_tx().is_empty());
        });
    }
    for reply in [0xa4, 0xac, 0xa3] {
        // Reject, Wait, or Accept followed by PS_RDY
        replay(|port, poll| {
            port.contract(poll);
            port.feed(&[&[0xad, 1], CAPS, &[reply, 3]]);
            if reply == 0xa3 {
                port.feed(&[PS_RDY]);
            }
            poll();
            port.take_tx();
            port.events.take();
            port.feed(&[&[0xa3, 7]]);
            poll();
            assert_eq!(port.events.take(), [Event::SoftReset]);
            assert_eq!(port.take_tx(), [[0x8d, 0]]);
        });
    }
}

// Run the real capabilities decoder before inspecting what the policy can request.
fn offers(pdos: &[u32]) -> Capabilities {
    let mut source = None;
    replay(|port, poll| {
        let mut frame = vec![0xa1, 1 | (pdos.len() as u8) << 4];
        frame.extend(pdos.iter().flat_map(|p| p.to_le_bytes()));
        port.feed(&[&frame]);
        poll();
        source = port.source.get();
    });
    source.unwrap()
}

#[test]
fn range_requests_must_be_safe_at_the_minimum_voltage() {
    let caps = offers(&[
        SourceFixed::new(Mv(5_000), Ma(3_000)).0,
        SourceFixed::new(Mv(9_000), Ma(3_000)).0,
        Battery::new(Mv(4_000), Mv(9_000), Mw(22_000)).0,
        Battery::new(Mv(0), Mv(9_000), Mw(10_000)).0,
        Variable::new(Mv(0), Mv(0), Ma(1_000)).0,
    ]);
    let request =
        |index, demand| caps.request(ObjectPosition::from_index(index).unwrap(), demand, false);
    // 20 W at 4 V reaches 5 A. A single 250 mW step more exceeds
    // even a 5 A plug, despite fitting both PDPs (§7.9.1.1).
    assert!(request(2, Demand::Battery(Mw(20_000))).is_some());
    assert!(request(2, Demand::Battery(Mw(20_250))).is_none());
    assert!(request(3, Demand::Battery(Mw(1_000))).is_none());
    assert!(request(4, Demand::Variable(Ma(1_000))).is_none());
}

#[test]
fn requests_respect_voltage_ranges_matching_avs_currents_and_worst_case_power() {
    let fixed = |mv| SourceFixed::new(Mv(mv), Ma(3_000)).0;
    let variable = |min, max| Variable::new(Mv(min), Mv(max), Ma(2_000)).0;
    let caps = offers(&[
        fixed(5_000),
        fixed(12_000),
        fixed(20_000),
        Battery::new(Mv(12_000), Mv(21_000), Mw(30_000)).0,
        variable(5_000, 20_000),
        variable(16_800, 21_000),
        variable(17_000, 21_050),
    ]);
    let request =
        |index, demand| caps.request(ObjectPosition::from_index(index).unwrap(), demand, false);
    assert!(request(1, Demand::Fixed(Ma(1_000))).is_some()); // legacy 12 V
    assert!(request(1, Demand::Fixed(Ma(2_000))).is_none()); // > 22 W
    assert!(request(3, Demand::Battery(Mw(22_000))).is_some());
    assert!(request(3, Demand::Battery(Mw(22_250))).is_none());
    assert!(request(4, Demand::Variable(Ma(1_000))).is_none()); // < 80%
    assert!(request(5, Demand::Variable(Ma(1_000))).is_some());
    assert!(request(5, Demand::Variable(Ma(1_050))).is_none()); // 22.05 W at 21 V
    assert!(request(6, Demand::Variable(Ma(1_000))).is_none()); // > 105%

    // SPR AVS currents must agree with 15 V and 20 V fixed PDOs (Table 6.15).
    for (lower, upper, valid) in [(300, 300, true), (400, 300, false), (300, 400, false)] {
        let caps = offers(&[
            fixed(5_000),
            fixed(9_000),
            fixed(15_000),
            fixed(20_000),
            0xe000_0000 | (lower << 10) | upper,
        ]);
        let pos = ObjectPosition::from_index(4).unwrap();
        let request = caps.request(pos, Demand::Avs(Mv(15_100), Ma(1_000)), false);
        assert_eq!(request.is_some(), valid);
    }
}

#[test]
fn highest_fixed_respects_both_voltage_bounds_and_the_full_load() {
    let fixed = |mv, ma| SourceFixed::new(Mv(mv), Ma(ma)).0;
    let caps = offers(&[
        fixed(5_000, 3_000),
        fixed(9_000, 2_000),
        fixed(12_000, 3_000), // 2 A exceeds the 22 W sink PDP
        fixed(15_000, 1_000),
        Pps::new(Mv(5_000), Mv(16_000), Ma(3_000)).0,
    ]);
    let best = |min, max, ma| caps.highest_fixed(Mv(min)..=Mv(max), Ma(ma), false);
    let request = best(5_000, 15_000, 2_000).unwrap();
    assert_eq!(request.voltage(), Some(Mv(9_000)));
    assert_eq!(request.current(), Some(Ma(2_000)));
    assert_eq!(best(10_000, 15_000, 2_000), None);
    assert_eq!(
        best(5_000, 12_000, 1_000).unwrap().voltage(),
        Some(Mv(12_000))
    );
    assert_eq!(best(9_000, 9_000, 1_001), None); // cannot round down
}

#[test]
fn legacy_pps_advertisements_do_not_lower_the_sink_voltage_floor() {
    let fixed = SourceFixed::new(Mv(5_000), Ma(3_000)).0;
    let pos = ObjectPosition::from_index(1).unwrap();
    let caps = offers(&[fixed, Pps::new(Mv(3_300), Mv(11_000), Ma(3_000)).0]);
    for mv in [3_300, 4_980, 5_000, 9_000] {
        let exact = caps.request(pos, Demand::Pps(Mv(mv), Ma(2_000)), false);
        assert_eq!(exact.is_some(), mv >= 5_000);
        assert_eq!(caps.request_up_to(pos, Mv(mv), Ma(2_000), false), exact);
        // Only on request, and never below what the source offers.
        let legacy = caps.request(pos, Demand::LegacyPps(Mv(mv), Ma(2_000)), false);
        assert_eq!(legacy.unwrap().voltage(), Some(Mv(mv)));
    }
    let below = Demand::LegacyPps(Mv(3_280), Ma(2_000));
    assert_eq!(caps.request(pos, below, false), None);
    let modern = offers(&[fixed, Pps::new(Mv(5_000), Mv(11_000), Ma(3_000)).0]);
    let low = Demand::LegacyPps(Mv(4_000), Ma(2_000));
    assert_eq!(modern.request(pos, low, false), None);
    // PD 3.0 also had a 5.9 V range.
    let short = offers(&[fixed, Pps::new(Mv(3_300), Mv(5_900), Ma(3_000)).0]);
    assert_eq!(
        short.request(pos, Demand::Pps(Mv(5_000), Ma(2_000)), false),
        None
    );
    for (mv, offered) in [(5_000, true), (5_900, true), (5_920, false)] {
        let demand = Demand::LegacyPps(Mv(mv), Ma(2_000));
        assert_eq!(short.request(pos, demand, false).is_some(), offered);
    }
    // A different out-of-spec minimum is not a legacy offer (Table 6.13).
    let invalid = offers(&[fixed, Pps::new(Mv(4_500), Mv(11_000), Ma(3_000)).0]);
    assert_eq!(
        invalid.request_up_to(pos, Mv(9_000), Ma(2_000), false),
        None
    );
}

#[test]
fn current_ceiling_rounds_down_without_rounding_voltage_or_changing_objects() {
    let fixed = |mv, ma| SourceFixed::new(Mv(mv), Ma(ma)).0;
    let caps = offers(&[
        fixed(5_000, 3_000),
        fixed(12_000, 3_000),
        fixed(15_000, 1_430),
        fixed(20_000, 1_090),
        Variable::new(Mv(16_000), Mv(20_000), Ma(1_000)).0,
        Pps::new(Mv(5_000), Mv(11_000), Ma(3_000)).0,
        0xe000_0000 | (143 << 10) | 109, // AVS: same currents as 15/20 V fixed
    ]);
    let select = |index, mv, ma| {
        let pos = ObjectPosition::from_index(index).unwrap();
        let request = caps.request_up_to(pos, Mv(mv), Ma(ma), false)?;
        assert_eq!(request.rdo().position(), Some(pos));
        assert_eq!(request.voltage(), Some(Mv(mv)));
        request.current()
    };
    assert_eq!(select(0, 5_000, 1_819), Some(Ma(1_810)));
    assert_eq!(select(0, 5_000, 9), None); // not a zero-power request
    assert_eq!(select(1, 12_000, 3_000), Some(Ma(1_830))); // 22 W sink
    assert_eq!(select(1, 5_000, 1_000), None); // wrong object
    assert_eq!(select(4, 20_000, 1_000), None); // cannot set a variable PDO
    assert_eq!(select(5, 9_000, 3_000), Some(Ma(2_400)));
    assert_eq!(select(5, 9_000, 999), None); // below minimum PPS current
    assert_eq!(select(5, 9_001, 2_000), None);
    assert_eq!(select(6, 15_000, 2_000), Some(Ma(1_400)));
    assert_eq!(select(6, 15_100, 2_000), Some(Ma(1_050)));
    assert_eq!(select(6, 15_050, 2_000), None);
    assert_eq!(select(6, 0, u32::MAX), None);
}

#[test]
fn standby_follows_the_active_supply_and_only_the_same_pps_object_is_exempt() {
    replay(|port, poll| {
        let pdos = [
            SourceFixed::new(Mv(5_000), Ma(3_000)).0,
            SourceFixed::new(Mv(15_000), Ma(3_000)).0,
            Battery::new(Mv(12_000), Mv(15_000), Mw(20_000)).0,
            Variable::new(Mv(12_000), Mv(15_000), Ma(1_000)).0,
            Pps::new(Mv(5_000), Mv(11_000), Ma(3_000)).0,
            Pps::new(Mv(5_000), Mv(16_000), Ma(2_000)).0,
            0xe000_0000 | (300 << 10), // 9–15 V AVS
        ];
        let mut caps = vec![0xa1, 0x71];
        caps.extend(pdos.iter().flat_map(|p| p.to_le_bytes()));
        port.feed(&[&caps, ACCEPT, PS_RDY]);
        poll();
        port.take_tx();
        let [_, Event::Contract(initial)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(initial.voltage(), Some(Mv(9_000))); // last PPS, position 6
        let source = port.source.get().unwrap();
        let pos = |index| ObjectPosition::from_index(index).unwrap();
        let point = |index, mv| {
            source
                .request_up_to(pos(index), Mv(mv), Ma(2_000), false)
                .unwrap()
        };
        let battery = source
            .request(pos(2), Demand::Battery(Mw(10_000)), false)
            .unwrap();
        let variable = source
            .request(pos(3), Demand::Variable(Ma(1_000)), false)
            .unwrap();
        assert_eq!((battery.voltage(), battery.current()), (None, None));
        assert_eq!(
            (variable.voltage(), variable.current()),
            (None, Some(Ma(1_000)))
        );
        let standby = Some(Standby::Current(Ma(500)));
        for (request, expected) in [
            (point(5, 10_000), None),    // same PPS APDO
            (point(4, 10_500), None),    // +500 mV on a different APDO
            (point(5, 11_020), standby), // +520 mV
            (point(6, 9_000), None),     // downward
            (point(4, 10_000), None),    // leaving AVS: exactly +1 V
            (point(6, 11_000), standby), // leaving PPS: +1 V exceeds the smaller step
            (point(1, 15_000), standby), // leaving AVS: +4 V
            (point(0, 5_000), None),     // fixed downward
            (point(1, 15_000), standby), // fixed upward
            (battery, standby),          // entering a range supply
            (variable, standby),
            (point(0, 5_000), standby), // leaving a range, even downward
        ] {
            port.command.set(Some(Command::Request(request)));
            poll();
            assert_eq!(
                Message::parse(&port.take_tx()[0]).unwrap().objects(),
                [request.rdo().0]
            );
            port.feed(&[ACCEPT, PS_RDY]);
            poll();
            assert_eq!(
                port.events.take(),
                [
                    Event::Transition {
                        request,
                        standby: expected
                    },
                    Event::Contract(request)
                ]
            );
        }
    });
}

#[test]
fn queued_request_cannot_follow_a_reassigned_position_to_a_different_voltage() {
    replay(|port, poll| {
        // Position 2 changes from 9 V to 15 V before the queued command runs.
        port.feed(&[
            &[0xa1, 0x21, 0x2c, 0x91, 1, 0, 0x2c, 0xd1, 2, 0],
            ACCEPT,
            PS_RDY,
        ]);
        poll();
        let pos = ObjectPosition::from_index(1).unwrap();
        let old = port
            .source
            .get()
            .unwrap()
            .request(pos, Demand::Fixed(Ma(1_000)), false)
            .unwrap();
        port.take_tx();
        port.command.set(Some(Command::Request(old)));
        port.feed(&[
            &[0xa1, 0x27, 0x2c, 0x91, 1, 0, 0x2c, 0xb1, 4, 0],
            &[0xa3, 0x09],
            &[0xa6, 0x0b],
        ]);
        poll();
        assert_eq!(port.take_tx().len(), 1); // Only the response to the new offer.
        assert_eq!(port.events.take().last(), Some(&Event::InvalidCommand));
    });
}

#[test]
fn epr_preview_preserves_the_spr_contract_and_never_sends_a_request() {
    replay(|port, poll| {
        port.contract(poll);
        let spr = port.source.take().unwrap();
        port.send(poll, Command::GetEprOffer, &[0x90, 0x92, 2, 0x80, 1, 0]);
        let mut chunk = vec![0xb1, 0xf7, 36, 0x80];
        chunk.extend_from_slice(&CAPS[2..]);
        chunk.resize(30, 0);
        advance(39); // first chunk just inside tSenderResponse
        port.feed(&[&chunk]);
        poll();
        assert_eq!(port.take_tx(), [[0x91, 0x94, 0, 0x8c, 0, 0]]);
        advance(26); // new tChunkSenderResponse window (§9.1.2.1.2.5)
        port.feed(&[&[
            0xb1, 0xb9, 36, 0x88, 0, 0, 0xf4, 0xc1, 8, 1, 0x8c, 0x96, 0x31, 0xd2,
        ]]);
        poll();
        let [Event::EprOffer(pdos)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(
            pdos,
            [0x81912c, 0, 0, 0, 0, 0, 0, 0x0108c1f4, 0xd231968c, 0, 0]
        );
        let mut offers = SourcePdo::list(&pdos);
        assert_eq!(offers.next().unwrap().0.get(), 1);
        let (pos, SourcePdo::Fixed(fixed)) = offers.next().unwrap() else {
            panic!()
        };
        assert_eq!((pos.get(), fixed.voltage()), (8, Mv(28_000)));
        assert!(matches!(offers.next(), Some((pos, SourcePdo::EprAvs(_))) if pos.get() == 9));
        assert!(offers.next().is_none());
        assert!(port.source.get().is_none()); // select was not called
        assert!(port.take_tx().is_empty());
        let pos = ObjectPosition::from_index(0).unwrap();
        let req = spr.request(pos, Demand::Fixed(Ma(2_000)), false).unwrap();
        port.send(
            poll,
            Command::Request(req),
            &[0x82, 0x16, 0xc8, 0x20, 0x43, 0x11],
        );
    });
}

#[test]
fn epr_preview_does_not_require_the_source_to_advertise_epr() {
    replay(|port, poll| {
        port.feed(&[&[0xa1, 0x11, 0x2c, 0x91, 1, 0], ACCEPT, PS_RDY]);
        poll();
        assert!(!port.source.take().unwrap().epr_capable());
        port.events.take();
        port.take_tx();
        for invalid in [Command::EnterEpr, Command::GetSprOffer] {
            port.command.set(Some(invalid));
            poll();
            assert_eq!(port.events.take(), [Event::InvalidCommand]);
        }
        port.send(poll, Command::GetEprOffer, &[0x90, 0x92, 2, 0x80, 1, 0]);
        port.feed(&[&[0xb0, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::NotSupported]);
        // A UFP declines DR_Swap with Reject, even while deferring new AMSs.
        port.feed(&[&[0xa9, 9]]);
        poll();
        assert_eq!(port.take_tx(), [[0x84, 4]]);
        assert!(port.source.get().is_none());
    });
}

#[test]
fn enter_failed_requires_ack_and_ignores_only_the_reserved_reason() {
    for (reason, result) in [
        (1, EnterFailure::CableNotEprCapable),
        (4, EnterFailure::SourceUnable),
        (0xff, EnterFailure::Unknown),
    ] {
        replay(|port, poll| {
            port.contract(poll);
            port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
            port.feed(&[&[0xaa, 0x17, 0, 0, 0, 2], &[0xaa, 0x19, 0, 0, reason, 4]]);
            poll();
            assert_eq!(port.events.take(), [Event::EnterFailed(result)]);
            // A failed entry neither changes the contract nor retries by itself.
            advance(500);
            port.send(poll, Command::GetRevision, &[0x98, 4]);
        });
    }
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
        port.feed(&[&[0xaa, 0x17, 0, 0, 4, 4]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
    });
}

#[test]
fn alternating_rejected_requests_cannot_bypass_the_replay_guard() {
    replay(|port, poll| {
        port.contract(poll);
        let source = port.source.get().unwrap();
        let pos = ObjectPosition::from_index(0).unwrap();
        let request =
            |ma| Command::Request(source.request(pos, Demand::Fixed(Ma(ma)), false).unwrap());
        for (ma, id) in [(1_000, 7), (1_500, 9)] {
            port.command.set(Some(request(ma)));
            poll();
            assert_eq!(port.take_tx().len(), 1);
            port.feed(&[&[0xa4, id]]);
            poll();
            assert_eq!(port.events.take(), [Event::Rejected]);
            advance(100);
            poll();
        }
        // The second refusal must not evict the first. Require a fresh
        // advertisement before using even a third, distinct setting.
        for ma in [1_000, 1_500, 500] {
            port.command.set(Some(request(ma)));
            poll();
            assert_eq!(port.events.take(), [Event::InvalidCommand]);
            assert!(port.take_tx().is_empty());
        }
        port.send(poll, Command::GetSourceCapabilities, &[0x87, 6]);
        port.feed(&[&[0xa1, 0x1b, 0x2c, 0x91, 0x81, 0], &[0xa3, 13], &[0xa6, 15]]);
        poll();
        assert!(matches!(
            port.events.take()[..],
            [Event::Transition { standby: None, .. }, Event::Contract(_)]
        ));
        port.take_tx();
        port.send(poll, request(1_000), &[0x82, 0x1a, 0x64, 0x90, 0x41, 0x11]);
    });
}

#[test]
fn a_source_renegotiation_does_not_clear_the_ams_repeat_delay() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::GetRevision, &[0x98, 2]);
        port.feed(&[&[0xb0, 7]]); // Not_Supported
        poll();
        assert_eq!(port.events.take(), [Event::NotSupported]);
        port.command.set(Some(Command::GetRevision));
        poll();

        // Respond to fresh capabilities immediately, but don't repeat our
        // own Get_Revision until 100 ms after the negative response.
        advance(10);
        port.feed(&[&[0xa1, 0x19, 0x2c, 0x91, 0x81, 0], &[0xa3, 11], &[0xa6, 13]]);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x14, 0xc8, 0x20, 0x43, 0x11]]);
        advance(89);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1);
        poll();
        assert_eq!(port.take_tx(), [[0x98, 6]]);
    });
}

#[test]
fn legacy_wait_retry_stops_on_a_new_message_but_not_ping() {
    // PD 2.0 §§6.5.5.1 and 8.3.3.3.7. Ping is handled below the policy layer.
    for ping in [true, false] {
        replay(|port, poll| {
            port.feed(&[&[0x61, 0x11, 0x2c, 0x91, 1, 0], &[0x63, 3], &[0x66, 5]]);
            poll();
            port.take_tx();
            let [_, Event::Contract(request)] = port.events.take()[..] else {
                panic!()
            };
            port.send(
                poll,
                Command::Request(request),
                &[0x42, 0x12, 0xc8, 0x20, 3, 0x11],
            );
            port.feed(&[&[0x6c, 7]]);
            poll();
            assert_eq!(port.events.take(), [Event::Wait]);

            advance(50);
            if ping {
                port.feed(&[&[0x65, 9]]);
                poll();
                assert!(port.take_tx().is_empty());
            } else {
                port.feed(&[&[0x68, 9]]); // Get_Sink_Cap
                poll();
                assert_eq!(port.take_tx(), [[0x44, 0x14, 0xc8, 0x90, 1, 0]]);
            }
            advance(50);
            poll();
            if ping {
                assert_eq!(port.take_tx(), [[0x42, 0x14, 0xc8, 0x20, 3, 0x11]]);
            } else {
                assert!(port.take_tx().is_empty());
            }
        });
    }
}

#[test]
fn new_capabilities_supersede_a_wait_retry_but_not_the_local_holdoff() {
    // A fresh source AMS requires a response within 15 ms even if the
    // previous Wait was only 10 ms ago. A local Request is not a response.
    for established in [false, true] {
        for next in [CAPS, PPS_CAPS] {
            replay(|port, poll| {
                port.feed(&[CAPS]);
                poll();
                let initial = port.take_tx().pop().unwrap();
                if established {
                    port.feed(&[ACCEPT, PS_RDY]);
                    poll();
                    let [_, Event::Contract(request)] = port.events.take()[..] else {
                        panic!()
                    };
                    port.command.set(Some(Command::Request(request)));
                    poll();
                    assert_eq!(&port.take_tx()[0][2..], &initial[2..]);
                }
                port.feed(&[&[0xac, if established { 7 } else { 3 }]]);
                poll();
                assert_eq!(port.events.take(), [Event::Wait]);

                advance(10);
                port.deny_start.set(true);
                let mut caps = next.to_vec();
                caps[1] |= if established { 8 } else { 4 };
                port.feed(&[&caps]);
                poll();
                let replies = port.take_tx();
                assert_eq!(replies.len(), 1);
                assert_eq!(replies[0][0], 0x82);
                assert_eq!(replies[0][2..] == initial[2..], next == CAPS);
                port.feed(&[&[0xa3, 11], &[0xa6, 13]]);
                poll();
                let [_, Event::Contract(active)] = port.events.take()[..] else {
                    panic!()
                };
                assert!(port.take_tx().is_empty());

                port.deny_start.set(false);
                port.command.set(Some(Command::Request(active)));
                advance(89);
                poll();
                assert!(port.take_tx().is_empty());
                advance(1);
                poll();
                let tx = port.take_tx();
                assert_eq!(tx.len(), 1);
                assert_eq!(&tx[0][2..], &replies[0][2..]);
            });
        }
    }
}

#[test]
fn wait_retry_uses_the_ack_time_not_the_drivers_return_time() {
    replay(|port, poll| {
        port.contract(poll);
        let source = port.source.get().unwrap();
        let pos = ObjectPosition::from_index(0).unwrap();
        let request = source
            .request(pos, Demand::Fixed(Ma(1_000)), false)
            .unwrap();
        port.send(
            poll,
            Command::Request(request),
            &[0x82, 0x12, 0x64, 0x90, 0x41, 0x11],
        );
        port.rx_delay_ms.set(10);
        port.feed(&[&[0xac, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::Wait]);
        advance(89);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x14, 0x64, 0x90, 0x41, 0x11]]);
    });
}

/// The source has a question just when the wait is over.
#[test]
fn wait_retry_is_not_lost_to_another_message() {
    replay(|port, poll| {
        port.contract(poll);
        let source = port.source.get().unwrap();
        let pos = ObjectPosition::from_index(0).unwrap();
        let request = source
            .request(pos, Demand::Fixed(Ma(1_000)), false)
            .unwrap();
        port.send(
            poll,
            Command::Request(request),
            &[0x82, 0x12, 0x64, 0x90, 0x41, 0x11],
        );
        port.feed(&[&[0xac, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::Wait]);
        advance(100);
        // Get_Revision
        port.feed(&[&[0xb8, 9]]);
        poll();
        let sent = port.take_tx();
        assert_eq!(sent.len(), 2, "{sent:?}");
        assert_eq!(sent[1], [0x82, 0x16, 0x64, 0x90, 0x41, 0x11]);
    });
}

/// A PD 3.x source announces its message with SinkTxNG, or it is faster by a hair.
/// The sink repeats its Request afterwards, and the application needs not know.
#[test]
fn wait_retry_is_only_put_off_by_an_announced_message() {
    // The driver may take a while to hand over the message that was faster.
    for (announced, held) in [(true, 0), (false, 0), (false, 5), (false, 15)] {
        replay(|port, poll| {
            port.contract(poll);
            let source = port.source.get().unwrap();
            let pos = ObjectPosition::from_index(0).unwrap();
            let demand = Demand::Fixed(Ma(1_000));
            let request = source.request(pos, demand, false).unwrap();
            let sent = [0x82, 0x12, 0x64, 0x90, 0x41, 0x11];
            port.send(poll, Command::Request(request), &sent);
            port.feed(&[&[0xac, 7]]);
            poll();
            assert_eq!(port.events.take(), [Event::Wait]);
            advance(95);
            poll();
            port.blocked.set(announced);
            advance(5);
            if !announced {
                port.tx_error.set(Some(TxError::Discarded));
            }
            poll();
            port.take_tx();
            for _ in 0..held {
                advance(1);
                poll();
            }
            // Get_Revision
            port.feed(&[&[0xb8, 9]]);
            poll();
            port.blocked.set(false);
            for _ in 0..10 {
                advance(1);
                poll();
            }
            let sent: Vec<_> = port.take_tx().iter().map(|tx| tx[0] & 0x1f).collect();
            assert_eq!(sent, [12, 2], "{announced} {held}"); // Revision, then Request
            assert_eq!(port.events.take(), [], "{announced} {held}");
        });
    }
}

/// Without permission for too long, the application gets its Request back.
#[test]
fn wait_retry_is_returned_if_the_source_does_not_permit_it() {
    replay(|port, poll| {
        port.contract(poll);
        let source = port.source.get().unwrap();
        let pos = ObjectPosition::from_index(0).unwrap();
        let request = source.request(pos, Demand::Fixed(Ma(1_000)), false);
        let command = Command::Request(request.unwrap());
        let sent = [0x82, 0x12, 0x64, 0x90, 0x41, 0x11];
        port.send(poll, command, &sent);
        port.feed(&[&[0xac, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::Wait]);
        port.blocked.set(true);
        for _ in 0..400 {
            advance(1);
            poll();
        }
        assert_eq!(port.events.take(), [Event::Deferred(command)]);
        port.blocked.set(false);
        advance(50);
        poll();
        assert!(port.take_tx().is_empty());
    });
}

#[test]
fn manual_retry_does_not_replay_a_declined_operating_point() {
    replay(|port, poll| {
        port.contract(poll);
        port.manual_retry.set(true);
        let pos = ObjectPosition::from_index(0).unwrap();
        let req = port
            .source
            .get()
            .unwrap()
            .request(pos, Demand::Fixed(Ma(1_000)), false)
            .unwrap();
        port.command.set(Some(Command::Request(req)));
        poll();
        assert_eq!(port.take_tx().len(), 1);
        port.feed(&[&[0xac, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::Wait]);
        port.command.set(Some(Command::GetRevision));
        advance(99);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1);
        poll();
        assert_eq!(port.take_tx(), [[0x98, 4]]);
    });
}

#[test]
fn epr_requires_entry_echoes_the_exact_eighth_pdo_and_resets_on_lost_keep_alive() {
    replay(|port, poll| {
        enter_epr(port, poll);
        let caps = port.source.get().unwrap();
        let avs = ObjectPosition::from_index(8).unwrap();
        let request = |mv, ma| caps.request(avs, Demand::Avs(Mv(mv), Ma(ma)), false);
        assert_eq!(
            request(28_000, 2_000).unwrap().rdo().avs_voltage(),
            Mv(28_000)
        );
        assert!(request(28_000, 2_050).is_none()); // sink limit, not source limit
        assert!(request(27_950, 2_000).is_none()); // not a 100 mV step
        assert_eq!(
            caps.request_up_to(avs, Mv(25_100), Ma(5_000), false),
            request(25_100, 2_200)
        );
        // A rejected local exit (still at 28 V) must not postpone the keep-alive.
        advance(300);
        port.command.set(Some(Command::ExitEpr));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        advance(75);
        poll();
        assert_eq!(port.take_tx(), [[0x90, 0x98, 2, 0x80, 3, 0]]);
        advance(40);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

fn enter_epr(port: &Port, poll: &mut dyn FnMut()) {
    port.feed(&[CAPS, ACCEPT, PS_RDY]);
    port.command.set(Some(Command::EnterEpr));
    poll();
    assert_eq!(port.take_tx()[1], [0x8a, 0x12, 0, 0, 56, 1]);
    let mut chunk0 = vec![0xb1, 0xfb, 36, 0x80]; // ID 5, 36-byte EPR block
    chunk0.extend_from_slice(&CAPS[2..]);
    chunk0.resize(30, 0);
    port.feed(&[
        &[0xaa, 0x17, 0, 0, 0, 2], // Enter Acknowledged
        &[0xaa, 0x19, 0, 0, 0, 3], // Enter Succeeded
        &chunk0,
    ]);
    poll();
    assert_eq!(port.take_tx(), [[0x91, 0x94, 0, 0x8c, 0, 0]]);
    // Slots 8–9: fixed 28 V / 5 A and 15–28 V AVS / 140 W. Preserve the
    // reserved fixed bit in the echo and ignore AVS source reserved bit 16.
    port.feed(&[
        &[
            0xb1, 0xbd, 36, 0x88, 0, 0, 0xf4, 0xc1, 8, 1, 0x8c, 0x96, 0x31, 0xd2,
        ],
        &[0xa3, 0x0f],
        &[0xa6, 0x01],
    ]);
    poll();
    assert_eq!(
        port.take_tx(),
        [[0x89, 0x26, 0xc8, 0x20, 0x43, 0x81, 0xf4, 0xc1, 8, 1]]
    );
    assert!(matches!(port.events.take().last(), Some(Event::Contract(r)) if r.mode() == Mode::Epr));
}

#[test]
fn only_a_solicited_spr_offer_is_informational_in_epr_mode() {
    replay(|port, poll| {
        enter_epr(port, poll);
        port.send(poll, Command::GetSprOffer, &[0x87, 8]);
        advance(41); // no poll between expiry and the late reply
        port.feed(&[&[0xa1, 0x13, 0x2c, 0x91, 0x81, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
    replay(|port, poll| {
        enter_epr(port, poll);
        port.source.take();
        port.send(poll, Command::GetSprOffer, &[0x87, 8]);
        port.feed(&[&[0xa1, 0x13, 0x2c, 0x91, 0x81, 0]]);
        poll();
        assert!(
            matches!(port.events.take()[..], [Event::SprOffer(words)] if words.as_slice() == [0x81912c])
        );
        assert!(port.source.get().is_none());
        assert!(port.take_tx().is_empty());
        port.send(poll, Command::GetSprOffer, &[0x87, 10]);
        advance(40);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        port.feed(&[CAPS]); // late response no longer exempt from §7.30.7.3
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

/// §7.31.18.2: the source has to hear something every 500 ms, even if the plug has
/// just refused a question of the application.
#[test]
fn a_refusal_of_the_plug_does_not_hold_up_the_keep_alive() {
    for before in [1, 10, 20, 40, 59] {
        replay(|port, poll| {
            enter_epr(port, poll);
            port.send(poll, Command::SwapVconn, &[0x8b, 8]);
            port.feed(&[ACCEPT]);
            poll();
            port.take_tx();
            advance(375 - before);
            poll();
            assert!(port.take_tx().is_empty());
            port.command.set(Some(Command::DiscoverCable));
            let mut answers = 0;
            let mut answer_in = None;
            let mut waited = 375 - before;
            let keep_alive = loop {
                poll();
                if let Some(frame) = port.cable_tx.take().pop() {
                    // tVDMReceiverResponse. Accept for Soft_Reset, or Not_Supported.
                    let kind = if frame[0] & 0x1f == 13 { 0x83 } else { 0x90 };
                    answer_in = Some((14, kind));
                }
                if let Some((0, kind)) = answer_in {
                    port.cable(&[kind, 1 | answers << 1]);
                    answers += 1;
                    answer_in = None;
                    poll();
                }
                if let Some(frame) = port.take_tx().pop() {
                    break frame;
                }
                assert!(waited < 500, "{before}: no sign of life");
                advance(1);
                waited += 1;
                answer_in = answer_in.map(|(ms, kind)| (ms - 1, kind));
            };
            // Extended_Control, EPR_KeepAlive
            assert_eq!((keep_alive[0] & 0x1f, keep_alive[4]), (16, 3));
            assert!(answers > 0 && waited >= 375, "{before}: {waited} ms");
        });
    }
}

/// The plug answers with something else, and a message of the source comes before
/// the Soft_Reset that follows, or before the answer to that. The application hears
/// about it once, and its next attempt is not lost.
#[test]
fn a_failure_of_the_plug_is_reported_once() {
    for displaced in [true, false] {
        replay(|port, poll| {
            port.contract(poll);
            port.send(poll, Command::SwapVconn, &[0x8b, 2]);
            port.feed(&[&[0xa3, 7]]);
            poll();
            port.take_tx();
            advance(50);
            port.command.set(Some(Command::DiscoverCable));
            poll();
            port.cable(&[0x83, 1]);
            poll();
            port.cable(&[
                0x8f, 0x63, 0x41, 0xa8, 0, 0xff, 1, 0, 0, 0x24, 2, 0, 0, 0, 3, 0, 4, 0, 0x38, 0x20,
                0x68, 0, 0, 0, 0, 0,
            ]);
            poll();
            port.cable_tx.take();
            port.events.take();
            let command = Command::DiscoverSvids(DiscoveryTarget::Cable);
            port.command.set(Some(command));
            poll();
            assert_eq!(port.cable_tx.take().len(), 1);
            // Get_Status
            port.cable_displaced.set(displaced);
            port.cable(&[0x92, 5]);
            poll();
            assert_eq!(port.cable_tx.take().len(), 1);
            port.command.set(Some(command));
            // The driver discards everything until the message is read.
            port.cable_displaced.set(displaced);
            poll();
            advance(5);
            poll();
            port.cable_displaced.set(false);
            // Get_Sink_Cap
            port.feed(&[&[0xa8, 9]]);
            poll();
            assert_eq!(port.events.take(), [Event::Interrupted]);
            assert_eq!(port.take_tx().len(), 1);
            // Soft_Reset
            assert_eq!(port.cable_tx.take()[0][0] & 0x1f, 13);
            assert_eq!(port.hard_resets.get(), 0);
        });
    }
}

/// The plug has to be synchronized before the command. Whatever comes in between,
/// the application learns that its command is over.
#[test]
fn a_command_for_the_plug_always_ends() {
    let near = ModeTarget::Cable(CablePlug::Near);
    for payload in [true, false] {
        for case in ["message", "blocked", "blocked, reset", "reset", "displaced"] {
            replay(|port, poll| {
                port.payload.set(&[1, 2, 3, 4]);
                port.accept_data.set(true);
                port.contract(poll);
                // Only a DFP enters modes.
                port.feed(&[&[0xa9, 7]]);
                poll();
                port.take_tx();
                port.send(poll, Command::SwapVconn, &[0xab, 4]);
                port.feed(&[&[0x83, 9]]);
                poll();
                port.take_tx();
                advance(50);
                port.command.set(Some(Command::DiscoverCable));
                poll();
                port.cable(&[0x83, 1]);
                poll();
                port.cable(&[
                    0x8f, 0x63, 0x41, 0xa8, 0, 0xff, 1, 0, 0, 0x24, 2, 0, 0, 0, 3, 0, 4, 0, 0x38,
                    0x20, 0x68, 0, 0, 0, 0, 0,
                ]);
                poll();
                port.command
                    .set(Some(Command::DiscoverSvids(DiscoveryTarget::Cable)));
                poll();
                port.cable(&[0x8f, 0x25, 0x42, 0xa8, 0, 0xff, 0, 0, 0x87, 0x80]);
                poll();
                let Some(Event::Svids(page)) = port.events.take().pop() else {
                    panic!("no SVIDs");
                };
                let svid = page.iter().next().unwrap();
                port.command.set(Some(Command::DiscoverModes(svid)));
                poll();
                port.cable(&[0x8f, 0x27, 0x43, 0xa8, 0x87, 0x80, 1, 2, 3, 4]);
                poll();
                // Get_Status makes no sense, and Get_Sink_Cap displaces the Soft_Reset.
                port.command.set(Some(Command::GetCableManufacturerInfo));
                poll();
                port.cable_displaced.set(true);
                port.cable(&[0x92, 9]);
                poll();
                port.feed(&[&[0x88, 11]]);
                poll();
                advance(20);
                poll();
                port.events.take();
                port.take_tx();
                port.cable_tx.take();

                let entry = svid.enter(1).at(CablePlug::Near);
                let (command, end) = if payload {
                    let kind = PayloadKind::FirmwareUpdateRequest;
                    let end = Event::PayloadFailed(near, kind);
                    (Command::SendPayload(near, kind), end)
                } else {
                    let failed = ModeEvent::Failed(entry.mode(), ModeError::Interrupted);
                    let command = Command::Mode(ModeCommand::Enter(entry));
                    (command, Event::Mode(failed))
                };
                port.cable_displaced.set(case == "displaced");
                port.command.set(Some(command));
                poll();
                // Soft_Reset
                assert_eq!(port.cable_tx.take()[0][0] & 0x1f, 13);
                if case.starts_with("blocked") {
                    port.blocked.set(true);
                    port.cable(&[0x83, 1]);
                    poll();
                    advance(5);
                }
                let reset = case.ends_with("reset");
                if reset {
                    port.signaled.set(true);
                } else {
                    port.feed(&[&[0x88, 13]]);
                }
                poll();
                advance(1);
                poll();
                let events = port.events.take();
                let ends = events.iter().filter(|e| **e == end).count();
                assert_eq!(ends, 1, "{case}: {events:?}");
                let interrupted = events.contains(&Event::Interrupted);
                assert_eq!(interrupted, !reset, "{case}: {events:?}");
                assert!(port.cable_tx.take().is_empty(), "{case}");
            });
        }
    }
}

/// The same while the port waits for permission to send to its partner.
#[test]
fn a_payload_that_waits_for_permission_ends_with_a_reset() {
    replay(|port, poll| {
        port.payload.set(&[1, 2, 3, 4]);
        port.contract(poll);
        port.blocked.set(true);
        let kind = PayloadKind::FirmwareUpdateRequest;
        port.command
            .set(Some(Command::SendPayload(ModeTarget::Partner, kind)));
        poll();
        advance(5);
        port.signaled.set(true);
        poll();
        let failed = Event::PayloadFailed(ModeTarget::Partner, kind);
        assert_eq!(port.events.take(), [failed, Event::HardReset]);
    });
}

/// The same while it waits for the end of another exchange. A second one that does not
/// even get to wait must not look like the end of the first.
#[test]
fn a_payload_in_the_queue_ends_with_a_reset() {
    let kind = PayloadKind::FirmwareUpdateRequest;
    let command = Command::SendPayload(ModeTarget::Partner, kind);
    let failed = Event::PayloadFailed(ModeTarget::Partner, kind);
    for received in [true, false] {
        replay(|port, poll| {
            port.payload.set(&[1, 2, 3, 4]);
            port.contract(poll);
            port.command.set(Some(Command::GetRevision));
            poll();
            port.command.set(Some(command));
            poll();
            assert_eq!(port.events.take(), []);
            port.command.set(Some(command));
            poll();
            assert_eq!(port.events.take(), [Event::InvalidCommand]);
            advance(2);
            if received {
                port.signaled.set(true);
            } else {
                port.command.set(Some(Command::HardReset));
            }
            poll();
            let events = port.events.take();
            let ends = events.iter().filter(|event| **event == failed).count();
            assert_eq!(ends, 1, "{events:?}");
            assert!(events.contains(&Event::HardReset), "{events:?}");
        });
    }
}

#[test]
fn epr_wait_cap_deadline_covers_the_whole_advertisement() {
    // tTypeCSinkWaitCap does not restart for the final two bytes of
    // the seventh SPR position. Only a complete offer ends the wait.
    let last = &[0xb1, 0x9d, 28, 0x88, 0, 0][..];
    for (elapsed, frames) in [
        (4, &[last][..]),
        (5, &[last][..]),
        (5, &[][..]),
        (5, &[&[0xad, 1][..]][..]),
    ] {
        replay(|port, poll| {
            port.contract(poll);
            port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
            port.feed(&[&[0xaa, 0x17, 0, 0, 0, 2], &[0xaa, 0x19, 0, 0, 0, 3]]);
            poll();
            assert_eq!(port.events.take(), [Event::EnteredEpr]);
            advance(460);
            let mut first = [0; 30];
            first[..4].copy_from_slice(&[0xb1, 0xfb, 28, 0x80]);
            first[4..8].copy_from_slice(&CAPS[2..]);
            port.feed(&[&first]);
            poll();
            assert_eq!(port.take_tx(), [[0x91, 0x94, 0, 0x8c, 0, 0]]);
            advance(elapsed);
            port.rx_delay_ms.set(3); // only the acknowledgment time matters
            port.feed(frames);
            poll();
            if elapsed == 4 {
                assert_eq!(port.take_tx()[0][..2], [0x89, 0x26]);
                assert!(port.events.take().is_empty());
            } else {
                assert_eq!(port.events.take(), [Event::HardReset]);
                assert!(port.take_tx().is_empty());
            }
        });
    }
}

#[test]
fn epr_entry_and_exit_enforce_distinct_deadlines() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
        port.feed(&[&[0xaa, 0x17, 0, 0, 0, 2]]);
        poll();
        advance(501);
        port.feed(&[&[0xaa, 0x19, 0, 0, 0, 3]]); // late Enter Succeeded
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
        advance(30);
        port.feed(&[&[0xaa, 0x17, 0, 0, 0, 2]]);
        poll();
        advance(470); // tEnterEPR starts at Enter, not at Enter Acknowledged.
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
    });
    replay(|port, poll| {
        enter_epr(port, poll);
        let caps = port.source.get().unwrap();
        let pos = ObjectPosition::from_index(0).unwrap();
        let spr = caps.request(pos, Demand::Fixed(Ma(1_000)), false).unwrap();
        let highest = caps
            .highest_fixed(Mv(5_000)..=Mv(28_000), Ma(2_000), false)
            .unwrap();
        assert_eq!(highest.rdo().position().unwrap().get(), 8); // skip EPR padding
        port.command.set(Some(Command::Request(spr)));
        poll();
        assert_eq!(port.take_tx()[0][..2], [0x89, 0x28]); // still EPR_Request
        port.feed(&[ACCEPT, PS_RDY]);
        poll();
        assert_eq!(
            port.events.take(),
            [
                Event::Transition {
                    request: spr,
                    standby: None
                },
                Event::Contract(spr)
            ]
        );
        port.tx_delay_ms.set(10);
        port.send(poll, Command::ExitEpr, &[0x8a, 0x1a, 0, 0, 0, 5]);
        assert_eq!(port.events.take(), [Event::ExitedEpr]);
        advance(455); // tTypeCSinkWaitCap includes the driver's 10 ms.
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

#[test]
fn reentering_epr_cannot_reuse_a_contract_from_before_exit() {
    replay(|port, poll| {
        port.contract(poll);
        // Enter with only an SPR object, then exit. The SPR request
        // following exit is rejected, so the old 5 V supply stays active.
        let entry: &[&[u8]] = &[
            &[0xaa, 0x17, 0, 0, 0, 2],
            &[0xaa, 0x19, 0, 0, 0, 3],
            &[0xb1, 0xab, 4, 0x80, 0x2c, 0x91, 0x81, 0, 0, 0],
        ];
        port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
        port.feed(entry);
        port.feed(&[&[0xa3, 13], &[0xa6, 15]]);
        poll();
        assert!(matches!(
            port.events.take().last(),
            Some(Event::Contract(_))
        ));
        port.take_tx();
        port.send(poll, Command::ExitEpr, &[0x8a, 0x16, 0, 0, 0, 5]);
        port.feed(&[CAPS, &[0xa4, 3]]);
        poll();
        assert_eq!(port.events.take(), [Event::ExitedEpr, Event::Rejected]);
        port.take_tx();
        advance(100);
        port.send(poll, Command::EnterEpr, &[0x8a, 0x1a, 0, 0, 56, 1]);
        port.feed(entry);
        port.feed(&[&[0xa4, 13]]); // first EPR_Request of this entry rejected
        poll();
        assert_eq!(
            port.events.take(),
            [Event::EnteredEpr, Event::Rejected, Event::HardReset]
        );
    });
}

#[test]
fn ignored_sop_traffic_refreshes_idle_epr_but_not_the_ack_deadline() {
    for blocked in [false, true] {
        replay(|port, poll| {
            enter_epr(port, poll);
            if blocked {
                port.blocked.set(true);
                advance(375);
                poll(); // keep-alive due, waiting for SinkTxOK
            } else {
                advance(300);
            }
            // Acknowledged SOP, but ignored by the chunk layer (Table 6.57).
            port.feed(&[&[0xa2, 0x93, 2, 0xd0, 0, 0]]);
            port.blocked.set(false);
            poll();
            advance(75);
            poll();
            assert!(port.take_tx().is_empty());
            advance(300);
            poll();
            assert_eq!(port.take_tx(), [[0x90, 0x98, 2, 0x80, 3, 0]]);

            advance(39);
            port.feed(&[&[0xa2, 0x95, 2, 0xd0, 0, 0]]);
            poll();
            advance(1);
            poll();
            assert_eq!(port.events.take(), [Event::HardReset]);
        });
    }
}

#[test]
fn epr_faults_preempt_keep_alive_and_chunk_transfer() {
    replay(|port, poll| {
        enter_epr(port, poll);
        // A 28 V fixed PDO in slot 2 must cause Hard Reset, even during a query.
        port.send(poll, Command::GetRevision, &[0x98, 8]);
        port.feed(&[&[
            0xb1, 0xb3, 8, 0x80, 0x2c, 0x91, 0x81, 0, 0xf4, 0xc1, 8, 0, 0, 0,
        ]]);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert!(port.take_tx().is_empty());
    });
    // The same for EPR AVS in slot 2, but not for PPS, an SPR supply.
    for (apdo, valid) in [
        ([0x8c, 0x96, 0x31, 0xd2], false),
        ([0x3c, 0x32, 0xdc, 0xc0], true),
    ] {
        replay(|port, poll| {
            enter_epr(port, poll);
            let mut offer = vec![0xb1, 0xb3, 8, 0x80, 0x2c, 0x91, 0x81, 0];
            offer.extend(apdo);
            offer.extend([0, 0]);
            port.feed(&[&offer]);
            poll();
            assert_eq!(port.events.take().contains(&Event::HardReset), !valid);
            assert_eq!(port.take_tx().len(), usize::from(valid));
        });
    }
    replay(|port, poll| {
        enter_epr(port, poll);
        advance(375);
        poll();
        assert_eq!(port.take_tx(), [[0x90, 0x98, 2, 0x80, 3, 0]]);
        port.feed(&[&[0xaa, 0x13, 0, 0, 0, 5]]); // Exit while at 28 V
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert!(port.take_tx().is_empty());
    });
    replay(|port, poll| {
        enter_epr(port, poll);
        // EPR_Get_Sink_Cap starts an outgoing multi-chunk transfer.
        port.feed(&[&[0xb0, 0x93, 2, 0x80, 2, 0]]);
        poll();
        assert_eq!(port.take_tx()[0].len(), 30);
        port.feed(&[CAPS]); // Unsolicited SPR caps, not a Chunk Request.
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert!(port.take_tx().is_empty());
    });
}

#[test]
fn chunk_waits_service_resets_and_preserve_intervening_messages() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xb0, 0x97, 2, 0x80, 2, 0]]);
        poll();
        assert_eq!(port.take_tx()[0].len(), 30);
        port.command.set(Some(Command::HardReset));
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert_eq!(port.hard_resets.get(), 1);
    });
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::GetSourceCapabilitiesExtended, &[0x91, 2]);
        let mut chunk0 = vec![0xa1, 0xf7, 27, 0x80];
        chunk0.resize(30, 0);
        port.feed(&[&chunk0, &[0xb8, 9]]);
        poll();
        let frames = port.take_tx();
        assert_eq!(frames[0], [0x81, 0x94, 0, 0x8c, 0, 0]);
        assert_eq!(frames[1], [0x8c, 0x16, 0, 0, 0x10, 0x33]);
        assert_eq!(port.events.take(), [Event::Interrupted]);
    });
    replay(|port, poll| {
        port.contract(poll);
        // EPR_Get_Sink_Cap can arrive in SPR. Don't lose Get_Revision while
        // waiting for the second chunk to be requested.
        port.feed(&[&[0xb0, 0x97, 2, 0x80, 2, 0], &[0xb8, 9]]);
        poll();
        let frames = port.take_tx();
        assert_eq!(frames[0].len(), 30);
        assert_eq!(frames[1], [0x8c, 0x14, 0, 0, 0x10, 0x33]);
        assert_eq!(port.events.take(), [Event::Interrupted]);

        port.send(poll, Command::GetSourceCapabilitiesExtended, &[0x91, 6]);
        let mut chunk0 = vec![0xa1, 0xfb, 27, 0x80];
        chunk0.resize(30, 0);
        port.feed(&[&chunk0]);
        poll();
        assert_eq!(port.take_tx(), [[0x81, 0x98, 0, 0x8c, 0, 0]]);
        port.command.set(Some(Command::HardReset));
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
        assert_eq!(port.hard_resets.get(), 1);
    });
}

// B24 in the first source PDO and B23 in the Request jointly select
// unchunked SOP frames (Table 6.58). The other PDO bits match CAPS.
const LARGE_CAPS: &[u8] = &[0xa1, 0x11, 0x2c, 0x91, 0x81, 1];

fn unchunked(script: impl FnOnce(&Port, &mut dyn FnMut())) {
    replay_port(
        Port {
            unchunked: true,
            ..Port::default()
        },
        |port, poll| {
            port.feed(&[LARGE_CAPS, ACCEPT, PS_RDY]);
            poll();
            assert_eq!(port.take_tx(), [[0x82, 0x10, 0xc8, 0x20, 0xc3, 0x11]]);
            assert!(matches!(
                port.events.take().last(),
                Some(Event::Contract(_))
            ));
            script(port, poll);
        },
    );
}

/// The driver discards every message until the engine has read the frame that
/// came in. A policy that repeats its command at once must not keep it from that.
#[test]
fn displacing_frame_is_read_before_the_command_is_repeated() {
    replay(|port, poll| {
        port.contract(poll);
        port.tx_error.set(Some(TxError::Discarded));
        port.send(poll, Command::GetRevision, &[0x98, 2]);
        assert_eq!(port.events.take(), [Event::Interrupted]);
        port.command.set(Some(Command::GetRevision));
        poll();
        advance(EARLY_ANSWER - 1);
        poll();
        assert!(port.take_tx().is_empty());
        port.feed(&[&[0xa8, 7]]); // Get_Sink_Cap
        poll();
        let kinds: Vec<_> = port.take_tx().iter().map(|tx| tx[0] & 0x1f).collect();
        assert_eq!(kinds, [4, 24]); // Sink_Capabilities, then Get_Revision
    });
}

/// Figure 9.10: a retry of the message being answered displaces the answer. It
/// goes out again as the same message, and the next one gets the next ID.
#[test]
fn answer_displaced_by_a_retry_keeps_its_message_id() {
    replay(|port, poll| {
        port.contract(poll);
        port.tx_error.set(Some(TxError::Discarded));
        port.feed(&[&[0xa8, 7], &[0xa8, 7]]); // Get_Sink_Cap and its retry
        poll();
        let tx = port.take_tx();
        assert_eq!(tx.len(), 2);
        assert_eq!(tx[0], tx[1]);
        port.feed(&[&[0xa8, 9]]);
        poll();
        let next = port.take_tx();
        let id = |frame: &[u8]| frame[1] >> 1 & 7;
        assert_eq!(id(&next[0]), id(&tx[0]) + 1);
        assert!(port.events.take().is_empty());
    });
}

/// Some controllers also hand over the GoodCRC that they have checked.
#[test]
fn goodcrc_from_the_phy_is_no_message() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xa1, 7]]);
        poll();
        assert!(port.take_tx().is_empty());
        port.send(poll, Command::GetRevision, &[0x98, 2]);
        port.feed(&[&[0xa1, 3], &[0xac, 0x17, 0, 0, 0, 0x33]]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::Revision(_)]));
    });
}

/// §6.1.3.1: the first Source_Capabilities fix the revision, nothing else.
#[test]
fn only_the_first_capabilities_select_the_revision() {
    replay(|port, poll| {
        port.contract(poll);
        // The same offer with a Revision 2.0 header.
        port.feed(&[&[0x61, 0x17, 0x2c, 0x91, 0x81, 0]]);
        poll();
        let tx = port.take_tx();
        assert_eq!(tx.len(), 1);
        assert_eq!(tx[0][0], 0x82, "a Revision 3.x Request");
    });
}

/// The query only looks. The contract still needs its Request in time.
#[test]
fn unanswered_query_does_not_postpone_the_pps_request() {
    replay(|port, poll| {
        port.feed(&[PPS_CAPS, ACCEPT, PS_RDY]);
        poll();
        let request = port.take_tx().remove(0);
        port.events.take();
        advance(3_000);
        port.send(poll, Command::GetSourceCapabilities, &[0x87, 2]);
        advance(40);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        advance(959);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1); // 4 s after PS_RDY
        poll();
        let refresh = port.take_tx();
        assert_eq!(refresh.len(), 1);
        assert_eq!(refresh[0][2..], request[2..]);
    });
}

#[test]
fn source_that_does_not_know_epr_mode_is_reported() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::EnterEpr, &[0x8a, 0x12, 0, 0, 56, 1]);
        port.feed(&[&[0xb0, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::NotSupported]);
        assert!(port.take_tx().is_empty());
    });
}

/// The waits after a refused VCONN_Swap, and after the source has taken VCONN
/// back, belong to the old connection.
#[test]
fn hard_reset_ends_the_wait_before_another_vconn_swap() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        port.feed(&[&[0xa3, 7], &[0xab, 9], &[0xa6, 11]]);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::VconnSource(true), Event::VconnSource(false)]
        );
        port.take_tx();
        port.command.set(Some(Command::SwapVconn));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        port.command.set(Some(Command::HardReset));
        poll();
        advance(DISCARD);
        poll();
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        port.feed(&[&[0xac, 7]]); // Wait
        poll();
        assert_eq!(port.events.take(), [Event::Wait]);
        port.command.set(Some(Command::HardReset));
        poll();
        advance(DISCARD);
        poll();
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
    });
}

#[test]
fn discarded_first_request_does_not_select_the_extended_format() {
    replay_port(
        Port {
            unchunked: true,
            ..Port::default()
        },
        |port, poll| {
            // No GoodCRC for the initial Request. Recover the interrupted
            // source AMS, then negotiate again without source unchunked support.
            port.tx_error.set(Some(TxError::Discarded));
            port.feed(&[LARGE_CAPS]);
            poll();
            // What displaced it is not an answer to it.
            port.feed(&[&[0xa1 | 6, 3]]);
            poll();
            assert_eq!(port.events.take(), [Event::SoftReset]);
            assert_eq!(
                port.take_tx(),
                [vec![0x82, 0x10, 0xc8, 0x20, 0xc3, 0x11], vec![0x8d, 0]]
            );
            port.feed(&[
                &[0xa3, 1],
                &[0xa1, 0x13, 0x2c, 0x91, 0x81, 0],
                &[0xa3, 5],
                &[0xa6, 7],
            ]);
            poll();
            assert!(matches!(
                port.events.take()[..],
                [Event::Transition { .. }, Event::Contract(_)]
            ));
            assert_eq!(port.take_tx(), [[0x82, 0x12, 0xc8, 0x20, 0xc3, 0x11]]);
            port.send(poll, Command::GetEprOffer, &[0x90, 0x94, 2, 0x80, 1, 0]);
        },
    );
}

#[test]
fn unchunked_sop_carries_complete_blocks_and_only_hard_reset_reopens_negotiation() {
    unchunked(|port, poll| {
        port.send(poll, Command::GetEprOffer, &[0x90, 0x82, 2, 0, 1, 0]);
        let mut offer = vec![0xb1, 0x87, 36, 0];
        offer.extend_from_slice(&LARGE_CAPS[2..]);
        offer.resize(32, 0);
        offer.extend([0xf4, 0xc1, 8, 1, 0x8c, 0x96, 0x31, 0xd2]);
        port.feed(&[&offer, &[0xb0, 0x89, 2, 0, 2, 0]]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::EprOffer(p)] if p[8] == 0xd231968c));
        let mut sink = vec![0x92, 0x84, 36, 0, 0xc8, 0x90, 1, 0, 0x28, 0x32, 0xdc, 0xc0];
        sink.resize(32, 0);
        sink.extend([0xc8, 0xc0, 8, 0, 0x38, 0x96, 0x30, 0xd2]);
        assert_eq!(port.take_tx(), [sink]); // no chunk requests, one reply

        // A subsequent offer without B24 cannot change the format, even
        // after a Soft_Reset. A one-byte request must have no padding.
        port.feed(&[&[0xad, 1], CAPS, ACCEPT, PS_RDY]);
        poll();
        assert_eq!(
            port.take_tx(),
            [vec![0x83, 0], vec![0x82, 0x12, 0xc8, 0x20, 0xc3, 0x11]]
        );
        let status = Command::GetBatteryStatus(BatteryRef::new(0).unwrap());
        port.send(poll, status, &[0x84, 0x84, 1, 0, 0]);
        port.command.set(Some(Command::HardReset));
        poll();
        assert_eq!(port.events.take().last(), Some(&Event::HardReset));
        advance(DISCARD);
        poll();
        port.contract(poll); // only the sink now supports unchunked
        port.send(poll, status, &[0x84, 0x92, 1, 0x80, 0, 0]);
    });
}

#[test]
fn unchunked_requires_both_ports_and_never_applies_to_cables() {
    replay(|port, poll| {
        port.feed(&[LARGE_CAPS, ACCEPT, PS_RDY]);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x10, 0xc8, 0x20, 0x43, 0x11]]);
        port.send(poll, Command::GetEprOffer, &[0x90, 0x92, 2, 0x80, 1, 0]);
    });
    unchunked(|port, poll| {
        identify_active_cable(port, poll, false);
        port.command.set(Some(Command::GetCableManufacturerInfo));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x86, 0x94, 2, 0x80, 0, 0]]);
        port.cable(&[0x87, 0xa5, 6, 0x80, 1, 0, 4, 0, b'A', 0]);
        poll();
        assert!(matches!(
            port.events.take()[..],
            [Event::CableManufacturerInfo(_)]
        ));
        // The same Chunked bit on SOP is a protocol error.
        port.feed(&[&[0xa4, 0x99, 1, 0x80, 0, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
    });
}

#[test]
fn peer_without_chunking_can_acknowledge_only_chunk_zero() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xb0, 0x97, 2, 0x80, 2, 0]]);
        poll();
        assert_eq!(port.take_tx()[0].len(), 30);
        advance(27); // tChunkSenderRequest elapsed
        poll();
        assert!(port.take_tx().is_empty());
        advance(18); // tChunkingNotSupported
        port.feed(&[&[0xb0, 9]]);
        poll();
        assert_eq!(port.events.take(), [Event::NotSupported]);
    });
}

#[test]
fn partner_information_and_battery_queries_round_trip_without_changing_contract() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::GetSourceCapabilitiesExtended, &[0x91, 2]);
        let mut ext = vec![0xa1, 0xf7, 25, 0x80, 0x34, 0x12];
        ext.resize(26, 0);
        ext.extend([0x11, 65, 140, 0]); // one fixed battery, one swappable, PDPs, padding
        port.feed(&[&ext]);
        poll();
        let [Event::SourceCapabilitiesExtended(caps)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(
            (caps.vid(), caps.spr_pdp_w(), caps.epr_pdp_w()),
            (0x1234, Some(65), Some(140))
        );
        assert_eq!(
            caps.batteries().map(BatteryRef::get).collect::<Vec<_>>(),
            [0, 4]
        );
        let slot = caps.batteries().last().unwrap();
        port.send(
            poll,
            Command::GetBatteryCapabilities(slot),
            &[0x83, 0x94, 1, 0x80, 4, 0],
        );
        port.feed(&[&[0xa5, 0xb9, 9, 0x80, 1, 0, 2, 0, 0x23, 1, 0x10, 1, 0, 0]]);
        poll();
        let [Event::BatteryCapabilities(reference, cap)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(reference, slot);
        assert_eq!(
            (cap.design_capacity, cap.last_full_capacity),
            (
                BatteryCapacity::DeciWattHours(291),
                BatteryCapacity::DeciWattHours(272)
            )
        );
        port.send(
            poll,
            Command::GetBatteryStatus(slot),
            &[0x84, 0x96, 1, 0x80, 4, 0],
        );
        port.feed(&[&[0xa5, 0x1b, 0, 2, 80, 0]]);
        poll();
        let [Event::BatteryStatus(reference, status)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(reference, slot);
        assert_eq!(status.capacity_dwh(), Some(80));
        assert_eq!(status.charge_state(), Some(ChargeState::Charging));

        port.send(
            poll,
            Command::GetManufacturerInfo,
            &[0x86, 0x98, 2, 0x80, 0, 0],
        );
        port.feed(&[&[0xa7, 0xad, 6, 0x80, 1, 0, 2, 0, b'A', 0]]);
        poll();
        let [Event::ManufacturerInfo(info)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!((info.vid, info.pid, info.name()), (1, 2, b"A".as_slice()));
        port.send(poll, Command::GetSourceInfo, &[0x97, 10]);
        port.feed(&[&[0xab, 0x2f, 1, 2, 3, 4, 5, 6, 7, 8]]);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::SourceInfo(SourceInfo {
                sido1: 0x0403_0201,
                sido2: Some(0x0807_0605),
            })]
        );
        port.send(poll, Command::GetRevision, &[0x98, 12]);
        port.feed(&[&[0xac, 0x11, 0, 0, 0x10, 0x33]]);
        poll();
        assert_eq!(port.events.take(), [Event::Revision(Revision::R3_3_V1_0)]);
        port.send(poll, Command::GetSinkCapabilities, &[0x88, 14]);
        port.feed(&[&[0xa4, 0x13, 100, 0x90, 1, 0]]);
        poll();
        let [Event::SinkCapabilities(words)] = port.events.take()[..] else {
            panic!()
        };
        assert!(matches!(SinkPdo::list(words.as_slice()).next(),
            Some((pos, SinkPdo::Fixed(p))) if pos.get() == 1
                && p.voltage() == Mv(5_000) && p.operational_current() == Ma(1_000)));
        assert!(port.take_tx().is_empty());
    });
}

#[test]
fn alerts_select_the_right_battery_and_short_status_does_not_invent_power_fields() {
    replay(|port, poll| {
        port.contract(poll);
        // Battery Status Change for fixed 1 and hot-swappable 6, plus OVP.
        port.feed(&[&[0xa6, 0x17, 0, 0, 0x24, 0x42]]);
        poll();
        let [Event::Alert(alert)] = port.events.take()[..] else {
            panic!()
        };
        assert!(alert.wants_status());
        assert!(alert.changed_batteries().map(BatteryRef::get).eq([1, 6]));
        let slot = alert.changed_batteries().last().unwrap();
        port.send(
            poll,
            Command::GetBatteryManufacturerInfo(slot),
            &[0x86, 0x92, 2, 0x80, 1, 6],
        );
        port.feed(&[&[0xa7, 0xa9, 6, 0x80, 1, 0, 2, 0, b'B', 0]]);
        poll();
        assert!(
            matches!(port.events.take()[..], [Event::BatteryManufacturerInfo(id, info)]
            if id == slot && info.name() == b"B")
        );

        port.send(poll, Command::GetStatus, &[0x92, 4]);
        port.feed(&[&[0xa2, 0xab, 5, 0x80, 33, 0x0e, 0x40, 8, 2, 0]]);
        poll();
        let [Event::Status(old)] = port.events.take()[..] else {
            panic!()
        };
        assert!(old.ovp() && old.battery_powered());
        assert_eq!(
            (old.external_power(), old.present_battery_input()),
            (3, 0x40)
        );
        assert_eq!((old.power_limited(), old.power_state()), (None, None));
        assert!(!old.valid_for_sink());
        port.send(poll, Command::GetStatus, &[0x92, 6]);
        port.feed(&[&[0xa2, 0xbd, 7, 0x80, 33, 4, 0xff, 0, 2, 0xc1, 0xff, 0, 0, 0]]);
        poll();
        let [Event::Status(new)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!((new.external_power(), new.present_battery_input()), (0, 0));
        assert_eq!(
            (
                new.power_limited(),
                new.power_state(),
                new.power_indicator()
            ),
            (Some(0), Some(0), None)
        );
    });
}

#[test]
fn unsolicited_supported_replies_are_not_unsupported_requests() {
    for reply in [
        &[0xa2, 0xa7, 5, 0x80, 25, 0, 0, 0, 2, 0][..], // Status
        &[
            0xaf, 0xf7, 24, 0x80, 0x34, 0x12, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 5,
            5, 0, 0, 0, 0, 0,
        ], // Sink_Capabilities_Extended
        &[0xb0, 0x97, 2, 0x80, 4, 0],                  // EPR_Keep_Alive_Ack
    ] {
        replay(|port, poll| {
            port.contract(poll);
            port.feed(&[reply]);
            poll();
            assert_eq!(port.events.take(), [Event::SoftReset]);
            assert_eq!(port.take_tx(), [[0x8d, 0]]);
        });
    }
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xb0, 0x97, 2, 0x80, 5, 0]]); // invalid ECDB type, Table 6.72
        poll();
        assert_eq!(port.take_tx(), [[0x90, 2]]);
    });
}

#[test]
fn query_negative_replies_follow_the_negotiated_revision_and_ams() {
    // PD 3.x Table 7.4 permits Reject for EPR_Get_Source_Cap, not
    // Get_Sink_Cap or information queries. PD 2.0 §6.3.4 uses Reject
    // instead of Not_Supported for a source-only partner.
    for (command, reply, expected) in [
        (Command::GetRevision, 0xa4, Event::SoftReset),
        (Command::GetSinkCapabilities, 0xa4, Event::SoftReset),
        (Command::GetEprOffer, 0xa4, Event::Rejected),
        (Command::GetSinkCapabilities, 0xb0, Event::NotSupported),
        (Command::GetSinkCapabilities, 0x64, Event::Rejected),
        (Command::GetSinkCapabilities, 0x70, Event::SoftReset),
    ] {
        replay(|port, poll| {
            let legacy = reply & 0x80 == 0;
            if legacy {
                port.feed(&[&[0x61, 0x11, 0x2c, 0x91, 1, 0], &[0x63, 3], &[0x66, 5]]);
                poll();
                port.take_tx();
                port.events.take();
            } else {
                port.contract(poll);
            }
            port.command.set(Some(command));
            poll();
            assert_eq!(port.take_tx().len(), 1);
            port.feed(&[&[reply, 7]]);
            poll();
            assert_eq!(port.events.take(), [expected], "{command:?}, {reply:#x}");
            if expected == Event::SoftReset {
                assert_eq!(port.take_tx(), [[if legacy { 0x4d } else { 0x8d }, 0]]);
            } else {
                assert!(port.take_tx().is_empty());
            }
        });
    }
}

#[test]
fn unsupported_timeout_and_malformed_response_have_distinct_outcomes() {
    replay(|port, poll| {
        port.contract(poll);
        // Table 6.57: ignore a full-sized chunk with reserved number 10.
        let mut bad = vec![0xa1, 0xf7, 26, 0xd0];
        bad.resize(30, 0);
        port.feed(&[&bad, &[0xb0, 9]]);
        poll();
        assert_eq!(port.events.take(), [Event::NotSupported]);
        advance(100);
        port.send(poll, Command::GetRevision, &[0x98, 2]);
        port.feed(&[&[0xb0, 11]]);
        poll();
        assert_eq!(port.events.take(), [Event::NotSupported]);
        advance(100);
        port.send(
            poll,
            Command::GetManufacturerInfo,
            &[0x86, 0x94, 2, 0x80, 0, 0],
        );
        advance(40);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        port.send(poll, Command::GetSourceInfo, &[0x97, 6]);
        // Earlier 3.x partners can omit SIDO2. Do not invent a zero PDP.
        port.feed(&[&[0xab, 0x1d, 45, 45, 60, 0]]);
        poll();
        let [Event::SourceInfo(info)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!((info.max_pdp_w(), info.max_pdp_mw()), (60, None));
        port.send(poll, Command::GetStatus, &[0x92, 8]);
        // A truncated SDB has no Event Flag or Temperature Status.
        port.feed(&[&[0xa2, 0x9f, 2, 0x80, 0, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
    });
}

#[test]
fn sink_alert_and_status_are_latched_until_their_own_goodcrc() {
    // OVP event, normal temperature. OCP is not a sink ADO flag.
    let status = Status::new([35, 0, 0, 8, 2, 0, 0]);
    let alert = SinkAlert::new(Alert(1 << 30), status).unwrap();
    for bits in [0, 1 << 26, 1 << 27, 1 << 29 | 1 << 25] {
        assert!(SinkAlert::new(Alert(bits), status).is_none());
    }
    replay(|port, poll| {
        port.contract(poll);
        port.status.set(Some(status));
        port.send(
            poll,
            Command::SendAlert(alert),
            &[0x86, 0x12, 0, 0, 0, 0x40],
        );
        assert_eq!(port.events.take(), [Event::AlertSent(alert)]);
        let updated = Status::new([36, 0, 0, 8, 2, 0, 0]);
        port.status.set(Some(updated));
        port.feed(&[&[0xb2, 7]]); // Get_Status
        poll();
        assert_eq!(
            port.take_tx(),
            [[0x82, 0xb4, 7, 0x80, 36, 0, 0, 8, 2, 0, 0, 0, 0, 0]]
        );
        assert_eq!(
            port.events.take(),
            [Event::StatusSent(updated), Event::AlertFinished]
        );

        port.tx_error.set(Some(TxError::NoGoodCrc));
        port.feed(&[&[0xb2, 9]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]); // never StatusSent
    });
    replay(|port, poll| {
        port.contract(poll);
        port.status.set(Some(Status::new([35, 0, 0, 0, 6, 0, 0]))); // OTP flag missing
        port.feed(&[&[0xb2, 7]]);
        poll();
        assert_eq!(port.take_tx(), [[0x90, 2]]); // Not_Supported
        port.command.set(Some(Command::SendAlert(alert)));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        port.status.set(Some(status));
        port.tx_error.set(Some(TxError::Discarded));
        port.send(
            poll,
            Command::SendAlert(alert),
            &[0x86, 0x14, 0, 0, 0, 0x40],
        );
        assert_eq!(port.events.take(), [Event::Interrupted]); // never AlertSent
        advance(EARLY_ANSWER);
        port.send(
            poll,
            Command::SendAlert(alert),
            &[0x86, 0x16, 0, 0, 0, 0x40],
        );
        port.command.set(Some(Command::GetRevision));
        advance(39);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::AlertSent(alert), Event::AlertFinished]
        );
        assert_eq!(port.take_tx(), [[0x98, 8]]);
    });
}

#[test]
fn unsupported_alert_observes_the_same_ams_repeat_limit_as_queries() {
    replay(|port, poll| {
        port.contract(poll);
        let status = Status::new([35, 0, 0, 8, 2, 0, 0]);
        let alert = SinkAlert::new(Alert(1 << 30), status).unwrap();
        port.status.set(Some(status));
        port.send(
            poll,
            Command::SendAlert(alert),
            &[0x86, 0x12, 0, 0, 0, 0x40],
        );
        port.feed(&[&[0xb0, 7]]); // Alert support is optional (Table 7.4).
        poll();
        let events = port.events.take();
        // A new occurrence with the same payload is still the same AMS.
        port.command.set(Some(Command::SendAlert(alert)));
        advance(99);
        poll();
        assert!(port.take_tx().is_empty());
        assert_eq!(events, [Event::AlertSent(alert), Event::NotSupported]);
        advance(1);
        poll();
        assert_eq!(port.take_tx(), [[0x86, 0x14, 0, 0, 0, 0x40]]);
    });
}

#[test]
fn blocked_commands_defer_without_spending_an_id_or_replaying_the_request() {
    replay(|port, poll| {
        port.contract(poll);
        let source = port.source.get().unwrap();
        let pos = ObjectPosition::from_index(0).unwrap();
        let request = source
            .request(pos, Demand::Fixed(Ma(1_000)), false)
            .unwrap();
        port.blocked.set(true);
        port.command.set(Some(Command::Request(request)));
        poll();
        advance(99);
        poll();
        assert!(port.events.take().is_empty());
        advance(1);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::Deferred(Command::Request(request))]
        );
        assert!(port.take_tx().is_empty());
        port.blocked.set(false);
        port.send(poll, Command::GetRevision, &[0x98, 2]); // still ID 1
    });
    replay(|port, poll| {
        active_cable(port, poll, true);
        let query = Command::GetCableStatus(CablePlug::Far);
        port.command.set(Some(query));
        poll();
        assert_eq!(port.far_tx.take(), [[0x8d, 0]]);
        // Losing permission after synchronization must not send Get_Status,
        // nor repeat the acknowledged Soft_Reset when policy retries.
        port.blocked.set(true);
        port.far(&[0x83, 1]);
        poll();
        advance(100);
        poll();
        assert_eq!(port.events.take(), [Event::Deferred(query)]);
        assert!(port.far_tx.take().is_empty());
        port.blocked.set(false);
        port.command.set(Some(query));
        poll();
        assert_eq!(port.far_tx.take(), [[0x92, 2]]);
    });
}

#[test]
fn final_rp_check_defers_only_new_ams_and_preserves_each_message_id() {
    replay(|port, poll| {
        // SinkTxOK was sampled but changed before hardware submission.
        port.deny_start.set(true);
        port.contract(poll); // Request is part of the source's AMS.
        port.command.set(Some(Command::GetStatus));
        poll();
        assert_eq!(port.events.take(), [Event::Deferred(Command::GetStatus)]);
        assert!(port.take_tx().is_empty());
        port.feed(&[&[0xb8, 7]]); // Get_Revision still needs its reply.
        poll();
        assert_eq!(port.take_tx(), [[0x8c, 0x12, 0, 0, 0x10, 0x33]]);
        port.deny_start.set(false);
        port.send(poll, Command::GetRevision, &[0x98, 4]);
    });
    replay(|port, poll| {
        active_cable(port, poll, true);
        port.deny_start.set(true);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(
            port.events.take(),
            [Event::Deferred(Command::DiscoverCable)]
        );
        assert!(port.cable_tx.take().is_empty());
        // Neither the previous identity nor the plug's ID may be lost.
        port.deny_start.set(false);
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 4]]);
    });
}

#[test]
fn deferred_periodic_refresh_yields_then_retries_the_same_id() {
    replay(|port, poll| {
        port.feed(&[PPS_CAPS, ACCEPT, PS_RDY]);
        poll();
        port.take_tx();
        port.events.take();
        port.deny_start.set(true);
        advance(4_000);
        poll();
        port.deny_start.set(false);
        advance(4);
        poll();
        assert!(port.take_tx().is_empty());
        advance(1);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x12, 0x28, 0x84, 0x43, 0x21]]);
        assert!(port.events.take().is_empty());
    });
}

#[test]
fn bist_test_data_only_allows_goodcrc_but_can_be_ended_by_local_hard_reset() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xa3, 0x17, 0, 0, 0, 0x80], &[0xb8, 9]]); // BIST then Get_Revision
        poll();
        assert!(port.take_tx().is_empty());
        port.command.set(Some(Command::HardReset));
        poll();
        assert_eq!(port.hard_resets.get(), 1);
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

#[test]
fn hard_reset_preempts_sink_tx_ng_and_negative_response_delay() {
    for blocked in [false, true] {
        replay(|port, poll| {
            port.contract(poll);
            port.blocked.set(blocked);
            port.command.set(Some(Command::GetStatus));
            poll();
            if !blocked {
                assert_eq!(port.take_tx(), [[0x92, 2]]);
                port.feed(&[&[0xb0, 7]]);
                poll();
                assert_eq!(port.events.take(), [Event::NotSupported]);
            }
            port.command.set(Some(Command::HardReset));
            poll();
            assert_eq!(port.hard_resets.get(), 1);
            assert_eq!(port.events.take(), [Event::HardReset]);
            assert!(port.take_tx().is_empty());
        });
    }
}

#[test]
fn identity_negotiates_svdm_version_and_nothing_may_interrupt_discovery() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(
            poll,
            Command::DiscoverIdentity,
            &[0x8f, 0x12, 1, 0xa8, 0, 0xff],
        );
        port.feed(&[&[0xaf, 0x17, 0xc1, 0xa0, 0, 0xff]]); // BUSY, v2.0
        poll();
        assert_eq!(port.events.take(), [Event::IdentityBusy]);
        advance(50);
        port.send(
            poll,
            Command::DiscoverIdentity,
            &[0x8f, 0x14, 1, 0xa0, 0, 0xff],
        );
        port.feed(&[&[
            0xaf, 0x49, 0x41, 0xa0, 0, 0xff, 0x34, 0x12, 0, 0, 5, 0, 0, 0, 0, 1, 0x78, 0x56,
        ]]);
        poll();
        let [Event::Identity(id)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(
            (id.header().vid(), id.xid(), id.product().pid()),
            (0x1234, 5, 0x5678)
        );
        port.send(
            poll,
            Command::DiscoverIdentity,
            &[0x8f, 0x16, 1, 0xa0, 0, 0xff],
        );
        port.feed(&[&[0xa8, 11]]); // Get_Sink_Cap, see Table 7.1
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
    });
}

#[test]
fn discovery_requires_modal_identity_and_a_terminated_svid_list() {
    replay(|port, poll| {
        let discover = Command::DiscoverSvids(DiscoveryTarget::Partner);
        port.contract(poll);
        port.command.set(Some(discover));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        port.send(
            poll,
            Command::DiscoverIdentity,
            &[0x8f, 0x12, 1, 0xa8, 0, 0xff],
        );
        port.feed(&[&[
            // Seven-object DRD ACK: UFP, zero pad, DFP. Both VDOs v1.3.
            0xaf, 0x77, 0x41, 0xa0, 0, 0xff, 1, 0, 0, 0xd5, 2, 0, 0, 0, 3, 0, 4, 0, 0x13, 8, 0,
            0x6d, 0, 0, 0, 0, 0xe5, 0x0d, 0, 0x67,
        ]]);
        poll();
        let [Event::Identity(identity)] = port.events.take()[..] else {
            panic!()
        };
        let ufp = identity.ufp_vdo().unwrap();
        let dfp = identity.dfp_vdo().unwrap();
        assert_eq!(
            (
                ufp.device_capability(),
                ufp.highest_speed(),
                ufp.usb_lanes()
            ),
            (13, 3, Some(2))
        );
        assert_eq!((dfp.port_number(), dfp.alternate_modes()), (5, Some(5)));
        assert_eq!((dfp.highest_speed(), dfp.usb_lanes()), (Some(4), Some(2)));
        // SVDM 2.0 was negotiated. A full page has no terminator yet.
        port.send(poll, discover, &[0x8f, 0x14, 2, 0xa0, 0, 0xff]);
        port.feed(&[&[
            0xaf, 0x79, 0x42, 0xa0, 0, 0xff, 2, 0, 1, 0, 4, 0, 3, 0, 6, 0, 5, 0, 8, 0, 7, 0, 10, 0,
            9, 0, 12, 0, 11, 0,
        ]]);
        poll();
        let [Event::Svids(page)] = port.events.take()[..] else {
            panic!()
        };
        assert!(page.more());
        assert!(page.iter().map(|s| s.id()).eq(1..=12));
        let id = page.iter().next().unwrap();
        port.command.set(Some(Command::DiscoverModes(id)));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        port.send(poll, discover, &[0x8f, 0x16, 2, 0xa0, 0, 0xff]);
        port.feed(&[&[0xaf, 0x2b, 0x42, 0xa0, 0, 0xff, 0, 0, 0, 0]]);
        poll();
        let [Event::Svids(end)] = port.events.take()[..] else {
            panic!()
        };
        assert!(!end.more() && end.iter().next().is_none());
        let modes = Command::DiscoverModes(id);
        port.send(poll, modes, &[0x8f, 0x18, 3, 0xa0, 1, 0]);
        port.feed(&[&[0xaf, 0x1d, 0xc3, 0xa0, 1, 0]]); // BUSY
        poll();
        assert_eq!(
            port.events.take(),
            [Event::DiscoveryBusy(DiscoveryTarget::Partner)]
        );
        advance(49);
        port.command.set(Some(modes));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        advance(1);
        port.send(poll, modes, &[0x8f, 0x1a, 3, 0xa0, 1, 0]);
        port.feed(&[&[0xaf, 0x3f, 0x43, 0xa0, 1, 0, 1, 2, 3, 4, 5, 6, 7, 8]]);
        poll();
        let [Event::Modes(svid, modes_ack)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(svid, id);
        assert_eq!(modes_ack.vdos(), &[0x04030201, 0x08070605]);
        // Source invalidates the discovery results. Don't use a stale ID.
        port.feed(&[&[0xa6, 0x11, 0, 0x10, 0, 0]]);
        port.command.set(Some(modes));
        poll();
        assert_eq!(
            port.events.take(),
            [Event::Alert(Alert(1 << 12)), Event::InvalidCommand]
        );
        assert!(port.take_tx().is_empty());
    });
}

fn active_cable(port: &Port, poll: &mut dyn FnMut(), second: bool) {
    port.contract(poll);
    identify_active_cable(port, poll, second);
}

fn identify_active_cable(port: &Port, poll: &mut dyn FnMut(), second: bool) {
    port.send(poll, Command::SwapVconn, &[0x8b, 2]);
    port.feed(&[&[0xa3, 7]]);
    poll();
    assert_eq!(port.take_tx(), [[0x86, 4]]);
    assert_eq!(port.events.take(), [Event::VconnSource(true)]);
    advance(50);
    port.command.set(Some(Command::DiscoverCable));
    poll();
    assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
    port.cable(&[0x83, 1]);
    poll();
    assert_eq!(port.cable_tx.take(), [[0x8f, 0x12, 1, 0xa8, 0, 0xff]]);
    // Modal active cable, SVDM 2.1, VDO 1.3, second controller in bit 3.
    port.cable(&[
        0x8f,
        0x63,
        0x41,
        0xa8,
        0,
        0xff,
        1,
        0,
        0,
        0x24,
        2,
        0,
        0,
        0,
        3,
        0,
        4,
        0,
        0x30 | (u8::from(second) << 3),
        0x20,
        0x68,
        0,
        0,
        0,
        0,
        0,
    ]);
    poll();
    assert!(matches!(port.events.take()[..], [Event::CableIdentity(_)]));
}

#[test]
fn cable_queries_route_modes_manufacturer_and_status_to_the_right_plug() {
    replay(|port, poll| {
        active_cable(port, poll, true);
        port.command
            .set(Some(Command::DiscoverSvids(DiscoveryTarget::Cable)));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8f, 0x14, 2, 0xa8, 0, 0xff]]);
        port.cable(&[0x8f, 0x25, 0x42, 0xa8, 0, 0xff, 0, 0, 0x34, 0x12]);
        poll();
        let [Event::Svids(page)] = port.events.take()[..] else {
            panic!()
        };
        assert!(!page.more());
        assert_eq!(page.target(), DiscoveryTarget::Cable);
        let svid = page.iter().next().unwrap();
        port.command.set(Some(Command::DiscoverModes(svid)));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8f, 0x16, 3, 0xa8, 0x34, 0x12]]);
        port.cable(&[0x8f, 0x27, 0x43, 0xa8, 0x34, 0x12, 1, 2, 3, 4]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::Modes(id, modes)]
            if id == svid && modes.vdos() == [0x04030201]));

        port.command.set(Some(Command::GetCableManufacturerInfo));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x86, 0x98, 2, 0x80, 0, 0]]);
        // A future field beyond the 26-byte MIDB still requires a chunk request.
        let mut first = vec![0x87, 0xf9, 27, 0x80, 1, 0, 4, 0, b'A', 0];
        first.resize(30, 0);
        port.cable(&first);
        poll();
        assert_eq!(port.cable_tx.take(), [[0x87, 0x9a, 0, 0x8c, 0, 0]]);
        port.cable(&[0x87, 0x9b, 27, 0x88, 0, 0]);
        poll();
        let [Event::CableManufacturerInfo(info)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!((info.vid, info.pid, info.name()), (1, 4, &b"A"[..]));

        port.command
            .set(Some(Command::GetCableStatus(CablePlug::Far)));
        poll();
        assert_eq!(port.far_tx.take(), [[0x8d, 0]]);
        port.cable(&[0x83, 1]); // wrong plug cannot synchronize SOP″
        poll();
        assert!(port.far_tx.borrow().is_empty());
        port.far(&[0x83, 1]);
        poll();
        assert_eq!(port.far_tx.take(), [[0x92, 2]]);
        port.far(&[0x82, 0x93, 2, 0x80, 90, 0xff]);
        poll();
        assert!(
            matches!(port.events.take()[..], [Event::CableStatus(CablePlug::Far, s)]
            if s.thermal_shutdown && s.internal_temp_c == Some(90))
        );
        port.command
            .set(Some(Command::GetCableStatus(CablePlug::Near)));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x92, 12]]);
        port.cable(&[0x82, 0x9d, 2, 0x80, 0, 0xfe]); // reserved flags ignored
        poll();
        assert!(
            matches!(port.events.take()[..], [Event::CableStatus(CablePlug::Near, s)]
            if !s.thermal_shutdown && s.internal_temp_c.is_none())
        );
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 14]]);
        port.cable(&[0x8c, 0x1f, 0, 0, 0x10, 0x33]);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::CableRevision(Revision::R3_3_V1_0)]
        );
        port.send(poll, Command::GetRevision, &[0x98, 6]); // SOP ID unchanged
    });
}

#[test]
fn new_discovery_cannot_authorize_an_svid_from_an_earlier_list() {
    replay(|port, poll| {
        port.contract(poll);
        let mut scan = |id: u8, svid: u8| {
            port.command.set(Some(Command::DiscoverIdentity));
            poll();
            assert_eq!(port.take_tx()[0][2..], [1, 0xa8, 0, 0xff]);
            port.feed(&[&[
                0xaf,
                0x41 | id << 1,
                0x41,
                0xa8,
                0,
                0xff,
                1,
                0,
                0,
                4,
                2,
                0,
                0,
                0,
                3,
                0,
                4,
                0,
            ]]);
            poll();
            assert!(matches!(port.events.take()[..], [Event::Identity(_)]));
            port.command
                .set(Some(Command::DiscoverSvids(DiscoveryTarget::Partner)));
            poll();
            assert_eq!(port.take_tx()[0][2..], [2, 0xa8, 0, 0xff]);
            port.feed(&[&[
                0xaf,
                0x21 | (id + 1) << 1,
                0x42,
                0xa8,
                0,
                0xff,
                0,
                0,
                svid,
                0,
            ]]);
            poll();
            let [Event::Svids(page)] = port.events.take()[..] else {
                panic!()
            };
            page.iter().next().unwrap()
        };
        let stale = scan(3, 1);
        let current = scan(5, 2);
        port.command.set(Some(Command::DiscoverModes(stale)));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        port.send(
            poll,
            Command::DiscoverModes(current),
            &[0x8f, 0x1a, 3, 0xa8, 2, 0],
        );
        // A different SVID cannot satisfy the outstanding query.
        port.feed(&[&[0xaf, 0x2f, 0x43, 0xa8, 1, 0, 1, 0, 0, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
        assert_eq!(port.take_tx(), [[0x8d, 0]]);
    });
}

#[test]
fn repeated_cable_pages_and_naks_do_not_authorize_modes() {
    replay(|port, poll| {
        active_cable(port, poll, false);
        let discover = Command::DiscoverSvids(DiscoveryTarget::Cable);
        let mut previous = None;
        for id in [2, 3] {
            port.command.set(Some(discover));
            poll();
            assert_eq!(
                port.cable_tx.take(),
                [[0x8f, 0x10 | id << 1, 2, 0xa8, 0, 0xff]]
            );
            let mut frame = vec![0x8f, 0x71 | id << 1, 0x42, 0xa8, 0, 0xff];
            for i in 1u16..=6 {
                frame.extend((2 * i).to_le_bytes());
                frame.extend((2 * i - 1).to_le_bytes());
            }
            port.cable(&frame);
            poll();
            let [Event::Svids(page)] = port.events.take()[..] else {
                panic!()
            };
            assert!(page.more());
            assert_eq!(page.objects()[0], 0xff00_a842);
            if let Some(last) = previous.replace(page) {
                assert_eq!(last, page);
            }
        }
        port.command.set(Some(discover));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8f, 0x18, 2, 0xa8, 0, 0xff]]);
        port.cable(&[0x8f, 0x19, 0x82, 0xa8, 0, 0xff]);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::DiscoveryNak(DiscoveryTarget::Cable)]
        );
        let stale = previous.unwrap().iter().next().unwrap();
        port.command.set(Some(Command::DiscoverModes(stale)));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.cable_tx.take().is_empty());
    });
}

#[test]
fn ignored_cable_chunk_only_consumes_the_plugs_message_id() {
    replay(|port, poll| {
        active_cable(port, poll, false);
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 4]]);
        port.cable(&[0x82, 0x95, 0, 0xd4, 0, 0]); // reserved chunk request, ID 2
        port.cable(&[0x8c, 0x15, 0, 0, 0x10, 0x32]); // duplicate
        port.cable(&[0x8c, 0x17, 0, 0, 0x10, 0x33]);
        port.feed(&[&[0xb8, 5]]); // SOP ID 2 is still new
        poll();
        assert_eq!(
            port.events.take(),
            [Event::CableRevision(Revision::R3_3_V1_0)]
        );
        assert_eq!(port.take_tx(), [[0x8c, 0x16, 0, 0, 0x10, 0x33]]);
    });
}

#[test]
fn late_cable_reply_cannot_be_retried_as_the_next_querys_answer() {
    replay(|port, poll| {
        active_cable(port, poll, false);
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 4]]);
        advance(40);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);

        // GoodCRC was sent to the late reply while idle. A retry with
        // that same MessageID must not complete a later SOP′ exchange.
        let late = &[0x8c, 0x15, 0, 0, 0x10, 0x32];
        port.cable(late);
        poll();
        assert!(port.events.take().is_empty());
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 6]]);
        port.cable(late);
        port.cable(&[0x8c, 0x17, 0, 0, 0x10, 0x33]);
        poll();
        assert_eq!(
            port.events.take(),
            [Event::CableRevision(Revision::R3_3_V1_0)]
        );
    });
}

#[test]
fn unexpected_reject_to_cable_query_resets_only_the_plug() {
    replay(|port, poll| {
        active_cable(port, poll, false);
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 4]]);
        port.cable(&[0x84, 5]); // Reject is not a cable response (Table 7.5).
        port.cable(&[0x83, 1]);
        poll();
        assert_eq!(port.events.take(), [Event::Interrupted]);
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        assert!(port.take_tx().is_empty());
        assert_eq!(port.hard_resets.get(), 0);
    });
}

#[test]
fn malformed_cable_revision_resets_the_plug_and_bad_accept_escalates() {
    replay(|port, poll| {
        active_cable(port, poll, false);
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x98, 4]]);
        port.cable(&[0x8c, 0x25, 0, 0, 0x10, 0x33, 0, 0, 0, 0]); // extra object
        poll();
        assert_eq!(port.events.take(), [Event::Interrupted]);
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        port.cable(&[0x83, 3]); // Accept must use ID zero
        poll();
        assert_eq!(
            port.events.take(),
            [
                Event::CableSyncFailed(CablePlug::Near, CableSyncError::InvalidResponse),
                Event::HardReset,
            ]
        );
        assert_eq!(port.hard_resets.get(), 1);
        assert!(port.take_tx().is_empty());
    });
}

#[test]
fn cable_faults_resynchronize_only_the_affected_plug_and_service_sop() {
    replay(|port, poll| {
        active_cable(port, poll, false);
        port.command
            .set(Some(Command::GetCableStatus(CablePlug::Far)));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.far_tx.borrow().is_empty());
        let status = Command::GetCableStatus(CablePlug::Near);
        port.command.set(Some(status));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x92, 4]]);
        port.cable(&[0x82, 0x95, 2, 0, 40, 0]); // unchunked cable reply is illegal
        poll();
        assert_eq!(port.events.take(), [Event::Interrupted]);
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        assert!(port.take_tx().is_empty());
        port.cable(&[0x83, 1]);
        poll();
        port.command.set(Some(status));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x92, 2]]);
        port.feed(&[&[0xa8, 9]]); // partner Get_Sink_Cap wins
        poll();
        assert_eq!(port.events.take(), [Event::Interrupted]);
        assert_eq!(port.take_tx()[0][..2], [0x84, 0x26]);
        assert!(port.cable_tx.take().is_empty());
        assert_eq!(port.hard_resets.get(), 0);
    });
}

#[test]
fn expired_vconn_handoff_cannot_enable_power_or_signal_ready() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        // Accept reached the wire on time, but the controller used up
        // tVconnSourceOn before reporting it to the engine.
        port.rx_delay_ms.set(50);
        port.feed(&[&[0xa3, 7]]);
        poll();
        assert!(port.vconn.take().is_empty());
        assert!(port.take_tx().is_empty());
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

/// §7.1.3: after a Hard Reset the source supplies VCONN, and only the source. The PHY
/// has seen to that, unless VCONN was just coming on.
#[test]
fn a_hard_reset_during_a_vconn_swap_leaves_no_vconn_on() {
    for resets in [1, 2] {
        replay(|port, poll| {
            port.contract(poll);
            port.accept_vconn.set(true);
            port.vconn_resets.set(resets);
            port.feed(&[&[0xab, 7]]);
            poll();
            assert!(port.events.take().contains(&Event::HardReset));
            let mut switched = vec![true];
            switched.extend(vec![false; resets as usize]);
            assert_eq!(port.vconn.take(), switched);
        });
    }
}

#[test]
fn incoming_vconn_requires_policy_permission_before_enabling_power() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xab, 7]]);
        poll();
        assert_eq!(port.take_tx(), [[0x84, 2]]);
        assert!(port.vconn.borrow().is_empty());
        port.accept_vconn.set(true);
        port.feed(&[&[0xab, 9]]);
        poll();
        assert_eq!(port.take_tx(), [[0x83, 4], [0x86, 6]]);
        assert_eq!(port.vconn.take(), [true]);
        assert_eq!(port.events.take(), [Event::VconnSource(true)]);

        // A late PS_RDY cannot complete the return handoff.
        port.feed(&[&[0xab, 11]]);
        poll();
        assert_eq!(port.take_tx(), [[0x83, 8]]);
        advance(151);
        port.feed(&[&[0xa6, 13]]);
        poll();
        assert_eq!(port.events.take(), [Event::HardReset]);
    });
}

#[test]
fn cable_discovery_waits_for_power_and_keeps_sop_prime_state_separate() {
    replay(|port, poll| {
        port.contract(poll);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        assert!(port.vconn.borrow().is_empty());
        port.feed(&[&[0xa3, 7]]);
        poll();
        assert_eq!(port.vconn.take(), [true]);
        assert_eq!(port.take_tx(), [[0x86, 4]]); // PS_RDY
        assert_eq!(port.events.take(), [Event::VconnSource(true)]);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        advance(49);
        poll();
        assert!(port.cable_tx.borrow().is_empty());
        advance(1);
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]); // SOP′ Soft_Reset
        port.cable(&[0x43, 1]); // cable only supports Rev 2
        poll();
        assert_eq!(port.cable_tx.take(), [[0x4f, 0x12, 1, 0x80, 0, 0xff]]);
        port.cable(&[0x43, 1]); // duplicate Accept
        port.cable(&[
            0x4f, 0x53, 0x41, 0x80, 0, 0xff, 1, 0, 0, 0x18, 2, 0, 0, 0, 3, 0, 4, 0, 5, 0, 0, 0,
        ]);
        poll();
        assert!(
            matches!(port.events.take()[..], [Event::CableIdentity(id)] if id.identity().product_vdos() == [5]
                && id.revision() == SpecRevision::Rev2 && id.epr_capable().is_none())
        );
        port.command.set(Some(Command::GetCableRevision));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.cable_tx.take().is_empty());
        // SOP remains Rev 3, ID 3. Keep supplying VCONN until the partner is ready.
        port.feed(&[&[0xab, 9]]);
        poll();
        assert_eq!(port.take_tx(), [[0x83, 6]]);
        assert!(port.vconn.borrow().is_empty());
        port.feed(&[&[0xa6, 11]]);
        poll();
        assert_eq!(port.vconn.take(), [false]);
        assert_eq!(port.events.take(), [Event::VconnSource(false)]);
        port.command.set(Some(Command::SwapVconn));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
    });
}

#[test]
fn cable_retries_neither_reset_sop_nor_postpone_epr_keep_alive() {
    replay(|port, poll| {
        enter_epr(port, poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 8]);
        port.feed(&[ACCEPT]);
        poll();
        assert_eq!(port.events.take(), [Event::VconnSource(true)]);
        assert_eq!(port.take_tx(), [[0x86, 10]]);
        advance(300);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        port.cable_no_ack.set(true);
        port.cable(&[0x83, 1]);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        assert_eq!(port.cable_tx.take(), [[0x8f, 0x12, 1, 0xa8, 0, 0xff]]);
        port.cable_no_ack.set(false);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        advance(44);
        poll();
        assert!(port.cable_tx.borrow().is_empty());
        advance(1);
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8f, 0x14, 1, 0xa8, 0, 0xff]]);
        port.cable(&[0x8f, 0x13, 0x81, 0xa8, 0, 0xff]); // NAK
        poll();
        assert_eq!(port.events.take(), [Event::IdentityNak]);
        advance(30); // 375 ms from SOP PS_RDY, not from the SOP′ NAK
        poll();
        assert_eq!(port.take_tx(), [[0x90, 0x9c, 2, 0x80, 3, 0]]);
    });
}

#[test]
fn cable_synchronization_reports_no_goodcrc_before_reset() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        port.feed(&[&[0xa3, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::VconnSource(true)]);
        port.cable_no_ack.set(true);
        advance(50);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        assert_eq!(
            port.events.take(),
            [
                Event::CableSyncFailed(CablePlug::Near, CableSyncError::NoGoodCrc),
                Event::HardReset,
            ]
        );
    });
}

/// §§7.12.1, 9.2.20.2, Table 6.2.
#[test]
fn data_role_swap_changes_every_header_until_a_hard_reset() {
    use DataRole::{Dfp, Ufp};
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapDataRole, &[0x89, 2]);
        port.feed(&[&[0xa3, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::DataRole(Dfp)]);
        assert_eq!(port.data_roles.take(), [Ufp, Dfp]);
        // A retry of the Accept was sent before the partner changed over.
        port.feed(&[&[0xa3, 7]]);
        poll();
        port.send(poll, Command::GetRevision, &[0xb8, 4]);
        port.feed(&[&[0x8c, 0x19, 0, 0, 0, 0x33]]);
        poll();
        assert!(matches!(port.events.take()[..], [Event::Revision(_)]));
        port.command.set(Some(Command::HardReset));
        poll();
        assert_eq!(port.events.take(), [Event::HardReset, Event::DataRole(Ufp)]);
        assert_eq!(port.data_roles.take(), [Ufp]);
        advance(DISCARD);
        poll();
        port.contract(poll);
    });
}

#[test]
fn partner_can_swap_data_roles_only_with_permission() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xa9, 7]]);
        poll();
        assert_eq!(port.take_tx(), [[0x84, 2]]); // Reject
        port.accept_data.set(true);
        port.feed(&[&[0xa9, 9]]);
        poll();
        assert_eq!(port.take_tx(), [[0x83, 4]]);
        assert_eq!(port.events.take(), [Event::DataRole(DataRole::Dfp)]);
        port.feed(&[&[0x89, 11]]); // and back, now from a UFP
        poll();
        assert_eq!(port.take_tx(), [[0xa3, 6]]);
        assert_eq!(port.events.take(), [Event::DataRole(DataRole::Ufp)]);
    });
}

#[test]
fn refused_data_role_swap_changes_nothing() {
    for (answer, event) in [
        (0xa4, Event::Rejected),
        (0xac, Event::Wait),
        (0xb0, Event::NotSupported),
    ] {
        replay(|port, poll| {
            port.contract(poll);
            port.send(poll, Command::SwapDataRole, &[0x89, 2]);
            port.feed(&[&[answer, 7]]);
            poll();
            assert_eq!(port.events.take(), [event]);
            advance(100); // tAMSRepeat
            port.send(poll, Command::GetRevision, &[0x98, 4]);
        });
    }
}

/// The partner has changed over already, so its answer counts even if the
/// GoodCRC to the request was lost.
#[test]
fn accept_of_a_swap_counts_without_goodcrc() {
    for error in [TxError::Discarded, TxError::NoGoodCrc] {
        replay(|port, poll| {
            port.contract(poll);
            port.tx_error.set(Some(error));
            port.send(poll, Command::SwapDataRole, &[0x89, 2]);
            port.feed(&[&[0xa3, 7]]);
            poll();
            assert_eq!(port.events.take(), [Event::DataRole(DataRole::Dfp)]);
            port.tx_error.set(Some(error));
            port.send(poll, Command::SwapVconn, &[0xab, 4]);
            port.feed(&[&[0x83, 9]]);
            poll();
            assert_eq!(port.events.take(), [Event::VconnSource(true)]);
        });
    }
}

/// Table 6.2: two ports with the same data role need Type-C Error Recovery.
#[test]
fn partner_that_did_not_change_over_is_a_role_conflict() {
    let port = Port::default();
    replay_to_exit(&port, |poll| {
        port.feed(&[CAPS, ACCEPT, PS_RDY]);
        assert!(poll().is_pending());
        port.command.set(Some(Command::SwapDataRole));
        assert!(poll().is_pending());
        port.feed(&[&[0xa3, 7], &[0xa8, 9]]);
        assert!(matches!(
            poll(),
            Poll::Ready(Err(pd_sink::Error::DataRoleConflict))
        ));
    });
}

/// §9.2.26.2.3: as DFP, a faulty plug costs a Cable Reset, not the contract.
#[test]
fn dfp_resets_a_faulty_plug_without_a_hard_reset() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapDataRole, &[0x89, 2]);
        port.feed(&[&[0xa3, 7]]);
        poll();
        port.send(poll, Command::SwapVconn, &[0xab, 4]);
        port.feed(&[&[0x83, 9]]);
        poll();
        port.take_tx();
        port.events.take();
        port.cable_no_ack.set(true);
        advance(50);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(
            port.events.take(),
            [
                Event::CableSyncFailed(CablePlug::Near, CableSyncError::NoGoodCrc),
                Event::Interrupted,
            ]
        );
        assert_eq!(port.cable_resets.get(), 1);
        assert_eq!(port.hard_resets.get(), 0);
    });
}

/// VCONN source, and the plug has just been asked who it is.
fn asked_cable(port: &Port, poll: &mut dyn FnMut()) {
    port.contract(poll);
    port.send(poll, Command::SwapVconn, &[0x8b, 2]);
    port.feed(&[&[0xa3, 7]]);
    poll();
    advance(50);
    port.command.set(Some(Command::DiscoverCable));
    poll();
    port.cable(&[0x83, 1]);
    poll();
    assert_eq!(
        port.cable_tx.take(),
        [vec![0x8d, 0], vec![0x8f, 0x12, 1, 0xa8, 0, 0xff]]
    );
    port.take_tx();
    port.events.take();
}

#[test]
fn unidentified_cable_is_not_asked_for_more() {
    replay(|port, poll| {
        asked_cable(port, poll);
        port.cable(&[0x8f, 0x13, 0x81, 0xa8, 0, 0xff]); // NAK
        poll();
        assert_eq!(port.events.take(), [Event::IdentityNak]);
        port.command.set(Some(Command::GetCableManufacturerInfo));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.cable_tx.borrow().is_empty());
    });
}

/// §6.1.3.2: a plug keeps the revision of its first answer.
#[test]
fn plug_cannot_change_its_revision() {
    for header in [0x4f, 0xcf] {
        replay(|port, poll| {
            asked_cable(port, poll);
            // Revision 2.0, then the reserved value.
            port.cable(&[header, 0x13, 0x81, 0xa8, 0, 0xff]);
            poll();
            assert!(!port.events.take().contains(&Event::IdentityNak));
            assert_eq!(port.cable_tx.take(), [[0x8d, 0]], "{header:#x}");
            port.cable(&[header & 0xf0 | 3, 1]); // Accept
            poll();
            assert_eq!(
                port.events.take().first(),
                Some(&Event::CableSyncFailed(
                    CablePlug::Near,
                    CableSyncError::InvalidResponse
                )),
                "{header:#x}"
            );
        });
    }
}

#[test]
fn late_cable_accept_cannot_authorize_discovery() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        port.feed(&[&[0xa3, 7]]);
        poll();
        port.events.take();
        advance(50);
        port.tx_delay_ms.set(10);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        advance(30);
        port.cable(&[0x83, 1]);
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        assert_eq!(
            port.events.take(),
            [
                Event::CableSyncFailed(CablePlug::Near, CableSyncError::NoAccept),
                Event::HardReset,
            ]
        );
    });
}

#[test]
fn missing_cable_reset_accept_requires_hard_reset_and_drops_ownership() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        port.feed(&[&[0xa3, 7]]);
        poll();
        assert_eq!(port.events.take(), [Event::VconnSource(true)]);
        advance(50);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        advance(40);
        poll();
        assert_eq!(
            port.events.take(),
            [
                Event::CableSyncFailed(CablePlug::Near, CableSyncError::NoAccept),
                Event::HardReset,
            ]
        );
        advance(DISCARD);
        poll();
        port.contract(poll);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.cable_tx.take().is_empty());
    });
}

#[test]
fn revision_two_ignores_ping_rejects_unsupported_omits_apdos_and_uses_legacy_timeout() {
    replay(|port, poll| {
        // PD 2.0 §10.2.3: optional 12 V rail; no Rev 3 variable voltage ratio.
        let mut caps = vec![0x61, 0x31, 0x2c, 0x91, 1, 0];
        caps.extend(SourceFixed::new(Mv(12_000), Ma(1_500)).0.to_le_bytes());
        caps.extend(
            Variable::new(Mv(5_000), Mv(12_000), Ma(1_000))
                .0
                .to_le_bytes(),
        );
        port.feed(&[&caps]);
        poll();
        let source = port.source.get().unwrap();
        let pos = |i| ObjectPosition::from_index(i).unwrap();
        assert!(
            source
                .request(pos(1), Demand::Fixed(Ma(1_500)), false)
                .is_some()
        );
        let variable = source
            .request(pos(2), Demand::Variable(Ma(1_000)), false)
            .unwrap();
        assert_eq!(variable.voltage(), None);
        port.feed(&[&[0x63, 3], &[0x66, 5]]);
        poll();
        port.events.take();
        // PD 2.0 standby limits power, not current, in both directions.
        for (index, mv) in [(1, 12_000), (0, 5_000)] {
            let request = source
                .request_up_to(pos(index), Mv(mv), Ma(1_000), false)
                .unwrap();
            port.command.set(Some(Command::Request(request)));
            poll();
            port.feed(&[&[0x63, 7], &[0x66, 9]]);
            poll();
            assert_eq!(
                port.events.take(),
                [
                    Event::Transition {
                        request,
                        standby: Some(Standby::Power(Mw(2_500)))
                    },
                    Event::Contract(request),
                ]
            );
        }
    });
    replay(|port, poll| {
        port.blocked.set(true); // no SinkTxOK in PD 2.0
        port.deny_start.set(true);
        port.feed(&[
            &[0x61, 0x11, 0x2c, 0x91, 1, 0],
            &[0x63, 3],
            &[0x65, 5],
            &[0x66, 7],
        ]);
        poll();
        assert_eq!(port.take_tx(), [[0x42, 0x10, 0xc8, 0x20, 3, 0x11]]);
        assert!(matches!(
            port.events.take().last(),
            Some(Event::Contract(_))
        ));
        for command in [
            Command::DiscoverIdentity,
            Command::GetStatus,
            Command::GetSinkCapabilitiesExtended,
            Command::GetEprOffer,
            Command::GetRevision,
            Command::SwapVconn,
        ] {
            port.command.set(Some(command));
            poll();
            assert_eq!(port.events.take(), [Event::InvalidCommand]);
        }
        port.feed(&[&[0x68, 9], &[0x6a, 11], &[0x6f, 0x1d, 0, 0, 1, 0]]);
        poll();
        assert_eq!(
            port.take_tx(),
            [vec![0x44, 0x12, 0xc8, 0x90, 1, 0], vec![0x44, 4]]
        );
        // A stray extended message must not provoke a Rev 2 chunk request.
        let mut chunk = vec![0xa1, 0xff, 27, 0x80];
        chunk.resize(30, 0);
        port.feed(&[&chunk]);
        poll();
        assert_eq!(port.take_tx(), [[0x44, 6]]);
        port.send(poll, Command::GetSinkCapabilities, &[0x48, 8]);
        advance(26);
        poll();
        assert!(port.events.borrow().is_empty());
        advance(1);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
    });
}

/// Get_Sink_Cap_Extended with source MessageID 3, then the Sink Modes byte
/// of the reply (Table 6.70, byte 17, after both headers).
fn sink_modes(port: &Port, poll: &mut dyn FnMut()) -> u8 {
    port.feed(&[&[0xb6, 0x07]]);
    poll();
    let [reply] = &port.take_tx()[..] else {
        panic!("expected one reply")
    };
    assert_eq!(reply[2..4], [24, 0x80]);
    reply[4 + 17]
}

#[test]
fn sink_modes_claim_every_advertised_apdo_and_keep_the_local_flags() {
    let fixed = SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000)));
    let pps = SinkPdo::Pps(Pps::new(Mv(5_000), Mv(11_000), Ma(2_000)));
    let avs = SinkPdo::EprAvs(EprAvs::new(Mv(15_000), Mv(28_000), Mw(28_000)));
    let vbus = modes::VBUS_POWERED;
    for (spr, epr, local, expected) in [
        (&[fixed][..], &[][..], vbus, vbus),
        (&[fixed, pps], &[], vbus, vbus | modes::PPS_CHARGING),
        (&[fixed], &[avs], 0, modes::AVS),
        (&[fixed, pps], &[avs], 0, modes::PPS_CHARGING | modes::AVS),
        (&[fixed], &[], modes::AVS, modes::AVS), // SPR AVS has no sink PDO
    ] {
        let config = Config {
            spr,
            epr,
            extended: SinkCapsExtended {
                sink_modes: local,
                spr_pdp_w: [1, 10, 22],
                epr_pdp_w: if epr.is_empty() { [0; 3] } else { [1, 28, 28] },
                ..Default::default()
            },
            no_usb_suspend: true,
        };
        replay_with(config, |port, poll| {
            port.contract(poll);
            assert_eq!(sink_modes(port, poll), expected);
        });
    }
}

#[test]
fn pps_deferred_until_sink_modes_are_known_reaches_policy() {
    replay(|port, poll| {
        // §3.2.5.2: the first offer omits PPS, the next follows the reply.
        port.contract(poll);
        assert_ne!(sink_modes(port, poll) & modes::PPS_CHARGING, 0);
        let mut caps = PPS_CAPS.to_vec();
        caps[1] = 0x29; // MessageID 4
        port.feed(&[&caps, &[0xa3, 0x0b], &[0xa6, 0x0d]]);
        poll();
        assert!(matches!(
            port.events.take().last(),
            Some(Event::Contract(r)) if matches!(r.pdo(), SourcePdo::Pps(_))
        ));
    });
}

/// A control message from the source in PD 3.x.
fn control(kind: u8, id: u8) -> [u8; 2] {
    [0xa0 | kind, 1 | id << 1]
}

const REJECT: u8 = 4;
const PR_SWAP: u8 = 10;
const VCONN_SWAP: u8 = 11;
const WAIT: u8 = 12;
const NOT_SUPPORTED: u8 = 16;

fn first_fixed(port: &Port, ma: u32) -> Command {
    let source = port.source.get().unwrap();
    let pos = ObjectPosition::from_index(0).unwrap();
    Command::Request(source.request(pos, Demand::Fixed(Ma(ma)), false).unwrap())
}

/// The policy may still hold a request from another offer. It never reaches
/// the source: fall back to 5 V with Capability Mismatch.
#[test]
fn a_request_from_another_offer_is_replaced_by_the_fallback() {
    let nine_volts = SourceFixed::new(Mv(9_000), Ma(2_000)).0;
    let other = offers(&[0x0001_912c, nine_volts]);
    let pos = ObjectPosition::from_index(1).unwrap();
    let request = other.request(pos, Demand::Fixed(Ma(2_000)), false).unwrap();
    for before in [false, true] {
        replay(|port, poll| {
            let mut id = 0;
            if before {
                port.contract(poll);
                id = 3;
            }
            port.stubborn.set(Some(request));
            port.feed(&[&[0xa1, 0x11 | id << 1, 0x2c, 0x91, 0x81, 0]]);
            poll();
            let tx = port.take_tx();
            let rdo = u32::from_le_bytes(tx[0][2..].try_into().unwrap());
            assert_eq!(rdo >> 28, 1, "object position");
            assert_eq!(rdo >> 26 & 1, 1, "Capability Mismatch");
        });
    }
}

/// A new contract or offer ends the history of rejected Requests. A Wait is
/// not a rejection.
#[test]
fn only_a_rejection_blocks_a_request_and_only_until_the_next_contract() {
    let ask = |port: &Port, poll: &mut dyn FnMut(), ma| {
        advance(100);
        poll();
        port.command.set(Some(first_fixed(port, ma)));
        poll();
        port.take_tx().len()
    };
    // Rejected, then another setting accepted.
    replay(|port, poll| {
        port.contract(poll);
        assert_eq!(ask(port, poll, 1_000), 1);
        port.feed(&[&control(REJECT, 3)]);
        poll();
        assert_eq!(ask(port, poll, 1_000), 0);
        assert_eq!(ask(port, poll, 1_500), 1);
        port.feed(&[&[0xa3, 9], &[0xa6, 11]]);
        poll();
        assert_eq!(ask(port, poll, 1_000), 1);
    });
    // Rejected, then a new offer whose Request has to wait.
    replay(|port, poll| {
        port.contract(poll);
        port.manual_retry.set(true);
        assert_eq!(ask(port, poll, 1_000), 1);
        port.feed(&[
            &control(REJECT, 3),
            &[0xa1, 0x19, 0x2c, 0x91, 0x81, 0],
            &control(WAIT, 5),
        ]);
        poll();
        port.take_tx();
        assert_eq!(ask(port, poll, 1_000), 1);
    });
    // Two different Waits do not require a new offer.
    replay(|port, poll| {
        port.contract(poll);
        port.manual_retry.set(true);
        for (ma, id) in [(1_000, 3), (1_500, 4), (1_000, 5)] {
            assert_eq!(ask(port, poll, ma), 1);
            port.feed(&[&control(WAIT, id)]);
            poll();
        }
    });
}

/// §7.12.2: a power role swap cannot start in EPR Mode. In SPR this sink does
/// not know the message.
/// Table 7.4: only a port that can be a source describes itself as one.
#[test]
fn a_sink_has_no_source_information() {
    replay(|port, poll| {
        port.contract(poll);
        for (kind, id) in [(17, 3), (23, 4)] {
            port.feed(&[&control(kind, id)]);
            poll();
            assert_eq!(port.take_tx()[0][0] & 0x1f, 16, "Not_Supported to {kind}");
        }
    });
}

#[test]
fn power_role_swap_is_declined_according_to_the_mode() {
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&control(PR_SWAP, 3)]);
        poll();
        assert_eq!(port.take_tx(), [[0x90, 2]]); // Not_Supported
        assert!(port.events.take().is_empty());
    });
    replay(|port, poll| {
        enter_epr(port, poll);
        port.feed(&[&control(PR_SWAP, 1)]);
        poll();
        assert_eq!(port.take_tx(), [[0x84, 8]]); // Reject
        assert!(port.events.take().is_empty());
    });
}

/// §7.30.7.1: the source may end EPR Mode once an SPR supply is in use.
#[test]
fn the_source_can_end_epr_mode() {
    let exit = |id: u8| [0xaa, 0x11 | id << 1, 0, 0, 0, 5];
    replay(|port, poll| {
        enter_epr(port, poll);
        port.command.set(Some(first_fixed(port, 1_000)));
        poll();
        port.feed(&[&control(3, 1), &control(6, 2)]);
        poll();
        assert!(matches!(
            port.events.take().last(),
            Some(Event::Contract(_))
        ));
        port.take_tx();
        port.feed(&[&exit(3), &[0xa1, 0x19, 0x2c, 0x91, 0x81, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::ExitedEpr]);
        assert_eq!(port.take_tx()[0][0], 0x82, "a Request, not an EPR_Request");
    });
    // In SPR Mode there is nothing to leave.
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&exit(3)]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]);
    });
}

/// §7.30.6: only EPR_KeepAlive_Ack answers a keep-alive.
#[test]
fn another_message_is_no_answer_to_a_keep_alive() {
    let extended_control = |kind| [0xb0, 0x93, 2, 0x80, kind, 0];
    let wrong: [&[u8]; 3] = [
        &extended_control(1), // EPR_Get_Source_Cap
        &extended_control(3), // EPR_KeepAlive
        &control(NOT_SUPPORTED, 1),
    ];
    for frame in wrong {
        replay(|port, poll| {
            enter_epr(port, poll);
            advance(375);
            poll();
            assert_eq!(port.take_tx(), [[0x90, 0x98, 2, 0x80, 3, 0]]);
            port.feed(&[frame]);
            poll();
            assert_eq!(port.events.take(), [Event::SoftReset], "{frame:x?}");
        });
    }
    replay(|port, poll| {
        enter_epr(port, poll);
        advance(375);
        poll();
        port.take_tx();
        port.feed(&[&extended_control(4)]);
        poll();
        assert!(port.events.take().is_empty());
        assert!(port.take_tx().is_empty());
    });
}

#[test]
fn every_refusal_of_a_vconn_swap_is_reported() {
    for (kind, event) in [(REJECT, Event::Rejected), (WAIT, Event::Wait)] {
        replay(|port, poll| {
            port.contract(poll);
            port.send(poll, Command::SwapVconn, &[0x8b, 2]);
            port.feed(&[&control(kind, 3)]);
            poll();
            assert_eq!(port.events.take(), [event]);
            assert!(port.vconn.take().is_empty());
        });
    }
}

/// §7.13: a source that does not know VCONN_Swap leaves VCONN to the sink. The
/// sink is the VCONN Source then in every respect.
#[test]
fn a_source_without_vconn_swap_leaves_vconn_to_the_sink() {
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::SwapVconn, &[0x8b, 2]);
        port.feed(&[&control(NOT_SUPPORTED, 3)]);
        poll();
        assert_eq!(port.events.take(), [Event::VconnSource(true)]);
        assert_eq!(port.vconn.take(), [true]);
        advance(50);
        port.command.set(Some(Command::DiscoverCable));
        poll();
        assert_eq!(port.cable_tx.take(), [[0x8d, 0]]);
        // A source of VCONN hands it over without asking anybody.
        port.feed(&[&control(VCONN_SWAP, 4)]);
        poll();
        assert_eq!(port.take_tx(), [[0x83, 4]]);
        port.feed(&[&[0xa6, 0x0b]]);
        poll();
        assert_eq!(port.vconn.take(), [false]);
    });
}

/// §9.2.5.2.1: PS_RDY without GoodCRC leads to Soft_Reset. VBUS stays, and the
/// sink keeps VCONN, which the source may have switched off already.
#[test]
fn a_lost_ps_rdy_after_a_vconn_swap_is_a_soft_reset() {
    for error in [TxError::NoGoodCrc, TxError::Discarded] {
        replay(|port, poll| {
            port.contract(poll);
            port.send(poll, Command::SwapVconn, &[0x8b, 2]);
            port.feed(&[&[0xa3, 7]]);
            port.tx_error.set(Some(error));
            poll();
            if error == TxError::Discarded {
                port.feed(&[&[0xa8, 9]]); // Get_Sink_Cap came first
                poll();
            }
            assert_eq!(port.vconn.take(), [true]);
            let events = port.events.take();
            assert_eq!(events, [Event::VconnSource(true), Event::SoftReset]);
            assert_eq!(port.hard_resets.get(), 0);
            assert_eq!(port.take_tx().last().unwrap()[0], 0x8d);
        });
    }
}

/// The swap needs PD 3.x here, whatever the policy would allow.
#[test]
fn incoming_vconn_swap_is_rejected_in_revision_two() {
    replay(|port, poll| {
        port.accept_vconn.set(true);
        port.feed(&[
            &[0x61, 0x11, 0x2c, 0x91, 1, 0],
            &[0x63, 3],
            &[0x66, 5],
            &[0x60 | VCONN_SWAP, 7],
        ]);
        poll();
        assert_eq!(port.take_tx()[1], [0x44, 2]);
        assert!(port.vconn.take().is_empty());
    });
}

/// In SPR Mode an EPR offer is only information, and too late as such. In EPR
/// Mode it is an offer that needs an answer.
#[test]
fn late_epr_offer_matters_only_in_epr_mode() {
    let chunk0 = |id: u8| {
        let mut chunk = vec![0xb1, 0xf1 | id << 1, 36, 0x80];
        chunk.extend_from_slice(&CAPS[2..]);
        chunk.resize(30, 0);
        chunk
    };
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::GetEprOffer, &[0x90, 0x92, 2, 0x80, 1, 0]);
        advance(41); // no poll between expiry and the late reply
        port.feed(&[&chunk0(3)]);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        assert!(port.take_tx().is_empty());
    });
    replay(|port, poll| {
        enter_epr(port, poll);
        port.send(poll, Command::GetRevision, &[0x98, 8]);
        advance(41);
        port.feed(&[&chunk0(1)]);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);
        assert_eq!(port.take_tx()[0][..2], [0x91, 0x9a], "a Chunk Request");
    });
}

/// Nothing from before a Hard Reset delays or enters the new session.
#[test]
fn hard_reset_drops_waiting_commands_and_holdoffs() {
    replay(|port, poll| {
        port.contract(poll);
        port.manual_retry.set(true);
        port.command.set(Some(first_fixed(port, 1_000)));
        poll();
        port.take_tx();
        port.feed(&[&control(WAIT, 3)]); // no new AMS for 100 ms
        poll();
        port.command.set(Some(Command::GetRevision));
        poll();
        port.command.set(Some(Command::HardReset));
        poll();
        assert_eq!(port.events.take(), [Event::Wait, Event::HardReset]);
        advance(DISCARD);
        poll();
        port.contract(poll);
        poll();
        assert!(port.take_tx().is_empty(), "Get_Revision is forgotten");
        port.send(poll, Command::GetStatus, &[0x92, 2]);
    });
}
