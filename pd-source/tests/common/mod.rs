//! A scripted sink and cable against the real source engine on a virtual
//! clock. Everything the engine does lands in one time-stamped log, so a test
//! can check order and deadlines across the wire, Rp, VCONN and VBUS.
#![allow(dead_code)] // each test binary uses a different part

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::convert::Infallible;
use std::future::poll_fn;
use std::pin::Pin;
use std::sync::{Mutex, MutexGuard};
use std::task::{Context, Poll, Waker};

use critical_section as _;
use embassy_time::{Duration, Instant, MockDriver, Timer};
use pd_message::country::CountryInfo;
use pd_message::enter_usb::EnterUsb;
use pd_message::pdo::{SourceFixed, SourcePdo};
use pd_message::status::{BatteryRef, BatterySnapshot, LocalSourceCaps, PpsStatus, Status};
use pd_message::units::{Milliamps as Ma, Millivolts as Mv, Milliwatts as Mw};
use pd_message::vdm::{PortIdentity, SvidModes};
use pd_phy::{Phy, Received, Roles, Rp, RxError, Sop, SourcePhy, TxError, TxMode};
use pd_source::{
    AltMode, CableConnection, Command, Config, DataRole, Decision, Error, Event, ModeDecision,
    ModeTarget, Offer, PayloadAnswer, PayloadKind, Policy, Request, Supply, UsbDecision, run,
};

// The mock driver is global. Serialize sessions, not operations within one.
static CLOCK: Mutex<()> = Mutex::new(());

/// One externally visible action of the engine.
#[derive(Debug, Clone, PartialEq)]
pub enum Op {
    /// A frame that was put on the wire, acknowledged or not.
    Tx(Sop, Vec<u8>),
    HardReset,
    CableReset,
    Rp(Rp),
    Vconn(bool),
    /// Logged when the supply call starts.
    VbusOn,
    VbusOff,
    Move(Request),
    /// Logged when the supply call has finished.
    Settled,
    BistCarrier,
    Event(Event),
}

pub struct Port {
    rx: RefCell<VecDeque<(Sop, Option<Vec<u8>>)>>,
    log: RefCell<Vec<(u64, Op)>>,
    /// The next MessageID of the scripted sink and near cable plug.
    pub sink_id: Cell<u8>,
    pub plug_id: Cell<u8>,
    /// Specification Revision bits of the scripted sink: 0b01 or 0b10.
    pub revision: Cell<u8>,
    /// No GoodCRC on SOP or on SOP′/SOP″.
    pub sink_absent: Cell<bool>,
    pub plug_absent: Cell<bool>,
    /// How long the application takes to say what it offers.
    pub offer_ms: Cell<u64>,
    /// Fail the next SOP transmission once, e.g. with `TxError::Discarded`.
    pub tx_error: Cell<Option<TxError<()>>>,
    /// Report the next frame as acknowledged this long ago, once.
    pub rx_age_ms: Cell<u64>,
    /// Fail the first frame of each SOP type and message type once.
    pub fail: RefCell<Vec<(Sop, u8, TxError<()>)>>,
    /// Time a VCONN switch takes.
    pub vconn_ms: Cell<u64>,
    /// Header revision bits of the plug.
    pub plug_revision: Cell<u8>,
    /// Fail the next VCONN switch once.
    pub vconn_error: Cell<Option<TxError<()>>>,
    pub unchunked: Cell<bool>,
    /// The scripted sink is the DFP after a DR_Swap.
    pub sink_dfp: Cell<bool>,
    pub accept_data: Cell<bool>,
    pub data_role: Cell<DataRole>,
    /// How long each supply operation takes.
    pub vbus_on_ms: Cell<u64>,
    pub vbus_off_ms: Cell<u64>,
    pub move_ms: Cell<u64>,
    pub offer: Cell<Offer>,
    pub decision: Cell<Decision>,
    pub epr_ready: Cell<bool>,
    pub identity: Cell<Option<PortIdentity>>,
    pub modes: Vec<SvidModes<'static>>,
    pub data_reset: Cell<bool>,
    pub usb_decision: Cell<UsbDecision>,
    pub usb_request: Cell<Option<EnterUsb>>,
    pub mode_decision: Cell<ModeDecision>,
    /// How long the application takes to isolate the pins of a mode.
    pub pins_ms: Cell<u64>,
    pub status: Cell<Option<Status>>,
    pub pps_status: Cell<PpsStatus>,
    pub battery: Cell<BatterySnapshot>,
    pub countries: Vec<CountryInfo>,
    /// What the application wants to send, for every target and kind.
    pub payload: Cell<&'static [u8]>,
    pub payload_answer: Cell<PayloadAnswer>,
    pub payloads: RefCell<Vec<(ModeTarget, PayloadKind, Vec<u8>)>>,
    command: Cell<Option<Command>>,
}

impl Default for Port {
    /// 15 W: fixed 5 V at 3 A only.
    fn default() -> Self {
        let five = SourcePdo::Fixed(SourceFixed::new(Mv(5_000), Ma(3_000)));
        Self {
            rx: RefCell::default(),
            log: RefCell::default(),
            sink_id: Cell::new(0),
            plug_id: Cell::new(0),
            revision: Cell::new(0b10),
            sink_absent: Cell::new(false),
            plug_absent: Cell::new(false),
            offer_ms: Cell::new(0),
            tx_error: Cell::new(None),
            rx_age_ms: Cell::new(0),
            fail: RefCell::default(),
            vconn_ms: Cell::new(0),
            plug_revision: Cell::new(0b10),
            vconn_error: Cell::new(None),
            unchunked: Cell::new(false),
            sink_dfp: Cell::new(false),
            accept_data: Cell::new(false),
            data_role: Cell::new(DataRole::Dfp),
            vbus_on_ms: Cell::new(5),
            vbus_off_ms: Cell::new(50),
            move_ms: Cell::new(10),
            offer: Cell::new(Offer::new(&[five], &[]).unwrap()),
            decision: Cell::new(Decision::Accept),
            epr_ready: Cell::new(true),
            identity: Cell::new(None),
            modes: Vec::new(),
            data_reset: Cell::new(false),
            usb_decision: Cell::new(UsbDecision::NotSupported),
            usb_request: Cell::new(None),
            mode_decision: Cell::new(ModeDecision::Nak),
            pins_ms: Cell::new(0),
            status: Cell::new(None),
            pps_status: Cell::new(PpsStatus::UNSUPPORTED),
            battery: Cell::new(BatterySnapshot::EMPTY),
            countries: Vec::new(),
            payload: Cell::new(&[]),
            payload_answer: Cell::new(PayloadAnswer::NotSupported),
            payloads: RefCell::default(),
            command: Cell::new(None),
        }
    }
}

/// A 15 W Guaranteed Capability Port on a cable without electronics.
pub fn config() -> Config {
    Config {
        maximum_pdp: Mw(15_000),
        guaranteed_pdp: Mw(15_000),
        dynamic_power: false,
        epr: false,
        cable: CableConnection::Unmarked,
        usb_communications: false,
        dual_role_data: false,
        dual_role_power: false,
        usb_suspend: false,
        extended: LocalSourceCaps::default(),
    }
}

fn now() -> u64 {
    Instant::now().as_millis()
}

impl Port {
    fn log(&self, op: Op) {
        self.log.borrow_mut().push((now(), op));
    }

    /// Queue raw bytes, header included. For malformed or replayed frames.
    pub fn raw(&self, sop: Sop, frame: &[u8]) {
        self.rx.borrow_mut().push_back((sop, Some(frame.to_vec())));
    }

    /// Queue Hard Reset Signaling and restart the scripted MessageIDs.
    pub fn hard_reset(&self) {
        self.reset_ids();
        self.rx.borrow_mut().push_back((Sop::Sop, None));
    }

    pub fn reset_ids(&self) {
        self.sink_id.set(0);
        self.plug_id.set(0);
    }

    /// Control message (type bits, Table 6.4) from the sink.
    pub fn control(&self, kind: u8) {
        self.data(kind, &[]);
    }

    /// Data message (type bits, Table 6.5) from the sink. With no objects this
    /// is a control message.
    pub fn data(&self, kind: u8, objects: &[u32]) {
        let id = self.sink_id.replace((self.sink_id.get() + 1) % 8);
        let mut frame = header(kind, self.revision.get(), id, objects.len(), false);
        frame[0] |= u8::from(self.sink_dfp.get()) << 5;
        frame.extend(objects.iter().flat_map(|o| o.to_le_bytes()));
        self.raw(Sop::Sop, &frame);
    }

    /// Chunk `number` of an extended message (Table 6.48) from the sink, with
    /// the data that belongs to this chunk and the size of the whole block.
    pub fn chunk(&self, kind: u8, number: u8, size: usize, data: &[u8]) {
        self.extended(kind, 0x8000 | u16::from(number) << 11 | size as u16, data);
    }

    /// Request for chunk `number` of a block the source is sending.
    pub fn chunk_request(&self, kind: u8, number: u8) {
        self.extended(kind, 0x8400 | u16::from(number) << 11, &[]);
    }

    fn extended(&self, kind: u8, extended_header: u16, data: &[u8]) {
        let id = self.sink_id.replace((self.sink_id.get() + 1) % 8);
        let mut body = extended_header.to_le_bytes().to_vec();
        body.extend(data);
        body.resize(body.len().next_multiple_of(4), 0);
        let mut frame = header(kind, self.revision.get(), id, body.len() / 4, true);
        frame[0] |= u8::from(self.sink_dfp.get()) << 5;
        frame.extend(body);
        self.raw(Sop::Sop, &frame);
    }

    /// The plug does not send its last message after all.
    pub fn unplug_last(&self) {
        let last = self.rx.borrow_mut().pop_back();
        assert!(last.is_some_and(|(sop, _)| sop == Sop::SopPrime));
        self.plug_id.set(0);
    }

    /// Data or control message from the near cable plug on SOP′.
    pub fn plug(&self, kind: u8, objects: &[u32]) {
        let id = self.plug_id.replace((self.plug_id.get() + 1) % 8);
        let mut frame = header(kind, self.plug_revision.get(), id, objects.len(), false);
        frame[1] |= 1; // Cable Plug bit (Table 6.2, B8)
        frame.extend(objects.iter().flat_map(|o| o.to_le_bytes()));
        self.raw(Sop::SopPrime, &frame);
    }

    pub fn command(&self, command: Command) {
        assert!(self.command.replace(Some(command)).is_none());
    }

    /// Everything since the last call, with timestamps in ms.
    pub fn take_log(&self) -> Vec<(u64, Op)> {
        self.log.take()
    }

    /// The SOP frames since the last call. Drops the rest of the log.
    pub fn take_tx(&self) -> Vec<Vec<u8>> {
        self.take_log()
            .into_iter()
            .filter_map(|(_, op)| match op {
                Op::Tx(Sop::Sop, frame) => Some(frame),
                _ => None,
            })
            .collect()
    }

    /// The policy events since the last call. Drops the rest of the log.
    pub fn take_events(&self) -> Vec<Event> {
        self.take_log()
            .into_iter()
            .filter_map(|(_, op)| match op {
                Op::Event(event) => Some(event),
                _ => None,
            })
            .collect()
    }
}

/// A sink/UFP header: both role bits are zero (Table 6.2).
pub fn header(kind: u8, revision: u8, id: u8, objects: usize, extended: bool) -> Vec<u8> {
    vec![
        kind | revision << 6,
        id << 1 | (objects as u8) << 4 | u8::from(extended) << 7,
    ]
}

/// A source/DFP header as the engine must send it: B8 and B5 are one.
pub fn source_header(kind: u8, revision: u8, id: u8, objects: usize, extended: bool) -> Vec<u8> {
    let mut bytes = header(kind, revision, id, objects, extended);
    bytes[0] |= 1 << 5;
    bytes[1] |= 1;
    bytes
}

/// A whole source frame with data objects.
pub fn source_frame(kind: u8, revision: u8, id: u8, objects: &[u32]) -> Vec<u8> {
    let mut frame = source_header(kind, revision, id, objects.len(), false);
    frame.extend(objects.iter().flat_map(|o| o.to_le_bytes()));
    frame
}

impl Phy for &Port {
    type Error = ();
    const DATA_ROLE_SWAP: bool = true;

    async fn set_roles(&mut self, roles: Roles) -> Result<(), ()> {
        self.data_role.set(roles.data);
        Ok(())
    }

    const VCONN_SWAP: bool = true;
    const SOP_DOUBLE_PRIME: bool = true;

    fn supports_unchunked(&self) -> bool {
        self.unchunked.get()
    }

    async fn transmit_cable_reset(&mut self) -> Result<(), TxError<()>> {
        self.log(Op::CableReset);
        self.plug_id.set(0);
        Ok(())
    }

    async fn set_vconn(&mut self, enabled: bool) -> Result<(), TxError<()>> {
        if let Some(error) = self.vconn_error.take() {
            return Err(error);
        }
        self.log(Op::Vconn(enabled));
        for _ in 0..self.vconn_ms.get() {
            Timer::after(Duration::from_millis(1)).await;
            // The driver has to return at once.
            let mut rx = self.rx.borrow_mut();
            if let Some(reset) = rx.iter().position(|(_, frame)| frame.is_none()) {
                rx.drain(..=reset);
                return Err(TxError::HardReset);
            }
        }
        Ok(())
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<Received, RxError<()>> {
        let (sop, frame) = poll_fn(|_| {
            self.rx
                .borrow_mut()
                .pop_front()
                .map_or(Poll::Pending, Poll::Ready)
        })
        .await;
        let frame = frame.ok_or(RxError::HardReset)?;
        buf[..frame.len()].copy_from_slice(&frame);
        Ok(Received {
            acknowledged_at: Instant::now() - Duration::from_millis(self.rx_age_ms.take()),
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
        assert_eq!(mode, TxMode::Normal, "StartAms is for sinks");
        self.log(Op::Tx(sop, frame.to_vec()));
        let kind = frame[0] & 0x1f;
        let mut fail = self.fail.borrow_mut();
        if let Some(i) = fail.iter().position(|f| (f.0, f.1) == (sop, kind)) {
            return Err(fail.remove(i).2);
        }
        drop(fail);
        let absent = match sop {
            Sop::Sop => {
                if let Some(error) = self.tx_error.take() {
                    return Err(error);
                }
                &self.sink_absent
            }
            _ => &self.plug_absent,
        };
        if absent.get() {
            return Err(TxError::NoGoodCrc);
        }
        Ok(Instant::now())
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), TxError<()>> {
        self.log(Op::HardReset);
        self.rx.borrow_mut().clear();
        self.reset_ids();
        Ok(())
    }

    async fn transmit_bist_carrier(&mut self) -> Result<(), TxError<()>> {
        self.log(Op::BistCarrier);
        Timer::after(Duration::from_millis(45)).await;
        Ok(())
    }
}

impl SourcePhy for &Port {
    async fn set_rp(&mut self, rp: Rp) -> Result<(), ()> {
        self.log(Op::Rp(rp));
        Ok(())
    }
}

impl Supply for &Port {
    type Error = ();

    async fn vbus_on(&mut self) -> Result<(), ()> {
        self.log(Op::VbusOn);
        Timer::after(Duration::from_millis(self.vbus_on_ms.get())).await;
        self.log(Op::Settled);
        Ok(())
    }

    async fn vbus_off(&mut self) -> Result<(), ()> {
        self.log(Op::VbusOff);
        Timer::after(Duration::from_millis(self.vbus_off_ms.get())).await;
        self.log(Op::Settled);
        Ok(())
    }

    async fn transition(&mut self, request: &Request) -> Result<(), ()> {
        self.log(Op::Move(*request));
        Timer::after(Duration::from_millis(self.move_ms.get())).await;
        self.log(Op::Settled);
        Ok(())
    }
}

impl Policy for &Port {
    fn offer(&mut self) -> Offer {
        MockDriver::get().advance(Duration::from_millis(self.offer_ms.get()));
        self.offer.get()
    }

    fn evaluate(&mut self, _request: &Request) -> Decision {
        self.decision.get()
    }

    fn event(&mut self, event: Event) {
        self.log(Op::Event(event));
    }

    fn accept_data_role_swap(&mut self, _role: DataRole) -> bool {
        self.accept_data.get()
    }

    fn enter_epr(&mut self) -> bool {
        self.epr_ready.get()
    }

    fn identity(&self) -> Option<PortIdentity> {
        self.identity.get()
    }

    fn modes(&self) -> &[SvidModes<'_>] {
        &self.modes
    }

    async fn enter_mode(&mut self, _mode: AltMode, _vdo: Option<u32>) -> ModeDecision {
        self.mode_decision.get()
    }

    async fn pins_safe(&mut self) {
        Timer::after(Duration::from_millis(self.pins_ms.get())).await;
    }

    fn enter_usb(&mut self, request: EnterUsb) -> UsbDecision {
        self.usb_request.set(Some(request));
        self.usb_decision.get()
    }

    fn supports_data_reset(&self) -> bool {
        self.data_reset.get()
    }

    fn manufacturer_name(&self) -> &[u8] {
        b"P"
    }

    fn battery(&self, _slot: BatteryRef) -> BatterySnapshot {
        self.battery.get()
    }

    fn country_info(&self) -> &[CountryInfo] {
        &self.countries
    }

    fn status(&self) -> Option<Status> {
        self.status.get()
    }

    fn pps_status(&self) -> PpsStatus {
        self.pps_status.get()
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
        self.payload_answer.get()
    }

    async fn command(&mut self) -> Command {
        poll_fn(|_| self.command.take().map_or(Poll::Pending, Poll::Ready)).await
    }
}

pub type Exit = Result<Infallible, Error<(), ()>>;

/// One attachment. Dereferences to its [`Port`].
pub struct Session {
    port: &'static Port,
    engine: Pin<Box<dyn Future<Output = Exit>>>,
    exit: Option<Exit>,
    _clock: MutexGuard<'static, ()>,
}

impl std::ops::Deref for Session {
    type Target = Port;

    fn deref(&self) -> &Port {
        self.port
    }
}

impl Session {
    /// Attach and poll once, without advancing time.
    pub fn new(port: Port, config: Config) -> Self {
        let clock = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
        MockDriver::get().reset();
        let port: &'static Port = Box::leak(Box::new(port));
        let engine = Box::pin(async move {
            let (mut phy, mut supply, mut policy) = (port, port, port);
            run(&mut phy, &mut supply, &mut policy, config).await
        });
        let mut session = Self {
            port,
            engine,
            exit: None,
            _clock: clock,
        };
        session.poll();
        session
    }

    /// Run the engine without advancing time.
    pub fn poll(&mut self) {
        if self.exit.is_none()
            && let Poll::Ready(exit) = self
                .engine
                .as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
        {
            self.exit = Some(exit);
        }
    }

    /// Advance time in 1 ms steps, polling at each.
    pub fn advance(&mut self, ms: u64) {
        for _ in 0..ms {
            MockDriver::get().advance(Duration::from_millis(1));
            self.poll();
        }
    }

    /// Advance until `done` holds for a log entry added by this call, and
    /// return its time. Panics after `limit` ms. Leaves the log in place.
    pub fn until(&mut self, limit: u64, done: impl Fn(&Op) -> bool) -> u64 {
        let mut seen = self.port.log.borrow().len();
        for step in 0..=limit {
            if step != 0 {
                self.advance(1);
            } else {
                self.poll();
            }
            let log = self.port.log.borrow();
            if let Some((at, _)) = log[seen..].iter().find(|(_, op)| done(op)) {
                return *at;
            }
            seen = log.len();
        }
        panic!("not within {limit} ms: {:#?}", self.port.log.borrow());
    }

    /// The error `run` returned, if it has.
    pub fn exit(&self) -> Option<&Error<(), ()>> {
        self.exit.as_ref().and_then(|exit| exit.as_ref().err())
    }
}
