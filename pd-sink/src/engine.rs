//! Sink policy engine (§9.2.4). Only waiting and ready are idle states. Each
//! other state is an async operation with a single expected response or timer.

mod host;

use core::convert::Infallible;
use core::future::pending;
use embassy_futures::select::{Either3, select3};
use embassy_time::{Instant, Timer, with_timeout};
use pd_message::SpecRevision;
use pd_message::country::CountryCodes;
use pd_message::epr_mode::{EnterFailure, EprModeAction as Action, EprModeObject};
use pd_message::extended::ExtendedControl as Ec;
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::message::Objects;
use pd_message::pdo::{FrsCurrent, SinkFixed, SourcePdo};
use pd_message::rdo::Rdo;
use pd_message::status::{Alert, ManufacturerInfo, SinkAlert};
use pd_message::vdm::{PortIdentity, SvidModes};
use pd_phy::TxMode::{self, Normal, StartAms};
use pd_phy::{Roles, SinkPhy, TxError};
use pd_protocol::{
    Answer, CablePlug, Connection, Contract, DiscoveryTarget, Exchange, Fault, Frame, Handover,
    Kept, MAX_PDOS, Packet, Phase, Query, Receive, Start, epr_pdos,
};

use crate::dual::{Setup, SinkOnly, SourceHalf};
use crate::{Capabilities, Command, Config, Error, Event, Mode, Policy, Request, timers};
use host::Local;

/// nHardResetCount retries after the initial hard reset (Table 7.12).
const HARD_RESET_RETRIES: u8 = 2;
/// Run from Type-C attach until detach (cancellation) or a terminal error.
/// The PHY must be configured as a sink/UFP before calling this function.
pub async fn run<P: SinkPhy, Dpm: Policy>(
    phy: &mut P,
    policy: &mut Dpm,
    config: Config<'_>,
) -> Result<Infallible, Error<P::Error>> {
    let setup = check::<P, Dpm>(policy, config, false).ok_or(Error::InvalidConfig)?;
    let connection = Connection::new(phy, Roles::SINK);
    match serve(connection, policy, &mut SinkOnly, setup, Start::Attached).await {
        Err(error) => Err(error),
        Ok(_) => unreachable!("only a dual-role port changes its power role"),
    }
}

/// Reject a description that contradicts itself, the specification or the PHY.
pub(crate) fn check<'a, P: SinkPhy, Dpm: Policy>(
    policy: &Dpm,
    config: Config<'a>,
    dual: bool,
) -> Option<Setup<'a>> {
    let first = config.validate(dual)?;
    let manufacturer = ManufacturerInfo::new(
        config.extended.vid,
        config.extended.pid,
        policy.manufacturer_name(),
    )?;
    let identity = policy.identity();
    let countries = policy.country_info();
    let modes = policy.modes();
    if identity.is_some_and(|id| {
        !id.valid()
            || id.usb_communications() != first.usb_communications_capable()
            || first.dual_role_data() && (id.ufp.is_none() || id.dfp.is_none())
    }) || !SvidModes::valid(modes)
        || identity.is_some_and(PortIdentity::alternate_modes) == modes.is_empty()
        || (!countries.is_empty() && CountryCodes::new(countries).is_none())
        || config
            .extended
            .batteries()
            .any(|slot| !slot.hot_swappable() && !policy.battery(slot).status().present())
    {
        return None;
    }
    if first.dual_role_data() && !P::DATA_ROLE_SWAP {
        return None;
    }
    // USB4 ports support Data Reset, for which a DFP has to source VCONN.
    if identity.is_some_and(PortIdentity::usb4)
        && (!policy.supports_data_reset() || P::DATA_ROLE_SWAP && !P::VCONN_SWAP)
    {
        return None;
    }
    Some(Setup {
        config,
        first,
        manufacturer,
        identity,
    })
}

/// One stretch as a sink. It only ends without an error when a dual-role port
/// is about to become the source.
pub(crate) async fn serve<'c, P: SinkPhy, Dpm: Policy, S: SourceHalf<Dpm>>(
    mut connection: Connection<'c, P>,
    policy: &mut Dpm,
    source: &mut S,
    setup: Setup<'_>,
    start: Start,
) -> Result<(Connection<'c, P>, Handover), Error<P::Error>> {
    if start == Start::Attached {
        let phy = &mut *connection.link.phy;
        phy.wait_for_vbus(true).await.map_err(Error::Phy)?;
        // The last attachment may have ended with other roles.
        if P::DATA_ROLE_SWAP {
            phy.set_roles(Roles::SINK).await.map_err(Error::Phy)?;
        }
    }
    connection.link.epr = false;
    let host = Local {
        policy,
        config: setup.config,
        manufacturer: setup.manufacturer,
        identity: setup.identity,
    };
    let mut engine = Engine {
        port: Exchange::resume(connection, host),
        source,
        config: setup.config,
        button_down: false,
        first: setup.first,
        // A new source has to speak up as well, so do not ask the policy.
        was_reset: start != Start::Attached,
        resets: 0,
        refused: 0,
        rejections: Rejections::None,
        pps_due: Instant::now(),
        fast_swap: FastSwap::Off,
        ready: Ready::NONE,
    };
    let mut state = match start {
        Start::Attached => State::Startup,
        Start::Swapped => State::Waiting(Mode::Spr, None),
        Start::HardReset { received } => {
            let fault = if received {
                Fault::HardReceived
            } else {
                Fault::HardRequested
            };
            engine.recover(State::Startup, fault).await?
        }
    };
    loop {
        if let State::Leaving(handover) = state {
            if let Some(command) = engine.port.queued.take() {
                engine.port.refuse(command);
            }
            return Ok((engine.port.suspend(), handover));
        }
        // An exchange that was cut off leaves a due retry as it was.
        let retry = engine.ready.retry;
        engine.port.link.contract = match engine.contract(state) {
            (_, None) => Contract::Default,
            (Mode::Spr, Some(_)) => Contract::Spr,
            // EPR mode always starts with an existing SPR contract.
            (Mode::Epr, Some(active)) => Contract::Epr {
                epr_object: !active.spr_object(),
            },
        };
        let mut result = match state {
            State::Startup | State::Waiting(..) | State::Recovering(..) => {
                engine.wait_caps(state).await
            }
            State::Ready => engine.ready().await,
            State::Leaving(_) => Ok(state),
        };
        // The chunk state machines pass intervening SOP traffic back to the PE.
        while let Err(Fault::Intervening(kept)) = result {
            engine.event(Event::Interrupted);
            result = match state {
                State::Ready => {
                    engine.ready.retry = retry;
                    engine.serve_kept(kept).await
                }
                // A different message cannot replace an incomplete EPR
                // advertisement or restart SinkWaitCapTimer (§9.2.4.3).
                _ => Err(Fault::Protocol),
            };
        }
        state = match result {
            Ok(next) => next,
            Err(fault) => engine.recover(state, fault).await?,
        };
    }
}

struct Engine<'c, 'a, P, Dpm: Policy, S> {
    port: Exchange<'c, P, Local<'a, Dpm>>,
    source: &'a mut S,
    config: Config<'a>,
    // An acknowledged UFP press requires a release on this attachment (§6.4.5.3).
    button_down: bool,
    first: SinkFixed,
    // Any Hard Reset on this attachment makes the capability wait mandatory.
    was_reset: bool,
    resets: u8,
    /// How often the source has refused a Request since the last contract.
    refused: u8,
    rejections: Rejections,
    // SPR maintenance is anchored to the acknowledged Request, not to
    // unrelated traffic, which can keep an otherwise idle PPS session busy.
    pps_due: Instant,
    fast_swap: FastSwap,
    /// The Explicit Contract, meaningful only in [`State::Ready`]. It lives here
    /// because passing it through every step costs a lot of code.
    ready: Ready,
}

/// Preparations for a Fast Role Swap, in every Explicit Contract with a
/// dual-role source (§10.2).
#[derive(Clone, Copy)]
enum FastSwap {
    Off,
    /// Ask how much current the partner would need.
    Ask,
    /// First take over VCONN, not before this time.
    Vconn(Instant),
    /// The PHY is watching for the signal.
    Armed,
}

impl FastSwap {
    /// When to take the next step. `vconn_after` is the earliest time for a
    /// VCONN_Swap.
    fn due(self, vconn_after: Instant) -> Option<Instant> {
        match self {
            Self::Ask => Some(Instant::MIN),
            Self::Vconn(at) => Some(at.max(vconn_after)),
            Self::Off | Self::Armed => None,
        }
    }
}

/// An AMS that starts from Ready.
#[derive(Clone, Copy)]
enum Task {
    /// Keep a PPS contract or EPR Mode alive.
    Maintain,
    FastSwap,
    /// Repeat a Request after Wait.
    Retry(Request),
    Command(Command),
}

impl Task {
    fn command(self) -> Option<Command> {
        match self {
            Self::Command(command) => Some(command),
            Self::Retry(request) => Some(Command::Request(request)),
            Self::Maintain | Self::FastSwap => None,
        }
    }
}

#[derive(Clone, Copy)]
enum State {
    /// VBUS just became present at attach or after Hard Reset.
    Startup,
    Waiting(Mode, Option<Request>),
    /// Waiting for capabilities after Soft_Reset. A further protocol error
    /// before the negotiation completes requires Hard Reset (§7.1.1).
    Recovering(Mode, Option<Request>),
    /// With [`Engine::ready`] in force.
    Ready,
    /// Hand the connection over to the other half of a dual-role port.
    Leaving(Handover),
}

/// A Reject forbids repeating that RDO (§§7.9.2, 7.30.3). After a second
/// distinct rejection require fresh capabilities rather than keeping an
/// unbounded list or forgetting a previously rejected operating point.
#[derive(Clone, Copy)]
enum Rejections {
    None,
    One(Rdo),
    RefreshRequired,
}

impl Rejections {
    fn allows(self, request: Request) -> bool {
        match self {
            Self::None => true,
            Self::One(rdo) => request.rdo() != rdo,
            Self::RefreshRequired => false,
        }
    }
}

#[derive(Clone, Copy)]
struct Ready {
    source: Capabilities,
    active: Request,
    retry: Option<Request>,
}

impl Ready {
    const NONE: Self = Self {
        source: Capabilities::NONE,
        active: Request::NONE,
        retry: None,
    };

    fn allows(&self, command: Command, rejected: Rejections) -> bool {
        match command {
            Command::Request(request) => {
                rejected.allows(request)
                    && self.source.contains(request)
                    && request.valid_step_from(self.active)
            }
            Command::GetSprOffer => self.source.mode() == Mode::Epr,
            Command::GetEprOffer => {
                self.source.mode() == Mode::Spr && self.active.rdo().flags().epr_capable
            }
            Command::EnterEpr => {
                self.source.mode() == Mode::Spr
                    && self.source.epr_capable()
                    && self.active.rdo().flags().epr_capable
            }
            Command::ExitEpr => self.source.mode() == Mode::Epr && self.active.spr_object(),
            Command::GetPpsStatus => matches!(self.active.pdo(), SourcePdo::Pps(_)),
            Command::SwapPowerRole => self.source.mode() == Mode::Spr,
            Command::GetSourceCapabilities
            | Command::GetSinkCapabilities
            | Command::SwapDataRole
            | Command::Mode(_)
            | Command::SendPayload(..)
            // The shared layer knows who may discover in PD 2.0.
            | Command::DiscoverIdentity
            | Command::DiscoverCable
            | Command::DiscoverSvids(_)
            | Command::DiscoverModes(_)
            | Command::HardReset => true,
            Command::SendAlert(_)
            | Command::GetStatus
            | Command::GetSourceCapabilitiesExtended
            | Command::GetSinkCapabilitiesExtended
            | Command::GetEprSinkCapabilities
            | Command::GetSourceInfo
            | Command::GetRevision
            | Command::GetManufacturerInfo
            | Command::GetCountryCodes
            | Command::GetCountryInfo(_)
            | Command::GetBatteryManufacturerInfo(_)
            | Command::GetBatteryCapabilities(_)
            | Command::GetBatteryStatus(_)
            | Command::GetCableStatus(_)
            | Command::GetCableManufacturerInfo
            | Command::GetCableRevision
            | Command::EnterUsb(..)
            | Command::ResetData
            | Command::SwapVconn => self.source.revision() == SpecRevision::Rev3,
        }
    }
}

impl<P: SinkPhy, Dpm: Policy, S: SourceHalf<Dpm>> Engine<'_, '_, P, Dpm, S> {
    fn event(&mut self, event: Event) {
        self.port.host.policy.event(event);
    }

    fn contract(&self, state: State) -> (Mode, Option<Request>) {
        match state {
            State::Startup | State::Leaving(_) => (Mode::Spr, None),
            State::Waiting(mode, previous) | State::Recovering(mode, previous) => (mode, previous),
            State::Ready => (self.ready.source.mode(), Some(self.ready.active)),
        }
    }

    fn deferred(&mut self) -> State {
        self.port.link.ams_after = Instant::now() + timers::REPEAT;
        State::Ready
    }

    async fn wait_caps(&mut self, state: State) -> Result<State, Fault<P::Error>> {
        let (mode, previous) = self.contract(state);
        // Only startup waits from VBUS presence. Reject/Wait before the
        // first contract, Soft_Reset and EPR entry/exit all have a GoodCRC.
        let since = match state {
            State::Startup => Instant::now(),
            _ => self.port.link.last_sop,
        };
        let until = since + timers::WAIT_CAP;
        // A source that refuses again and again has nothing to give right now
        // (§9.2.3.13). It is not silent, so do not cut VBUS for ever.
        let patient = self.refused > HARD_RESET_RETRIES + 1 && !matches!(state, State::Startup);
        let frame = if previous.is_none() && (patient || !self.was_reset) {
            self.initial_frame(until, !patient).await?
        } else {
            self.port.required_frame(until, Receive::Sop).await?
        };
        let packet = match frame {
            Frame::Complete(packet) => packet,
            Frame::More(X::EprSourceCapabilities, _) if mode == Mode::Epr => {
                self.port.complete(frame, Some(until)).await?
            }
            _ => return Err(Fault::Protocol),
        };
        self.evaluate(mode, previous, packet).await
    }

    /// In the Default Contract after the initial connection, Hard Reset on
    /// expiry is local policy (§§7.31.3.2, 9.2.4.3). It is not mandatory, so
    /// an offer that races the timer is still welcome.
    async fn initial_frame(
        &mut self,
        mut until: Instant,
        may_reset: bool,
    ) -> Result<Frame, Fault<P::Error>> {
        loop {
            match self.port.wait_frame(until, Receive::Sop).await {
                Err(Fault::Timeout) if may_reset && self.port.host.policy.reset_silent_source() => {
                    return Err(Fault::HardRequired);
                }
                Err(Fault::Timeout) => until = Instant::now() + timers::WAIT_CAP,
                result => return result,
            }
        }
    }

    async fn evaluate(
        &mut self,
        mode: Mode,
        previous: Option<Request>,
        packet: Packet,
    ) -> Result<State, Fault<P::Error>> {
        let mut raw = [0; MAX_PDOS];
        match (mode, packet) {
            (Mode::Spr, Packet::Data(D::SourceCapabilities, objects)) => {
                let pdos = objects.as_slice();
                raw[..pdos.len()].copy_from_slice(pdos);
            }
            (Mode::Epr, Packet::Extended(X::EprSourceCapabilities)) => {
                raw = epr_pdos(self.port.link.block()).ok_or(Fault::Protocol)?;
            }
            _ => return Err(Fault::Protocol),
        }
        let source = Capabilities::new(
            mode,
            self.port.link.revision(),
            raw,
            &self.config,
            self.first,
            self.port.link.phy.supports_unchunked(),
        )
        .ok_or(Fault::HardRequired)?;
        // Figure 9.18: a fresh advertisement ends the no-response retry sequence.
        self.resets = 0;
        self.rejections = Rejections::None;
        let request = self
            .port
            .host
            .policy
            .select(&source)
            .filter(|r| source.contains(*r) && previous.is_none_or(|p| r.valid_step_from(p)))
            .or_else(|| source.fallback(self.first))
            .ok_or(Fault::HardRequired)?;
        // This Request answers a new source AMS (§9.2.4.4–5). Don't wait
        // out a local retry timer and miss tReceiverResponse.
        self.negotiate(source, previous, request, Normal)
            .await
            .map_err(Fault::during_ams)
    }

    /// What follows a Request without a GoodCRC. The source accepts or refuses
    /// nothing else now, so an answer proves that only the GoodCRC was lost. It
    /// counts without one (§9.2.4.5): the supply may already be about to move.
    async fn early_answer(
        &mut self,
        fault: Fault<P::Error>,
        mode: TxMode,
    ) -> Result<C, Fault<P::Error>> {
        let displaced = matches!(fault, Fault::Discarded);
        let until = Instant::now() + timers::EARLY_ANSWER;
        match self.port.wait_frame(until, Receive::Sop).await {
            Ok(Frame::Complete(Packet::Control(c @ (C::Accept | C::Reject | C::Wait)))) => Ok(c),
            Ok(frame) if displaced && mode == StartAms => {
                Err(Fault::Displaced(self.port.link.keep(frame)))
            }
            Ok(_) => Err(Fault::Protocol),
            Err(Fault::Timeout) => Err(fault),
            Err(e) => Err(e),
        }
    }

    async fn negotiate(
        &mut self,
        source: Capabilities,
        previous: Option<Request>,
        request: Request,
        mode: TxMode,
    ) -> Result<State, Fault<P::Error>> {
        let rdo = request.rdo().0;
        // Echo the exact advertised word, including reserved bits (§7.30.3).
        let echo = [rdo, request.pdo().raw()];
        let (kind, objects) = match source.mode() {
            Mode::Spr => (D::Request, &echo[..1]),
            Mode::Epr => (D::EprRequest, &echo[..]),
        };
        let answer = match self.port.link.data(kind, objects, mode).await {
            Ok(()) => None,
            Err(e @ (Fault::Discarded | Fault::Unacknowledged)) => {
                Some(self.early_answer(e, mode).await?)
            }
            Err(e) => return Err(e),
        };
        // Latch only after the first Request reached the source, not on a
        // displaced one. Further offers and Soft_Reset cannot change it
        // (§6.5.1.1).
        self.port.link.unchunked.get_or_insert(source.unchunked());
        let sent = self.port.link.last_sop;
        let answer = match answer {
            Some(answer) => Ok(answer),
            None => {
                let until = self.port.link.response_deadline();
                match self.port.required_frame(until, Receive::Answer).await {
                    Ok(Frame::Complete(Packet::Control(c))) => Ok(c),
                    Ok(_) => Err(Fault::Protocol),
                    Err(e) => Err(e),
                }
            }
        };
        match answer {
            Ok(C::Accept) => {
                let duration = match source.mode() {
                    Mode::Spr => timers::SPR_TRANSITION,
                    Mode::Epr => timers::EPR_TRANSITION,
                };
                let deadline = self.port.link.last_sop + duration;
                self.event(Event::Transition {
                    request,
                    standby: request.standby_from(previous, source.revision()),
                });
                match self.port.control_response(deadline).await {
                    Ok(C::PsRdy) => {}
                    // A received Soft_Reset is handled from any state (§9.2.5.2.2).
                    Err(e @ Fault::SoftReceived(_)) => return Err(e),
                    Err(e) => return Err(e.escalate()),
                    _ => return Err(Fault::HardRequired),
                }
                self.rejections = Rejections::None;
                self.pps_due = sent + timers::PPS_REFRESH;
                self.refused = 0;
                self.event(Event::Contract(request));
                if previous.is_none()
                    && S::DUAL_ROLE
                    && P::FAST_ROLE_SWAP
                    && source.dual_role_power()
                    && source.revision() == SpecRevision::Rev3
                {
                    self.fast_swap = FastSwap::Ask;
                }
                self.ready = Ready {
                    source,
                    active: request,
                    retry: None,
                };
                Ok(State::Ready)
            }
            Ok(c @ (C::Wait | C::Reject)) => {
                // Start the local holdoff even before the first contract. A
                // new offer cancels the retry, not the minimum interval.
                self.port.link.ams_after = self.port.link.last_sop + timers::REPEAT;
                let wait = c == C::Wait;
                self.event(if wait { Event::Wait } else { Event::Rejected });
                let Some(active) = previous else {
                    self.refused = self.refused.saturating_add(1);
                    return Ok(State::Waiting(source.mode(), None));
                };
                if !wait && source.mode() == Mode::Epr && active.mode() != Mode::Epr {
                    return Err(Fault::HardRequired);
                }
                if !wait && source.revision() == SpecRevision::Rev3 {
                    self.rejections = match self.rejections {
                        Rejections::None => Rejections::One(request.rdo()),
                        _ => Rejections::RefreshRequired,
                    };
                }
                // A refused change does not refresh the established PPS
                // setting. An actual refresh still reached the source.
                if request == active {
                    self.pps_due = sent + timers::PPS_REFRESH;
                }
                let retry =
                    (wait && self.port.host.policy.retry_after_wait(request)).then_some(request);
                self.ready = Ready {
                    source,
                    active,
                    retry,
                };
                Ok(State::Ready)
            }
            Err(e) => Err(e),
            _ => Err(Fault::Protocol),
        }
    }

    /// Respond to source traffic even during tSinkRequest or while Rp is SinkTxNG.
    async fn ready(&mut self) -> Result<State, Fault<P::Error>> {
        let keep_alive = |engine: &Self| {
            (engine.ready.source.mode() == Mode::Epr)
                .then(|| engine.port.link.last_sop + timers::KEEP_ALIVE)
        };
        let ams_after = self.port.link.ams_after;
        if self.ready.retry.is_some() || Instant::now() < ams_after {
            // If it was the plug that refused, the source may wait for a sign of
            // life before that.
            let until = keep_alive(self).map_or(ams_after, |at| at.min(ams_after));
            match self.port.wait_idle(until).await {
                Err(Fault::Timeout) => {}
                frame => return self.incoming(frame?).await,
            }
            if Instant::now() < ams_after {
                return self.initiate(Task::Maintain).await;
            }
            if let Some(request) = self.ready.retry {
                return self.initiate(Task::Retry(request)).await;
            }
        }
        let maintain = if let Some(at) = keep_alive(self) {
            Some(at)
        } else if matches!(self.ready.active.pdo(), SourcePdo::Pps(_)) {
            Some(self.pps_due)
        } else {
            None
        };
        let fast_swap = self.fast_swap.due(self.port.link.vconn_after);
        let periodic = async {
            let Some(deadline) = maintain.into_iter().chain(fast_swap).min() else {
                return pending().await;
            };
            if Instant::now() < deadline {
                Timer::at(deadline).await;
            }
        };
        // An invalid local command is not wire activity. Do not restart a PPS
        // or EPR deadline, or wait on Rp, just to reject it.
        let mut periodic = core::pin::pin!(periodic);
        loop {
            let port = &mut self.port;
            let next = async {
                match port.queued.take() {
                    Some(command) => command,
                    None => port.host.policy.command().await,
                }
            };
            match select3(port.link.idle_frame(), periodic.as_mut(), next).await {
                Either3::First(frame) => return self.incoming(frame?).await,
                Either3::Second(()) => {
                    // Keeping the contract alive comes first.
                    let now = Instant::now();
                    let task = if maintain.is_some_and(|at| now >= at) {
                        Task::Maintain
                    } else {
                        Task::FastSwap
                    };
                    return self.initiate(task).await;
                }
                Either3::Third(command)
                    if self.ready.allows(command, self.rejections) && self.can_ask(command) =>
                {
                    return self.initiate(Task::Command(command)).await;
                }
                Either3::Third(command) => self.port.refuse(command),
            }
        }
    }

    async fn initiate(&mut self, task: Task) -> Result<State, Fault<P::Error>> {
        let command = task.command();
        if let Task::Retry(_) = task {
            self.ready.retry = None;
        }
        if command == Some(Command::HardReset) {
            return Err(Fault::HardRequested);
        }
        if command == Some(Command::DiscoverCable) {
            let ready_at = self
                .port
                .link
                .cable
                .as_ref()
                .ok_or(Fault::Protocol)?
                .ready_at;
            if Instant::now() < ready_at {
                match self.port.wait_frame(ready_at, Receive::Sop).await {
                    Err(Fault::Timeout) => {}
                    frame => return Err(Fault::Intervening(self.port.link.keep(frame?))),
                }
            }
        }
        match self.arbitrate(command).await {
            Ok(true) => {}
            Ok(false) => return Ok(State::Ready),
            Err(Fault::Intervening(kept)) => {
                self.displaced(task);
                return self.serve_kept(kept).await;
            }
            Err(fault) => {
                self.failed(command);
                return Err(fault);
            }
        }
        let result = match task {
            // A rejected change may have reassigned the position of the active
            // PPS object.
            Task::Maintain if self.ready.source.mode() == Mode::Epr => self.keep_alive().await,
            Task::Maintain
                if self
                    .ready
                    .allows(Command::Request(self.ready.active), self.rejections) =>
            {
                self.negotiate(
                    self.ready.source,
                    Some(self.ready.active),
                    self.ready.active,
                    StartAms,
                )
                .await
            }
            Task::Maintain => self.query(Command::GetSourceCapabilities).await,
            Task::FastSwap => self.prepare_fast_swap().await,
            Task::Command(Command::SendAlert(alert)) => self.send_alert(alert).await,
            Task::Command(Command::SwapVconn) => match self.port.swap_vconn(StartAms).await {
                Ok(answer) => self.swapped(answer).await,
                Err(fault) => Err(fault),
            },
            Task::Command(Command::SwapDataRole) => match self.port.swap_data(StartAms).await {
                Ok(answer) => self.swapped(answer).await,
                Err(fault) => Err(fault),
            },
            Task::Command(Command::SwapPowerRole) => match self.port.swap_power(StartAms).await {
                Ok(Answer::Got(true)) => self.leave().await,
                Ok(answer) => self.swapped(answer).await,
                Err(fault) => Err(fault),
            },
            Task::Command(
                command @ (Command::Mode(_) | Command::EnterUsb(..) | Command::SendPayload(..)),
            ) => self.command_usb(command).await,
            Task::Command(Command::ResetData) => match self.port.reset_data(StartAms).await {
                Ok(true) => Ok(State::Ready),
                Ok(false) => {
                    self.event(Event::NotSupported);
                    Ok(self.deferred())
                }
                Err(fault) => Err(fault),
            },
            Task::Retry(request) | Task::Command(Command::Request(request)) => {
                self.negotiate(
                    self.ready.source,
                    Some(self.ready.active),
                    request,
                    StartAms,
                )
                .await
            }
            Task::Command(Command::EnterEpr) => self.enter().await,
            Task::Command(Command::ExitEpr) => self
                .port
                .link
                .data(D::EprMode, &[EprModeObject::new(Action::Exit).0], StartAms)
                .await
                .map(|()| self.exit()),
            Task::Command(command) => match command.query() {
                Some(query) => self.ask(command, query).await,
                None => self.query(command).await,
            },
        };
        match result {
            Err(Fault::Deferred) => {
                // Rp changed after arbitration. Periodic work stays due, but
                // don't spin on a PHY that repeatedly declines submission.
                self.defer(command);
                if command.is_none() {
                    match self.port.wait_idle(Instant::now() + timers::CHECK_RP).await {
                        Err(Fault::Timeout) => {}
                        frame => return Err(Fault::Intervening(self.port.link.keep(frame?))),
                    }
                }
                Ok(State::Ready)
            }
            Err(Fault::Displaced(kept)) => {
                self.displaced(task);
                self.serve_kept(kept).await
            }
            Err(Fault::Discarded) => {
                self.displaced(task);
                self.read_displacing().await
            }
            other => other,
        }
    }

    /// The PHY retained the incoming frame that displaced our message. Read it
    /// before the policy can repeat its command: the driver may need a moment, and
    /// discards everything until then.
    async fn read_displacing(&mut self) -> Result<State, Fault<P::Error>> {
        let until = Instant::now() + timers::EARLY_ANSWER;
        match self.port.wait_frame(until, Receive::Sop).await {
            Err(Fault::Timeout) => Ok(State::Ready),
            frame => self.incoming(frame?).await,
        }
    }

    /// An incoming message was faster. Only a retry is repeated later.
    fn displaced(&mut self, task: Task) {
        match task {
            Task::Retry(request) => self.ready.retry = Some(request),
            _ => self.interrupted(task.command()),
        }
    }

    /// This command was not sent and won't be replayed.
    fn interrupted(&mut self, command: Option<Command>) {
        self.event(Event::Interrupted);
        self.failed(command);
    }

    fn failed(&mut self, command: Option<Command>) {
        if let Some(command) = command {
            self.port.failed(command);
        }
    }

    fn defer(&mut self, command: Option<Command>) {
        // Don't strand a policy command behind blocked maintenance.
        if let Some(cmd) = command.or_else(|| self.port.queued.take()) {
            self.event(Event::Deferred(cmd));
        }
    }

    /// Only a new AMS needs permission. Defer before submitting a frame to
    /// the protocol layer; unlike a discard, this consumes no MessageID.
    async fn arbitrate(&mut self, command: Option<Command>) -> Result<bool, Fault<P::Error>> {
        if self.port.link.revision() == SpecRevision::Rev2 {
            return Ok(true);
        }
        let deadline = Instant::now() + timers::ARBITRATION_WAIT;
        while !self.port.link.phy.sink_tx_ok().await.map_err(Fault::Phy)? {
            let now = Instant::now();
            if now >= deadline {
                self.defer(command);
                return Ok(false);
            }
            let check = deadline.min(now + timers::CHECK_RP);
            match self.port.wait_idle(check).await {
                Err(Fault::Timeout) => {}
                frame => return Err(Fault::Intervening(self.port.link.keep(frame?))),
            }
        }
        Ok(true)
    }

    async fn send_alert(&mut self, alert: SinkAlert) -> Result<State, Fault<P::Error>> {
        let event = alert.alert();
        let button = match alert {
            SinkAlert::POWER_BUTTON_PRESS => Some(true),
            SinkAlert::POWER_BUTTON_RELEASE => Some(false),
            _ => None,
        };
        if button == Some(self.button_down) || !self.port.can_alert(event) {
            self.event(Event::InvalidCommand);
            return Ok(State::Ready);
        }
        self.port.link.data(D::Alert, &[event.0], StartAms).await?;
        if let Some(down) = button {
            self.button_down = down;
        }
        self.event(Event::AlertSent(alert));
        if !self.port.alerted(event).await? {
            self.event(Event::NotSupported);
            return Ok(self.deferred());
        }
        self.event(Event::AlertFinished);
        Ok(State::Ready)
    }

    // A query timeout returns us to Ready. The same poll may have dequeued
    // a new source AMS: service it, unlike a reply that is merely late.
    async fn timed_out(&mut self, late: Option<Kept>) -> Result<State, Fault<P::Error>> {
        self.event(Event::QueryTimeout);
        match late.map(|kept| self.port.link.kept(kept)) {
            None => Ok(State::Ready),
            Some(
                Frame::Complete(Packet::Extended(X::EprSourceCapabilities))
                | Frame::More(X::EprSourceCapabilities, _),
            ) if self.ready.source.mode() == Mode::Spr => Ok(State::Ready),
            Some(frame) => self.incoming(frame).await,
        }
    }

    /// Queries whose answer never changes the contract.
    async fn ask(&mut self, command: Command, query: Query) -> Result<State, Fault<P::Error>> {
        let answer = match query.target() {
            None => self.port.ask(query, StartAms).await?,
            Some(DiscoveryTarget::Partner) => self.port.ask_partner(query, StartAms).await?,
            Some(DiscoveryTarget::Cable) => {
                let plug = query.plug();
                if !self.prepare_plug(command, plug).await? {
                    return Ok(State::Ready);
                }
                match self.port.ask_cable(query, StartAms).await {
                    Err(Fault::CableProtocol) => return self.recover_plug(plug).await,
                    answer => answer?,
                }
            }
        };
        let event = match answer {
            Answer::Got(reply) => reply.into(),
            Answer::Timeout(late) => return self.timed_out(late).await,
            Answer::NotSupported => Event::NotSupported,
            Answer::Rejected => Event::Rejected,
        };
        self.event(event);
        if let Event::SinkCapabilities(words) = event {
            self.learn_fast_swap(words).await?;
        }
        Ok(match event {
            Event::NotSupported | Event::Rejected => self.deferred(),
            _ => State::Ready,
        })
    }

    /// Synchronize a plug before the first message to it. False if the command
    /// has to be dropped.
    async fn prepare_plug(
        &mut self,
        command: Command,
        plug: CablePlug,
    ) -> Result<bool, Fault<P::Error>> {
        if (self.port.link.cable.as_ref()).is_some_and(|c| c.synced(plug)) {
            return Ok(true);
        }
        let prepared = async {
            if !self.sync_cable(plug, StartAms).await? {
                self.interrupted(Some(command));
                return Ok(false);
            }
            // Every query starts a separate AMS, even on SOP′.
            self.arbitrate(Some(command)).await
        };
        let result = prepared.await;
        if matches!(&result, Err(fault) if !fault.unsent()) {
            self.failed(Some(command));
        }
        result
    }

    /// What the partner or a plug is to do with the USB pins, and payloads.
    async fn command_usb(&mut self, command: Command) -> Result<State, Fault<P::Error>> {
        let plug = match command {
            Command::Mode(mode) => mode.plug(),
            Command::EnterUsb(target, _) | Command::SendPayload(target, _) => target.plug(),
            _ => None,
        };
        if let Some(plug) = plug
            && !self.prepare_plug(command, plug).await?
        {
            return Ok(State::Ready);
        }
        let result = match command {
            Command::Mode(mode) => self.port.command_mode(mode, StartAms).await,
            Command::EnterUsb(target, request) => {
                self.port.enter_usb(target, request, StartAms).await
            }
            Command::SendPayload(target, kind) => {
                self.port.send_payload(target, kind, StartAms).await
            }
            _ => Ok(true),
        };
        match (result, plug) {
            (Err(Fault::CableProtocol), Some(plug)) => self.recover_plug(plug).await,
            (result, _) => Ok(if result? {
                State::Ready
            } else {
                self.deferred()
            }),
        }
    }

    /// Whether the plug is in step. If its Soft_Reset fails, a DFP resets the
    /// cable, but a UFP needs a Hard Reset (§§9.2.26.2.3, 9.2.26.2.4).
    async fn sync_cable(&mut self, plug: CablePlug, mode: TxMode) -> Result<bool, Fault<P::Error>> {
        let synced = self.port.sync_cable(plug, mode).await?.is_ok();
        if !synced {
            self.port.reset_cable().await?;
        }
        Ok(synced)
    }

    /// An exchange with the plug has failed: only that plug is reset (§9.2.26.2.4).
    /// If a message of the source comes first, that is left for the next exchange,
    /// and the failure is not reported again.
    async fn recover_plug(&mut self, plug: CablePlug) -> Result<State, Fault<P::Error>> {
        self.event(Event::Interrupted);
        match self.sync_cable(plug, Normal).await {
            Ok(_) => Ok(State::Ready),
            Err(Fault::Intervening(kept)) => self.serve_kept(kept).await,
            Err(Fault::Discarded) => self.read_displacing().await,
            Err(fault) => Err(fault),
        }
    }

    /// Source capabilities, evaluated or only inspected.
    async fn query(&mut self, command: Command) -> Result<State, Fault<P::Error>> {
        let epr = command == Command::GetEprOffer
            || (command == Command::GetSourceCapabilities && self.ready.source.mode() == Mode::Epr);
        if epr {
            self.port
                .link
                .extended_control(Ec::EprGetSourceCap, StartAms)
                .await?;
        } else {
            self.port.link.control(C::GetSourceCap, StartAms).await?;
            // With a withdrawn or rejected PPS setting, this query is
            // maintenance. Avoid a busy loop if the source never replies.
            if command == Command::GetSourceCapabilities
                && !self
                    .ready
                    .allows(Command::Request(self.ready.active), self.rejections)
            {
                self.pps_due = self.port.link.last_sop + timers::PPS_REFRESH;
            }
        }
        let expected = if command == Command::GetSprOffer {
            Receive::SprOffer(self.port.link.response_deadline())
        } else {
            Receive::Answer
        };
        // Only EPR_Get_Source_Cap permits Reject here (Table 7.4).
        let block = epr.then_some(X::EprSourceCapabilities);
        let packet = match self.port.answer(expected, block, epr).await? {
            Answer::Got(packet) => packet,
            Answer::Timeout(late) => return self.timed_out(late).await,
            Answer::Rejected => {
                self.event(Event::Rejected);
                return Ok(self.deferred());
            }
            Answer::NotSupported => {
                self.event(Event::NotSupported);
                return Ok(self.deferred());
            }
        };
        let event = match (command, packet) {
            (Command::GetSourceCapabilities, packet) => {
                return self
                    .evaluate(self.ready.source.mode(), Some(self.ready.active), packet)
                    .await;
            }
            (Command::GetSprOffer, Packet::Data(D::SourceCapabilities, words)) => {
                Event::SprOffer(words)
            }
            (Command::GetEprOffer, Packet::Extended(X::EprSourceCapabilities)) => {
                Event::EprOffer(epr_pdos(self.port.link.block()).ok_or(Fault::Protocol)?)
            }
            _ => return Err(Fault::Protocol),
        };
        self.event(event);
        Ok(State::Ready)
    }

    /// What the partner said to a request for a role swap.
    async fn swapped(&mut self, answer: Answer<bool>) -> Result<State, Fault<P::Error>> {
        let refusal = match answer {
            Answer::Got(true) => return Ok(State::Ready),
            Answer::Got(false) => Event::Wait,
            Answer::Rejected => Event::Rejected,
            Answer::NotSupported => Event::NotSupported,
            Answer::Timeout(None) => Event::QueryTimeout,
            Answer::Timeout(late) => return self.timed_out(late).await,
        };
        self.event(refusal);
        Ok(self.deferred())
    }

    /// The power role swap was accepted. Its first step stops the watch for the
    /// Fast Role Swap signal (§9.2.20.4.3).
    async fn leave(&mut self) -> Result<State, Fault<P::Error>> {
        self.disarm().await?;
        Ok(State::Leaving(Handover::Swap))
    }

    // ---- Fast Role Swap (§10.2) ----

    async fn prepare_fast_swap(&mut self) -> Result<State, Fault<P::Error>> {
        if let FastSwap::Vconn(_) = self.fast_swap {
            // The source may have given VCONN away meanwhile.
            if self.port.link.vconn {
                self.arm().await?;
                return Ok(State::Ready);
            }
            let again = FastSwap::Vconn(Instant::now() + timers::VCONN_WAIT);
            match self.port.swap_vconn(StartAms).await? {
                Answer::Got(true) => self.arm().await?,
                Answer::NotSupported | Answer::Rejected => {
                    self.arm().await?;
                    return Ok(self.deferred());
                }
                Answer::Got(false) => {
                    self.fast_swap = again;
                    return Ok(self.deferred());
                }
                Answer::Timeout(None) => self.fast_swap = again,
                Answer::Timeout(Some(kept)) => {
                    self.fast_swap = again;
                    return self.serve_kept(kept).await;
                }
            }
            return Ok(State::Ready);
        }
        let command = Command::GetSinkCapabilities;
        let result = self.ask(command, Query::SinkCapabilities).await;
        // Without an answer there is no Fast Role Swap. Ask only once.
        let sent = !matches!(&result, Err(fault) if fault.unsent());
        if sent && matches!(self.fast_swap, FastSwap::Ask) {
            self.fast_swap = FastSwap::Off;
        }
        result
    }

    /// The partner has said how much current it needs as the new sink. If this
    /// port can deliver that, it should first become the VCONN Source: there is
    /// no time for that later.
    async fn learn_fast_swap(&mut self, partner: Objects) -> Result<(), Fault<P::Error>> {
        if !S::DUAL_ROLE || !P::FAST_ROLE_SWAP {
            return Ok(());
        }
        let current = SinkFixed::first(partner.as_slice()).map(SinkFixed::frs_current);
        let policy = &mut *self.port.host.policy;
        let able = current.is_some_and(|current| {
            current != FrsCurrent::NotSupported && self.source.accept_fast_swap(policy, current)
        });
        if !able {
            return self.disarm().await;
        }
        if matches!(self.fast_swap, FastSwap::Armed) {
            return Ok(());
        }
        if P::VCONN_SWAP && !self.port.link.vconn && !self.port.link.no_vconn {
            self.fast_swap = FastSwap::Vconn(Instant::MIN);
            return Ok(());
        }
        self.arm().await
    }

    async fn arm(&mut self) -> Result<(), Fault<P::Error>> {
        let phy = &mut *self.port.link.phy;
        phy.watch_fast_role_swap(true).await.map_err(Fault::Phy)?;
        self.fast_swap = FastSwap::Armed;
        self.source
            .fast_swap_armed(&mut *self.port.host.policy, true);
        Ok(())
    }

    async fn disarm(&mut self) -> Result<(), Fault<P::Error>> {
        let before = core::mem::replace(&mut self.fast_swap, FastSwap::Off);
        if matches!(before, FastSwap::Armed) {
            let phy = &mut *self.port.link.phy;
            phy.watch_fast_role_swap(false).await.map_err(Fault::Phy)?;
            self.source
                .fast_swap_armed(&mut *self.port.host.policy, false);
        }
        Ok(())
    }

    async fn incoming_vconn(&mut self) -> Result<(), Fault<P::Error>> {
        let relinquishing = self.port.link.vconn;
        if !P::VCONN_SWAP {
            // Data Reset obliges a port to give a proper answer (Table 7.4).
            return if self.port.can_reset_data() {
                self.port.link.control(C::Reject, Normal).await
            } else {
                self.port.unsupported().await
            };
        }
        if !relinquishing {
            if self.port.link.revision() != SpecRevision::Rev3 {
                return self.port.unsupported().await;
            }
            if self.port.link.no_vconn || !self.port.host.policy.accept_vconn_swap() {
                return self.port.link.control(C::Reject, Normal).await;
            }
        }
        self.port.incoming_vconn_swap().await
    }

    fn can_ask(&self, command: Command) -> bool {
        match command.query() {
            Some(query) => self.port.can_ask(query),
            None => match command {
                Command::SwapVconn => self.port.can_swap_vconn(),
                Command::SwapDataRole => P::DATA_ROLE_SWAP && !self.port.any_modes(),
                Command::SwapPowerRole => S::DUAL_ROLE,
                Command::EnterUsb(target, _) => self.port.can_enter_usb(target),
                Command::ResetData => self.port.can_reset_data(),
                Command::Mode(mode) => self.port.can_command_mode(mode),
                Command::SendPayload(target, kind) => self.port.can_send_payload(target, kind),
                _ => true,
            },
        }
    }

    async fn enter(&mut self) -> Result<State, Fault<P::Error>> {
        let enter = Action::Enter {
            operational_pdp_w: self.config.extended.epr_pdp_w[1],
        };
        self.port
            .link
            .data(D::EprMode, &[EprModeObject::new(enter).0], StartAms)
            .await?;
        let deadline = self.port.link.last_sop + timers::ENTER_EPR;
        match self
            .port
            .packet_response(self.port.link.response_deadline())
            .await?
        {
            Packet::Control(C::NotSupported) => {
                self.event(Event::NotSupported);
                return Ok(self.deferred());
            }
            Packet::Data(D::EprMode, words)
                if epr_action(words.as_slice()) == Some(Action::EnterAcknowledged) => {}
            _ => return Err(Fault::Protocol),
        }
        loop {
            // A VCONN handoff does not restart SinkEPREnterTimer (§9.2.27.2.1).
            match self.port.packet_response(deadline).await? {
                Packet::Control(C::VconnSwap) => {
                    self.incoming_vconn().await.map_err(Fault::during_ams)?
                }
                Packet::Data(D::EprMode, words) => match epr_action(words.as_slice()) {
                    Some(Action::EnterSucceeded) => {
                        self.event(Event::EnteredEpr);
                        return Ok(State::Waiting(Mode::Epr, Some(self.ready.active)));
                    }
                    Some(Action::EnterFailed(reason)) => {
                        // Table 6.28: ignore a reserved reason, not the failure.
                        let reason = match reason {
                            EnterFailure::Invalid(_) => EnterFailure::Unknown,
                            known => known,
                        };
                        self.event(Event::EnterFailed(reason));
                        return Ok(State::Ready);
                    }
                    _ => return Err(Fault::Protocol),
                },
                _ => return Err(Fault::Protocol),
            }
        }
    }

    fn exit(&mut self) -> State {
        self.event(Event::ExitedEpr);
        State::Waiting(Mode::Spr, Some(self.ready.active.after_epr_exit()))
    }

    async fn keep_alive(&mut self) -> Result<State, Fault<P::Error>> {
        // An acknowledged duplicate or ignored SOP frame can refresh the
        // idle timer without waking Ready, even during arbitration (§7.31.18.2).
        if Instant::now() < self.port.link.last_sop + timers::KEEP_ALIVE {
            return Ok(State::Ready);
        }
        self.port
            .link
            .extended_control(Ec::EprKeepAlive, StartAms)
            .await?;
        let frame = self
            .port
            .required_frame(self.port.link.response_deadline(), Receive::Answer)
            .await?;
        // The type and data fit in chunk zero even if future fields follow.
        if !matches!(
            frame,
            Frame::Complete(Packet::Extended(X::ExtendedControl))
                | Frame::More(X::ExtendedControl, _)
        ) || !self
            .port
            .link
            .block()
            .starts_with(&Ec::EprKeepAliveAck.to_bytes())
        {
            return Err(Fault::Protocol);
        }
        self.port.complete(frame, None).await?;
        Ok(State::Ready)
    }

    /// Serve a message that displaced something.
    async fn serve_kept(&mut self, kept: Kept) -> Result<State, Fault<P::Error>> {
        self.incoming(self.port.link.kept(kept)).await
    }

    async fn incoming(&mut self, frame: Frame) -> Result<State, Fault<P::Error>> {
        if frame.from_plug() {
            return Ok(if self.port.incoming_from_plug(frame).await? {
                State::Ready
            } else {
                self.deferred()
            });
        }
        let packet = self.port.complete(frame, None).await?;
        // PD 2.0 §6.5.5.1 stops the automatic retry on another message.
        // Ping and duplicates were already filtered by the protocol layer.
        if self.port.link.revision() == SpecRevision::Rev2 {
            self.ready.retry = None;
        }
        let Some(packet) = self.port.respond(packet).await? else {
            return Ok(State::Ready);
        };
        match packet {
            Packet::Data(D::SourceCapabilities, _) | Packet::Extended(X::EprSourceCapabilities) => {
                return self
                    .evaluate(self.ready.source.mode(), Some(self.ready.active), packet)
                    .await;
            }
            Packet::Control(C::GetSinkCap) => {
                let words = self.config.capabilities(self.port.link.revision());
                self.port
                    .link
                    .data(D::SinkCapabilities, words.as_slice(), Normal)
                    .await?;
            }
            // What this port could supply, for information (§7.17).
            Packet::Control(C::GetSourceCap) if S::DUAL_ROLE => {
                let revision = self.port.link.revision();
                let policy = &mut *self.port.host.policy;
                let words = self.source.capabilities(policy, revision);
                self.port
                    .link
                    .data(D::SourceCapabilities, words.as_slice(), Normal)
                    .await?;
            }
            Packet::Control(C::GetSourceCapExtended)
                if S::DUAL_ROLE && self.port.link.revision() == SpecRevision::Rev3 =>
            {
                let block = self.source.capabilities_extended();
                self.port
                    .extended(X::SourceCapabilitiesExtended, &block)
                    .await?;
            }
            Packet::Control(C::GetSourceInfo)
                if S::DUAL_ROLE && self.port.link.revision() == SpecRevision::Rev3 =>
            {
                let words = self.source.info(&mut *self.port.host.policy);
                self.port
                    .link
                    .data(D::SourceInfo, words.as_slice(), Normal)
                    .await?;
            }
            Packet::Control(C::GetSinkCapExtended)
                if self.port.link.revision() == SpecRevision::Rev3 =>
            {
                self.port
                    .extended(X::SinkCapabilitiesExtended, &self.config.extended_block())
                    .await?;
            }
            Packet::Control(C::VconnSwap) => self.incoming_vconn().await?,
            Packet::Control(C::DrSwap) => self.port.incoming_data_swap().await?,
            Packet::Control(C::DataReset) if self.port.can_reset_data() => {
                self.port.incoming_data_reset().await?;
            }
            Packet::Control(C::DataResetComplete) if self.port.can_reset_data() => {
                return Err(Fault::Protocol);
            }
            Packet::Control(C::PrSwap) if self.ready.source.mode() == Mode::Epr => {
                self.port.link.control(C::Reject, Normal).await?
            }
            Packet::Control(C::PrSwap) if S::DUAL_ROLE => {
                let decision = self.source.accept_swap(&mut *self.port.host.policy);
                if self.port.incoming_power_swap(decision).await? {
                    return self.leave().await;
                }
            }
            Packet::Data(D::EprMode, words) => match epr_action(words.as_slice()) {
                Some(Action::Exit) if self.ready.source.mode() == Mode::Epr => {
                    return Ok(self.exit());
                }
                Some(Action::Invalid(_)) => {}
                _ if self.config.epr.is_empty() => self.port.unsupported().await?,
                _ => return Err(Fault::Protocol),
            },
            Packet::Extended(X::ExtendedControl)
                if (self.port.link.block()).starts_with(&Ec::EprGetSourceCap.to_bytes()) =>
            {
                let policy = &mut *self.port.host.policy;
                match self.source.epr_capabilities(policy) {
                    Some((block, len)) => {
                        self.port
                            .extended(X::EprSourceCapabilities, &block[..len])
                            .await?
                    }
                    None => self.port.unsupported().await?,
                }
            }
            Packet::Extended(X::ExtendedControl) if !self.config.epr.is_empty() => {
                let block = self.port.link.block();
                if block.starts_with(&Ec::EprGetSinkCap.to_bytes()) {
                    let (block, len) = self.config.epr_block();
                    self.port
                        .extended(X::EprSinkCapabilities, &block[..len])
                        .await?;
                } else if block.starts_with(&Ec::EprKeepAliveAck.to_bytes()) {
                    // Supported but unexpected in Ready (Table 7.1).
                    return Err(Fault::Protocol);
                } else {
                    self.port.unsupported().await?;
                }
            }
            Packet::Data(D::Alert, words) => {
                let alert = Alert(words.as_slice()[0]);
                if alert.update_discovery() {
                    self.port.link.discovery.phase = Phase::Identity;
                }
                self.event(Event::Alert(alert))
            }
            Packet::Data(D::Bist, words) => {
                if matches!(self.ready.active.pdo(), SourcePdo::Fixed(p) if p.is_vsafe5v()) {
                    self.port.bist(words.as_slice()[0] >> 28).await?;
                }
            }
            // The late answer to a vendor message, a payload or an Alert.
            Packet::Control(C::NotSupported) if self.port.link.revision() == SpecRevision::Rev3 => {
                self.event(Event::NotSupported);
                return Ok(self.deferred());
            }
            Packet::Control(C::Accept | C::Wait | C::Reject | C::PsRdy)
            | Packet::Data(D::SinkCapabilities, _) => return Err(Fault::Protocol),
            Packet::Data(D::SourceInfo | D::Revision | D::BatteryStatus, _)
            | Packet::Extended(
                X::Status
                | X::PpsStatus
                | X::SourceCapabilitiesExtended
                | X::SinkCapabilitiesExtended
                | X::EprSinkCapabilities
                | X::BatteryCapabilities
                | X::ManufacturerInfo
                | X::CountryCodes
                | X::CountryInfo,
            ) if self.port.link.revision() == SpecRevision::Rev3 => return Err(Fault::Protocol),
            _ => self.port.unsupported().await?,
        }
        Ok(State::Ready)
    }

    async fn recover(
        &mut self,
        state: State,
        mut fault: Fault<P::Error>,
    ) -> Result<State, Error<P::Error>> {
        // Soft_Reset is welcome in any state, but nothing else is (§10.4.2).
        if self.port.link.in_fast_swap() && matches!(fault, Fault::Protocol | Fault::Discarded) {
            return Ok(State::Leaving(Handover::Failed));
        }
        let received = match fault {
            Fault::SoftReceived(revision) => Some(revision),
            _ => None,
        };
        if received.is_some()
            || (!matches!(state, State::Recovering(..))
                && matches!(
                    fault,
                    Fault::Protocol | Fault::Unacknowledged | Fault::Timeout | Fault::Discarded
                ))
        {
            self.event(Event::SoftReset);
            match self.port.soft_reset(received).await {
                Ok(()) => {
                    let (mode, previous) = self.contract(state);
                    return Ok(State::Recovering(mode, previous));
                }
                Err(e) => fault = e.escalate(),
            }
        }
        if S::DUAL_ROLE && matches!(fault, Fault::FastRoleSwap) {
            // The PHY has stopped watching by itself.
            return Ok(State::Leaving(self.port.fast_swap()));
        }
        // Without an offer there was no Request: VBUS is still at default 5 V.
        let mut may_ignore_reset = false;
        match fault {
            Fault::Phy(e) => return Err(Error::Phy(e)),
            Fault::DataRoleConflict => return Err(Error::DataRoleConflict),
            Fault::DataResetFailed => return Err(Error::DataResetFailed),
            Fault::HardReceived => {}
            _ => {
                // The limit is for silence, not for local requests (§9.2.4.8).
                let requested = matches!(fault, Fault::HardRequested);
                if self.resets > HARD_RESET_RETRIES && !requested {
                    return Err(Error::NoResponse);
                }
                self.resets = self.resets.saturating_add(1);
                match self.port.link.phy.transmit_hard_reset().await {
                    Ok(()) | Err(TxError::HardReset) => {}
                    Err(TxError::FastRoleSwap) if self.port.link.data_reset => {
                        return Err(Error::DataResetFailed);
                    }
                    // The signal was faster, and the contract still stands (§9.2.20.6.1).
                    Err(TxError::FastRoleSwap) if S::DUAL_ROLE => {
                        return Ok(State::Leaving(self.port.fast_swap()));
                    }
                    Err(TxError::Phy(e)) => return Err(Error::Phy(e)),
                    Err(_) => return Err(Error::HardResetFailed),
                }
                may_ignore_reset = !self.port.link.negotiated();
            }
        }
        self.event(Event::HardReset);
        if let Err(Fault::Phy(e)) = self.disarm().await {
            return Err(Error::Phy(e));
        }
        let vconn = self.port.link.cable.is_some();
        if let Err(Fault::Phy(e)) = self.port.hard_reset().await {
            return Err(Error::Phy(e));
        }
        if vconn {
            // The PHY has done that, unless VCONN was just coming on.
            match self.port.link.cut_vconn().await {
                Ok(()) => {}
                Err(TxError::Phy(e)) => return Err(Error::Phy(e)),
                Err(_) => return Err(Error::HardResetFailed),
            }
        }
        self.was_reset = true;
        match with_timeout(timers::VBUS_OFF, self.port.link.phy.wait_for_vbus(false)).await {
            Ok(result) => result.map_err(Error::Phy)?,
            // A supply without PD ignores the reset, and a PD source can miss
            // it. Wait again on the uninterrupted 5 V until retries run out.
            Err(_) if may_ignore_reset => {
                self.port.link.drop_overdue();
                return Ok(State::Startup);
            }
            Err(_) => return Err(Error::VbusTimeout),
        }
        if let Err(Fault::Phy(e)) = self.port.link.discard_for(timers::DISCARD).await {
            return Err(Error::Phy(e));
        }
        with_timeout(timers::VBUS_ON, self.port.link.phy.wait_for_vbus(true))
            .await
            .map_err(|_| Error::VbusTimeout)?
            .map_err(Error::Phy)?;
        Ok(State::Startup)
    }
}

fn epr_action(words: &[u32]) -> Option<Action> {
    let [word] = words else { return None };
    Some(EprModeObject(*word).action())
}
