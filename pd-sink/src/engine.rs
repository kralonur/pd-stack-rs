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
    Kept, MAX_PDOS, Packet, Phase, Query, Receive, Response, Start, epr_pdos,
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
    let mut connection = Connection::new(phy, Roles::SINK);
    match serve(
        &mut connection,
        policy,
        &mut SinkOnly,
        setup,
        Start::Attached,
    )
    .await
    {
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
pub(crate) async fn serve<P: SinkPhy, Dpm: Policy, S: SourceHalf<Dpm>>(
    connection: &mut Connection<'_, P>,
    policy: &mut Dpm,
    source: &mut S,
    setup: Setup<'_>,
    start: Start,
) -> Result<Handover, Error<P::Error>> {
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
        port: Exchange::new(connection, host),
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
        mode: Mode::Spr,
        offer: Capabilities::NONE,
        active: None,
        retry: None,
        task: Task::Maintain,
    };
    let mut state = match start {
        Start::Attached => State::Startup,
        Start::Swapped => State::Waiting,
        Start::HardReset { received } => {
            let fault = if received {
                Fault::HardReceived
            } else {
                Fault::HardRequested
            };
            engine.recover(false, fault).await?
        }
    };
    loop {
        if let State::Leaving(handover) = state {
            if let Some(command) = engine.port.queued.take() {
                engine.port.refuse(command);
            }
            return Ok(handover);
        }
        // An exchange that was cut off leaves a due retry as it was.
        let retry = engine.retry;
        engine.port.link.contract = match (engine.mode, engine.active) {
            (_, None) => Contract::Default,
            (Mode::Spr, Some(_)) => Contract::Spr,
            // EPR mode always starts with an existing SPR contract.
            (Mode::Epr, Some(active)) => Contract::Epr {
                epr_object: !active.spr_object(),
            },
        };
        let recovering = matches!(state, State::Recovering);
        let established = !matches!(state, State::Startup | State::Waiting) && !recovering;
        // Has an exchange of this port failed, or one that the source started?
        let mut ours = matches!(state, State::Busy);
        let mut plug = engine.task.plug().filter(|_| ours);
        let mut result = match state {
            State::Startup | State::Waiting | State::Recovering => engine.wait_caps(state).await,
            State::Ready => engine.ready().await,
            State::Starting => engine.prepare().await,
            State::Busy => engine.initiate().await,
            State::Serve(_) | State::Leaving(_) => Ok(state),
        };
        // Every message is served here, wherever it came from.
        loop {
            let kept = match result {
                Ok(State::Serve(kept)) => kept,
                // The chunk state machines pass intervening SOP traffic back to the PE.
                Err(Fault::Intervening(kept)) => {
                    engine.event(Event::Interrupted);
                    // A different message cannot replace an incomplete EPR
                    // advertisement or restart SinkWaitCapTimer (§9.2.4.3).
                    if !established {
                        result = Err(Fault::Protocol);
                        break;
                    }
                    engine.retry = retry;
                    ours = false;
                    kept
                }
                Err(Fault::Displaced(kept)) if ours => {
                    engine.displaced();
                    ours = false;
                    kept
                }
                Err(Fault::Discarded) if ours => {
                    engine.displaced();
                    ours = false;
                    result = engine.read_displacing().await;
                    continue;
                }
                Err(Fault::Deferred) if ours => {
                    ours = false;
                    result = engine.deferred_by_source().await;
                    continue;
                }
                Err(Fault::CableProtocol) => match plug.take() {
                    Some(plug) => {
                        result = engine.recover_plug(plug).await;
                        continue;
                    }
                    None => break,
                },
                _ => break,
            };
            plug = None;
            result = engine.serve_kept(kept).await;
        }
        state = match result {
            Ok(next) => next,
            Err(fault) => engine.recover(recovering, fault).await?,
        };
    }
}

struct Engine<'c, 'a, P, Dpm: Policy, S> {
    port: Exchange<'a, 'c, P, Local<'a, Dpm>>,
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
    // The rest is what every step needs to know. It lives here because passing
    // it on costs a lot of code.
    /// The mode of the next offer, and in [`State::Ready`] of the last one.
    mode: Mode,
    /// Only complete in [`State::Ready`]: a new one may still be refused.
    offer: Capabilities,
    /// The Explicit Contract.
    active: Option<Request>,
    /// Repeat this Request, to which the source has said Wait.
    retry: Option<Request>,
    /// What [`Engine::initiate`] is doing.
    task: Task,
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

    /// The plug that this is about.
    fn plug(self) -> Option<CablePlug> {
        match self.command()? {
            Command::Mode(mode) => mode.plug(),
            Command::EnterUsb(target, _) | Command::SendPayload(target, _) => target.plug(),
            command => (command.query())
                .filter(|query| query.target() == Some(DiscoveryTarget::Cable))
                .map(Query::plug),
        }
    }
}

enum State {
    /// VBUS just became present at attach or after Hard Reset.
    Startup,
    Waiting,
    /// Waiting for capabilities after Soft_Reset. A further protocol error
    /// before the negotiation completes requires Hard Reset (§7.1.1).
    Recovering,
    Ready,
    /// With [`Engine::task`].
    Starting,
    Busy,
    /// A message of the source comes first. Only from an Explicit Contract.
    Serve(Kept),
    /// Hand the connection over to the other half of a dual-role port.
    Leaving(Handover),
}

/// Which capabilities to ask for.
#[derive(Clone, Copy)]
enum Offer {
    /// Those of the current mode, for a new negotiation.
    Fresh,
    /// The others are only information.
    Spr,
    Epr,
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

impl<P: SinkPhy, Dpm: Policy, S: SourceHalf<Dpm>> Engine<'_, '_, P, Dpm, S> {
    fn event(&mut self, event: Event) {
        self.port.host.policy.event(event);
    }

    /// Does the contract permit this command?
    fn allows(&self, command: &Command) -> bool {
        let Some(active) = self.active else {
            return false;
        };
        match *command {
            Command::Request(request) => {
                self.rejections.allows(request)
                    && self.offer.contains(request)
                    && request.valid_step_from(active)
            }
            Command::GetSprOffer => self.mode == Mode::Epr,
            Command::GetEprOffer => {
                self.mode == Mode::Spr && active.rdo().flags().epr_capable
            }
            Command::EnterEpr => {
                self.mode == Mode::Spr
                    && self.offer.epr_capable()
                    && active.rdo().flags().epr_capable
            }
            Command::ExitEpr => self.mode == Mode::Epr && active.spr_object(),
            Command::GetPpsStatus => matches!(active.pdo(), SourcePdo::Pps(_)),
            Command::SwapPowerRole => self.mode == Mode::Spr,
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
            | Command::SwapVconn => self.offer.revision() == SpecRevision::Rev3,
        }
    }

    fn deferred(&mut self) -> State {
        self.port.link.ams_after = Instant::now() + timers::REPEAT;
        State::Ready
    }

    async fn wait_caps(&mut self, state: State) -> Result<State, Fault<P::Error>> {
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
        let frame = if self.active.is_none() && (patient || !self.was_reset) {
            self.initial_frame(until, !patient).await?
        } else {
            self.port.required_frame(until, Receive::Sop).await?
        };
        let packet = match frame {
            Frame::Complete(packet) => packet,
            Frame::More(X::EprSourceCapabilities, _) if self.mode == Mode::Epr => {
                self.port.complete(frame, Some(until)).await?
            }
            _ => return Err(Fault::Protocol),
        };
        self.evaluate(packet).await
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

    async fn evaluate(&mut self, packet: Packet) -> Result<State, Fault<P::Error>> {
        let mut raw = [0; MAX_PDOS];
        match (self.mode, packet) {
            (Mode::Spr, Packet::Data(D::SourceCapabilities)) => {
                let pdos = self.port.link.words();
                raw[..pdos.len()].copy_from_slice(pdos);
            }
            (Mode::Epr, Packet::Extended(X::EprSourceCapabilities)) => {
                raw = epr_pdos(self.port.link.block()).ok_or(Fault::Protocol)?;
            }
            _ => return Err(Fault::Protocol),
        }
        self.offer = Capabilities::new(
            self.mode,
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
            .select(&self.offer)
            .filter(|r| self.offer.contains(*r) && self.active.is_none_or(|p| r.valid_step_from(p)))
            .or_else(|| self.offer.fallback(self.first))
            .ok_or(Fault::HardRequired)?;
        // This Request answers a new source AMS (§9.2.4.4–5). Don't wait
        // out a local retry timer and miss tReceiverResponse.
        self.negotiate(request, Normal)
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
        request: Request,
        mode: TxMode,
    ) -> Result<State, Fault<P::Error>> {
        let rdo = request.rdo().0;
        // Echo the exact advertised word, including reserved bits (§7.30.3).
        let echo = [rdo, request.pdo().raw()];
        let (kind, objects) = match self.mode {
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
        self.port
            .link
            .unchunked
            .get_or_insert(self.offer.unchunked());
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
                let duration = match self.mode {
                    Mode::Spr => timers::SPR_TRANSITION,
                    Mode::Epr => timers::EPR_TRANSITION,
                };
                let deadline = self.port.link.last_sop + duration;
                self.event(Event::Transition {
                    request,
                    standby: request.standby_from(self.active, self.offer.revision()),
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
                if self.active.is_none()
                    && S::DUAL_ROLE
                    && P::FAST_ROLE_SWAP
                    && self.offer.dual_role_power()
                    && self.offer.revision() == SpecRevision::Rev3
                {
                    self.fast_swap = FastSwap::Ask;
                }
                self.active = Some(request);
                self.retry = None;
                Ok(State::Ready)
            }
            Ok(c @ (C::Wait | C::Reject)) => {
                // Start the local holdoff even before the first contract. A
                // new offer cancels the retry, not the minimum interval.
                self.port.link.ams_after = self.port.link.last_sop + timers::REPEAT;
                let wait = c == C::Wait;
                self.event(if wait { Event::Wait } else { Event::Rejected });
                let Some(active) = self.active else {
                    self.refused = self.refused.saturating_add(1);
                    return Ok(State::Waiting);
                };
                if !wait && self.mode == Mode::Epr && active.mode() != Mode::Epr {
                    return Err(Fault::HardRequired);
                }
                if !wait && self.offer.revision() == SpecRevision::Rev3 {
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
                self.retry =
                    (wait && self.port.host.policy.retry_after_wait(request)).then_some(request);
                Ok(State::Ready)
            }
            Err(e) => Err(e),
            _ => Err(Fault::Protocol),
        }
    }

    /// Respond to source traffic even during tSinkRequest or while Rp is SinkTxNG.
    async fn ready(&mut self) -> Result<State, Fault<P::Error>> {
        let keep_alive = |engine: &Self| {
            (engine.mode == Mode::Epr).then(|| engine.port.link.last_sop + timers::KEEP_ALIVE)
        };
        let ams_after = self.port.link.ams_after;
        if self.retry.is_some() || Instant::now() < ams_after {
            // If it was the plug that refused, the source may wait for a sign of
            // life before that.
            let until = keep_alive(self).map_or(ams_after, |at| at.min(ams_after));
            match self.port.wait_idle(until).await {
                Err(Fault::Timeout) => {}
                frame => return self.serve(frame?),
            }
            if Instant::now() < ams_after {
                return self.start(Task::Maintain);
            }
            if let Some(request) = self.retry {
                return self.start(Task::Retry(request));
            }
        }
        let maintain = if let Some(at) = keep_alive(self) {
            Some(at)
        } else if self
            .active
            .is_some_and(|a| matches!(a.pdo(), SourcePdo::Pps(_)))
        {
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
                Either3::First(frame) => return self.serve(frame?),
                Either3::Second(()) => {
                    // Keeping the contract alive comes first.
                    let now = Instant::now();
                    let task = if maintain.is_some_and(|at| now >= at) {
                        Task::Maintain
                    } else {
                        Task::FastSwap
                    };
                    return self.start(task);
                }
                Either3::Third(command) if self.allows(&command) && self.can_ask(&command) => {
                    return self.start(Task::Command(command));
                }
                Either3::Third(command) => self.port.refuse(command),
            }
        }
    }

    fn start(&mut self, task: Task) -> Result<State, Fault<P::Error>> {
        self.task = task;
        Ok(State::Starting)
    }

    fn serve(&mut self, frame: Frame) -> Result<State, Fault<P::Error>> {
        Ok(State::Serve(self.port.link.keep(frame)))
    }

    /// Get permission for [`Self::task`].
    async fn prepare(&mut self) -> Result<State, Fault<P::Error>> {
        let task = self.task;
        if let Task::Command(Command::HardReset) = task {
            return Err(Fault::HardRequested);
        }
        if let Task::Command(Command::DiscoverCable) = task {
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
        let permitted = self.arbitrate().await;
        if let Ok(true) = permitted {
            return Ok(State::Busy);
        }
        if let Task::Retry(_) = task {
            self.retry = None;
        }
        match permitted {
            Ok(_) => Ok(State::Ready),
            Err(Fault::Intervening(kept)) => {
                self.displaced();
                Ok(State::Serve(kept))
            }
            Err(fault) => {
                self.failed();
                Err(fault)
            }
        }
    }

    async fn initiate(&mut self) -> Result<State, Fault<P::Error>> {
        let task = self.task;
        if let Task::Retry(_) = task {
            self.retry = None;
        }
        if let Some(plug) = task.plug()
            && !self.prepare_plug(plug).await?
        {
            return Ok(State::Ready);
        }
        match task {
            // A rejected change may have reassigned the position of the active
            // PPS object.
            Task::Maintain if self.mode == Mode::Epr => self.keep_alive().await,
            Task::Maintain => match self.active {
                Some(active) if self.allows(&Command::Request(active)) => {
                    self.negotiate(active, StartAms).await
                }
                _ => self.query(Offer::Fresh).await,
            },
            Task::FastSwap => self.prepare_fast_swap().await,
            Task::Command(Command::SendAlert(alert)) => self.send_alert(alert).await,
            Task::Command(
                command @ (Command::SwapVconn | Command::SwapDataRole | Command::SwapPowerRole),
            ) => self.swap(command).await,
            Task::Command(Command::Mode(_) | Command::EnterUsb(..) | Command::SendPayload(..)) => {
                self.command_usb().await
            }
            Task::Command(Command::ResetData) => match self.port.reset_data(StartAms).await {
                Ok(true) => Ok(State::Ready),
                Ok(false) => {
                    self.event(Event::NotSupported);
                    Ok(self.deferred())
                }
                Err(fault) => Err(fault),
            },
            Task::Retry(request) | Task::Command(Command::Request(request)) => {
                self.negotiate(request, StartAms).await
            }
            Task::Command(Command::EnterEpr) => self.enter().await,
            Task::Command(Command::ExitEpr) => self
                .port
                .link
                .data(D::EprMode, &[EprModeObject::new(Action::Exit).0], StartAms)
                .await
                .map(|()| self.exit()),
            Task::Command(Command::GetSprOffer) => self.query(Offer::Spr).await,
            Task::Command(Command::GetEprOffer) => self.query(Offer::Epr).await,
            Task::Command(command) => match command.query() {
                Some(query) => self.ask(query).await,
                None => self.query(Offer::Fresh).await,
            },
        }
    }

    /// Rp changed after arbitration. Periodic work stays due, but don't spin on a
    /// PHY that repeatedly declines submission.
    async fn deferred_by_source(&mut self) -> Result<State, Fault<P::Error>> {
        self.defer();
        if let Task::Maintain | Task::FastSwap = self.task {
            match self.port.wait_idle(Instant::now() + timers::CHECK_RP).await {
                Err(Fault::Timeout) => {}
                frame => return Err(Fault::Intervening(self.port.link.keep(frame?))),
            }
        }
        Ok(State::Ready)
    }

    /// The PHY retained the incoming frame that displaced our message. Read it
    /// before the policy can repeat its command: the driver may need a moment, and
    /// discards everything until then.
    async fn read_displacing(&mut self) -> Result<State, Fault<P::Error>> {
        let until = Instant::now() + timers::EARLY_ANSWER;
        match self.port.wait_frame(until, Receive::Sop).await {
            Err(Fault::Timeout) => Ok(State::Ready),
            frame => self.serve(frame?),
        }
    }

    /// An incoming message was faster. Only a retry is repeated later.
    fn displaced(&mut self) {
        match self.task {
            Task::Retry(request) => self.retry = Some(request),
            _ => self.interrupted(),
        }
    }

    /// This command was not sent and won't be replayed.
    fn interrupted(&mut self) {
        self.event(Event::Interrupted);
        self.failed();
    }

    fn failed(&mut self) {
        // A Request promises nothing.
        if let Task::Command(command) = &self.task {
            self.port.failed(command);
        }
    }

    fn defer(&mut self) {
        // Don't strand a policy command behind blocked maintenance.
        if let Some(cmd) = self.task.command().or_else(|| self.port.queued.take()) {
            self.event(Event::Deferred(cmd));
        }
    }

    /// Only a new AMS needs permission. Defer before submitting a frame to
    /// the protocol layer; unlike a discard, this consumes no MessageID.
    async fn arbitrate(&mut self) -> Result<bool, Fault<P::Error>> {
        if self.port.link.revision() == SpecRevision::Rev2 {
            return Ok(true);
        }
        let deadline = Instant::now() + timers::ARBITRATION_WAIT;
        while !self.port.link.phy.sink_tx_ok().await.map_err(Fault::Phy)? {
            let now = Instant::now();
            if now >= deadline {
                self.defer();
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
    fn timed_out(&mut self, late: Option<Kept>) -> Result<State, Fault<P::Error>> {
        self.event(Event::QueryTimeout);
        let Some(kept) = late else {
            return Ok(State::Ready);
        };
        match self.port.link.kept(&kept) {
            Frame::Complete(Packet::Extended(X::EprSourceCapabilities))
            | Frame::More(X::EprSourceCapabilities, _)
                if self.mode == Mode::Spr =>
            {
                Ok(State::Ready)
            }
            _ => Ok(State::Serve(kept)),
        }
    }

    /// Queries whose answer never changes the contract.
    async fn ask(&mut self, query: Query) -> Result<State, Fault<P::Error>> {
        let answer = match query.target() {
            None => self.port.ask(query, StartAms).await?,
            Some(DiscoveryTarget::Partner) => self.port.ask_partner(query, StartAms).await?,
            Some(DiscoveryTarget::Cable) => self.port.ask_cable(query, StartAms).await?,
        };
        let event = match answer {
            Answer::Got(reply) => reply.into(),
            Answer::Timeout(late) => return self.timed_out(late),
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
    async fn prepare_plug(&mut self, plug: CablePlug) -> Result<bool, Fault<P::Error>> {
        if (self.port.link.cable.as_ref()).is_some_and(|c| c.synced(plug)) {
            return Ok(true);
        }
        let synced = self.sync_cable(plug, StartAms).await;
        if !synced.map_err(|fault| self.dropped(fault))? {
            self.interrupted();
            return Ok(false);
        }
        // Every query starts a separate AMS, even on SOP′.
        let permitted = self.arbitrate().await;
        permitted.map_err(|fault| self.dropped(fault))
    }

    /// Unless the main loop deals with a command that it could not even start.
    fn dropped(&mut self, fault: Fault<P::Error>) -> Fault<P::Error> {
        if !fault.unsent() {
            self.failed();
        }
        fault
    }

    /// What the partner or a plug is to do with the USB pins, and payloads.
    async fn command_usb(&mut self) -> Result<State, Fault<P::Error>> {
        let done = match self.task {
            Task::Command(Command::Mode(mode)) => self.port.command_mode(mode, StartAms).await?,
            Task::Command(Command::EnterUsb(target, request)) => {
                self.port.enter_usb(target, request, StartAms).await?
            }
            Task::Command(Command::SendPayload(target, kind)) => {
                self.port.send_payload(target, kind, StartAms).await?
            }
            _ => true,
        };
        Ok(if done { State::Ready } else { self.deferred() })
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
            Err(Fault::Intervening(kept)) => Ok(State::Serve(kept)),
            Err(Fault::Discarded) => self.read_displacing().await,
            Err(fault) => Err(fault),
        }
    }

    /// Source capabilities, evaluated or only inspected.
    async fn query(&mut self, offer: Offer) -> Result<State, Fault<P::Error>> {
        let epr = match offer {
            Offer::Fresh => self.mode == Mode::Epr,
            Offer::Spr => false,
            Offer::Epr => true,
        };
        if epr {
            self.port
                .link
                .extended_control(Ec::EprGetSourceCap, StartAms)
                .await?;
        } else {
            self.port.link.control(C::GetSourceCap, StartAms).await?;
            // With a withdrawn or rejected PPS setting, this query is
            // maintenance. Avoid a busy loop if the source never replies.
            if matches!(offer, Offer::Fresh)
                && !(self.active).is_some_and(|a| self.allows(&Command::Request(a)))
            {
                self.pps_due = self.port.link.last_sop + timers::PPS_REFRESH;
            }
        }
        let expected = if let Offer::Spr = offer {
            Receive::SprOffer(self.port.link.response_deadline())
        } else {
            Receive::Answer
        };
        // Only EPR_Get_Source_Cap permits Reject here (Table 7.4).
        let block = epr.then_some(X::EprSourceCapabilities);
        let packet = match self.port.answer(expected, block, epr).await? {
            Answer::Got(packet) => packet,
            Answer::Timeout(late) => return self.timed_out(late),
            Answer::Rejected => {
                self.event(Event::Rejected);
                return Ok(self.deferred());
            }
            Answer::NotSupported => {
                self.event(Event::NotSupported);
                return Ok(self.deferred());
            }
        };
        let event = match (offer, packet) {
            (Offer::Fresh, packet) => return self.evaluate(packet).await,
            (Offer::Spr, Packet::Data(D::SourceCapabilities)) => {
                Event::SprOffer(self.port.link.objects())
            }
            (Offer::Epr, Packet::Extended(X::EprSourceCapabilities)) => {
                Event::EprOffer(epr_pdos(self.port.link.block()).ok_or(Fault::Protocol)?)
            }
            _ => return Err(Fault::Protocol),
        };
        self.event(event);
        Ok(State::Ready)
    }

    /// Ask for a role swap.
    async fn swap(&mut self, command: Command) -> Result<State, Fault<P::Error>> {
        let answer = match command {
            Command::SwapVconn => self.port.swap_vconn(StartAms).await?,
            Command::SwapDataRole => self.port.swap_data(StartAms).await?,
            _ => self.port.swap_power(StartAms).await?,
        };
        let refusal = match answer {
            Answer::Got(true) if matches!(command, Command::SwapPowerRole) => {
                return self.leave().await;
            }
            Answer::Got(true) => return Ok(State::Ready),
            Answer::Got(false) => Event::Wait,
            Answer::Rejected => Event::Rejected,
            Answer::NotSupported => Event::NotSupported,
            Answer::Timeout(None) => Event::QueryTimeout,
            Answer::Timeout(late) => return self.timed_out(late),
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
                    return Ok(State::Serve(kept));
                }
            }
            return Ok(State::Ready);
        }
        let result = self.ask(Query::SinkCapabilities).await;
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

    async fn incoming_vconn(&mut self) -> Result<Response, Fault<P::Error>> {
        let relinquishing = self.port.link.vconn;
        if !P::VCONN_SWAP {
            // Data Reset obliges a port to give a proper answer (Table 7.4).
            return Ok(if self.port.can_reset_data() {
                Response::Control(C::Reject)
            } else {
                Response::Unsupported
            });
        }
        if !relinquishing {
            if self.port.link.revision() != SpecRevision::Rev3 {
                return Ok(Response::Unsupported);
            }
            if self.port.link.no_vconn || !self.port.host.policy.accept_vconn_swap() {
                return Ok(Response::Control(C::Reject));
            }
        }
        self.port.incoming_vconn_swap().await?;
        Ok(Response::None)
    }

    fn can_ask(&self, command: &Command) -> bool {
        match command.query() {
            Some(query) => self.port.can_ask(query),
            None => match *command {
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
            Packet::Data(D::EprMode)
                if epr_action(self.port.link.words()) == Some(Action::EnterAcknowledged) => {}
            _ => return Err(Fault::Protocol),
        }
        loop {
            // A VCONN handoff does not restart SinkEPREnterTimer (§9.2.27.2.1).
            match self.port.packet_response(deadline).await? {
                Packet::Control(C::VconnSwap) => {
                    let response = self.incoming_vconn().await.map_err(Fault::during_ams)?;
                    (self.port.answer_with(response).await).map_err(Fault::during_ams)?
                }
                Packet::Data(D::EprMode) => match epr_action(self.port.link.words()) {
                    Some(Action::EnterSucceeded) => {
                        self.event(Event::EnteredEpr);
                        self.mode = Mode::Epr;
                        return Ok(State::Waiting);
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
        self.mode = Mode::Spr;
        self.active = self.active.map(Request::after_epr_exit);
        State::Waiting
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
        self.incoming(self.port.link.kept(&kept)).await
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
            self.retry = None;
        }
        let Some(packet) = self.port.respond(packet).await? else {
            return Ok(State::Ready);
        };
        let response = match packet {
            Packet::Data(D::SourceCapabilities) | Packet::Extended(X::EprSourceCapabilities) => {
                return self.evaluate(packet).await;
            }
            Packet::Control(C::GetSinkCap) => {
                let words = self.config.capabilities(self.port.link.revision());
                Response::Data(D::SinkCapabilities, words)
            }
            // What this port could supply, for information (§7.17).
            Packet::Control(C::GetSourceCap) if S::DUAL_ROLE => {
                let revision = self.port.link.revision();
                let policy = &mut *self.port.host.policy;
                let words = self.source.capabilities(policy, revision);
                Response::Data(D::SourceCapabilities, words)
            }
            Packet::Control(C::GetSourceCapExtended)
                if S::DUAL_ROLE && self.port.link.revision() == SpecRevision::Rev3 =>
            {
                let block = self.source.capabilities_extended();
                Response::extended(X::SourceCapabilitiesExtended, &block)
            }
            Packet::Control(C::GetSourceInfo)
                if S::DUAL_ROLE && self.port.link.revision() == SpecRevision::Rev3 =>
            {
                let words = self.source.info(&mut *self.port.host.policy);
                Response::Data(D::SourceInfo, words)
            }
            Packet::Control(C::GetSinkCapExtended)
                if self.port.link.revision() == SpecRevision::Rev3 =>
            {
                Response::extended(X::SinkCapabilitiesExtended, &self.config.extended_block())
            }
            Packet::Control(C::VconnSwap) => self.incoming_vconn().await?,
            Packet::Control(C::DrSwap) => self.port.incoming_data_swap().await?,
            Packet::Control(C::DataReset) if self.port.can_reset_data() => {
                self.port.incoming_data_reset().await?;
                Response::None
            }
            Packet::Control(C::DataResetComplete) if self.port.can_reset_data() => {
                return Err(Fault::Protocol);
            }
            Packet::Control(C::PrSwap) if self.mode == Mode::Epr => Response::Control(C::Reject),
            Packet::Control(C::PrSwap) if S::DUAL_ROLE => {
                let decision = self.source.accept_swap(&mut *self.port.host.policy);
                if self.port.incoming_power_swap(decision).await? {
                    return self.leave().await;
                }
                Response::None
            }
            Packet::Data(D::EprMode) => match epr_action(self.port.link.words()) {
                Some(Action::Exit) if self.mode == Mode::Epr => {
                    return Ok(self.exit());
                }
                Some(Action::Invalid(_)) => Response::None,
                _ if self.config.epr.is_empty() => Response::Unsupported,
                _ => return Err(Fault::Protocol),
            },
            Packet::Extended(X::ExtendedControl)
                if (self.port.link.block()).starts_with(&Ec::EprGetSourceCap.to_bytes()) =>
            {
                let policy = &mut *self.port.host.policy;
                match self.source.epr_capabilities(policy) {
                    Some(block) => Response::Extended(X::EprSourceCapabilities, block),
                    None => Response::Unsupported,
                }
            }
            Packet::Extended(X::ExtendedControl) if !self.config.epr.is_empty() => {
                let block = self.port.link.block();
                if block.starts_with(&Ec::EprGetSinkCap.to_bytes()) {
                    Response::Extended(X::EprSinkCapabilities, self.config.epr_block())
                } else if block.starts_with(&Ec::EprKeepAliveAck.to_bytes()) {
                    // Supported but unexpected in Ready (Table 7.1).
                    return Err(Fault::Protocol);
                } else {
                    Response::Unsupported
                }
            }
            Packet::Data(D::Alert) => {
                let alert = Alert(self.port.link.words()[0]);
                if alert.update_discovery() {
                    self.port.link.discovery.phase = Phase::Identity;
                }
                self.event(Event::Alert(alert));
                Response::None
            }
            Packet::Data(D::Bist) => {
                if self
                    .active
                    .is_some_and(|a| matches!(a.pdo(), SourcePdo::Fixed(p) if p.is_vsafe5v()))
                {
                    self.port.bist(self.port.link.words()[0] >> 28).await?;
                }
                Response::None
            }
            // The late answer to a vendor message, a payload or an Alert.
            Packet::Control(C::NotSupported) if self.port.link.revision() == SpecRevision::Rev3 => {
                self.event(Event::NotSupported);
                return Ok(self.deferred());
            }
            Packet::Control(C::Accept | C::Wait | C::Reject | C::PsRdy)
            | Packet::Data(D::SinkCapabilities) => return Err(Fault::Protocol),
            Packet::Data(D::SourceInfo | D::Revision | D::BatteryStatus)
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
            _ => Response::Unsupported,
        };
        self.port.answer_with(response).await?;
        Ok(State::Ready)
    }

    async fn recover(
        &mut self,
        recovering: bool,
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
            || (!recovering
                && matches!(
                    fault,
                    Fault::Protocol | Fault::Unacknowledged | Fault::Timeout | Fault::Discarded
                ))
        {
            self.event(Event::SoftReset);
            match self.port.soft_reset(received).await {
                Ok(()) => return Ok(State::Recovering),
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
        self.mode = Mode::Spr;
        self.active = None;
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
