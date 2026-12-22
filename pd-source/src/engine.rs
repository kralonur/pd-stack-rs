//! Source policy engine (§9.2.3). Offering, waiting for a new offer and ready
//! are the idle states. Every other state is an async operation with a single
//! expected response or timer.

mod host;

use core::convert::Infallible;
use core::future::pending;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Instant, Timer, with_timeout};
use pd_message::SpecRevision;
use pd_message::country::CountryCodes;
use pd_message::epr_mode::{EnterFailure, EprModeAction as Action, EprModeObject};
use pd_message::extended::ExtendedControl as Ec;
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::pdo::SourcePdo;
use pd_message::rdo::Rdo;
use pd_message::status::{Alert, ManufacturerInfo, PpsStatus, SourceAlert, sink_modes};
use pd_message::units::{Milliamps, Millivolts};
use pd_message::vdm::{CableIdentity, PortIdentity, SvidModes};
use pd_phy::TxMode::Normal;
use pd_phy::{Roles, Rp, SourcePhy, TxError};
use pd_protocol::{
    Answer, Cable, Connection, Contract, DiscoveryTarget, Exchange, Fault, Frame, Handover, Kept,
    Packet, Phase, Receive, Response, Start,
};

use crate::dual::{Setup, SinkHalf, SourceOnly};
use crate::power::{Advertisement, CableLimit, Refusal, Terms};
use crate::{
    CableConnection, CablePlug, Command, Config, Decision, Error, Event, Mode, Offer, Policy,
    Query, Reply, Request, Supply, timers,
};
use host::Local;

/// nHardResetCount (Table 7.12).
const HARD_RESET_COUNT: u8 = 2;
/// nCapsCount: advertisements before the partner counts as having no PD.
const CAPS_COUNT: u8 = 50;
/// Acknowledged Discover Identity requests without a proper answer before the
/// engine tries Revision 2.0, and before it gives up.
const UNHEARD_REV3: u8 = 2;
const UNHEARD_LIMIT: u8 = 4;
/// Local policy: give up VCONN after so many swaps that failed.
const FAILED_SWAPS: u8 = 4;

/// Run from USB Type-C attach until detach (cancellation) or a terminal error.
/// Configure the PHY for [`Roles::SOURCE`] before calling this function.
pub async fn run<P: SourcePhy, S: Supply, Dpm: Policy>(
    phy: &mut P,
    supply: &mut S,
    policy: &mut Dpm,
    config: Config,
) -> Result<Infallible, Error<P::Error, S::Error>> {
    let setup = check::<P, Dpm>(policy, config, false).ok_or(Error::InvalidConfig)?;
    let mut connection = Connection::new(phy, Roles::SOURCE);
    let start = Start::Attached;
    match serve(
        &mut connection,
        supply,
        policy,
        &mut SourceOnly,
        setup,
        start,
    )
    .await
    {
        Err(error) => Err(error),
        Ok(_) => unreachable!("only a dual-role port changes its power role"),
    }
}

/// Reject a description that contradicts itself, the specification or the PHY.
pub(crate) fn check<P: SourcePhy, Dpm: Policy>(
    policy: &mut Dpm,
    config: Config,
    dual: bool,
) -> Option<Setup> {
    let offer = policy.offer();
    let manufacturer = ManufacturerInfo::new(
        config.extended.vid,
        config.extended.pid,
        policy.manufacturer_name(),
    )?;
    let identity = policy.identity();
    let countries = policy.country_info();
    if !config.validate(P::VCONN_SWAP)
        || (config.dual_role_data && !P::DATA_ROLE_SWAP)
        || config.dual_role_power != dual
        || !config.permits(&offer)
        || offer.no_power()
        || identity.is_some_and(|id| {
            !id.valid()
                || id.usb_communications() != config.usb_communications
                || config.dual_role_data && (id.ufp.is_none() || id.dfp.is_none())
        })
        || !SvidModes::valid(policy.modes())
        || identity.is_some_and(PortIdentity::alternate_modes) == policy.modes().is_empty()
        || (!countries.is_empty() && CountryCodes::new(countries).is_none())
        || config
            .extended
            .batteries()
            .any(|slot| !slot.hot_swappable() && !policy.battery(slot).status().present())
    {
        return None;
    }
    // USB4 ports support Data Reset (§7.1.2), and whoever does has to be able to
    // hand VCONN over (Table 7.4).
    let data_reset = policy.supports_data_reset();
    if identity.is_some_and(PortIdentity::usb4) && !data_reset || data_reset && !P::VCONN_SWAP {
        return None;
    }
    Some(Setup {
        config,
        offer,
        manufacturer,
        identity,
    })
}

/// One stretch as a source. It only ends without an error when a dual-role port
/// is about to become the sink.
pub(crate) async fn serve<P: SourcePhy, S: Supply, Dpm: Policy, N: SinkHalf<Dpm>>(
    connection: &mut Connection<'_, P>,
    supply: &mut S,
    policy: &mut Dpm,
    sink: &mut N,
    setup: Setup,
    start: Start,
) -> Result<Handover, Error<P::Error, S::Error>> {
    let config = setup.config;
    let link = &mut connection.link;
    // The last attachment may have ended with other roles.
    if start == Start::Attached && P::DATA_ROLE_SWAP {
        let roles = Roles::SOURCE;
        link.phy.set_roles(roles).await.map_err(Error::Phy)?;
    }
    link.epr = config.epr;
    let session = match start {
        Start::Swapped => Session::swapped(&config, link),
        _ => Session::new(&config),
    };
    let host = Local {
        policy,
        config,
        manufacturer: setup.manufacturer,
        identity: setup.identity,
        pps: false,
        fast_swap: sink.fast_swap(),
    };
    let mut engine = Engine {
        port: Exchange::new(connection, host),
        supply,
        sink,
        config,
        offer: setup.offer,
        session,
        was_connected: start != Start::Attached,
        resets: 0,
        no_response: None,
        task: Task::Advertise,
        within_ams: false,
    };
    let mut state = match start {
        Start::Attached => match engine.power_up().await? {
            Some(state) => state,
            None => engine.hard_reset(Instant::now()).await?,
        },
        Start::Swapped => State::Offering,
        Start::HardReset { received } => {
            let fault = if received {
                Fault::HardReceived
            } else {
                Fault::HardRequested
            };
            engine.recover(fault).await?
        }
    };
    loop {
        if let State::Leaving(handover) = state {
            if let Some(command) = engine.port.queued.take() {
                engine.port.refuse(command);
            }
            return Ok(handover);
        }
        engine.apply_contract();
        // Has an exchange of this port failed, or one that the sink started?
        let mut ours = matches!(state, State::Busy);
        engine.within_ams = false;
        let mut result = match state {
            State::Offering => engine.connect().await,
            State::Refused => engine.wait_offer().await,
            State::Ready => engine.ready().await,
            State::Starting => engine.prepare().await,
            State::Busy => engine.initiate().await,
            next => Ok(next),
        };
        // Every message is served here, and every offer made, whoever began.
        loop {
            result = match result {
                Ok(State::Serve(kept)) => {
                    let frame = engine.port.link.kept(&kept);
                    engine.incoming(frame).await
                }
                Ok(State::Advertise) => match engine.send_capabilities().await {
                    Ok(()) => Ok(State::Offered),
                    Err(fault) => Err(fault.into()),
                },
                Ok(State::Offered) => engine.await_request().await,
                Ok(State::Negotiate(packet)) => engine.negotiate(packet).await,
                // The chunk and discovery exchanges pass intervening SOP traffic back.
                Err(Stop::Fault(Fault::Intervening(kept))) => {
                    // §9.2.5.1.1: without an Explicit Contract this is an error.
                    if engine.session.active.is_none() {
                        result = Err(Fault::Protocol.into());
                        break;
                    }
                    engine.event(Event::Interrupted);
                    engine.within_ams = false;
                    ours = false;
                    Ok(State::Serve(kept))
                }
                Err(Stop::Fault(Fault::Displaced(kept))) if ours => {
                    engine.postpone();
                    engine.within_ams = false;
                    ours = false;
                    Ok(State::Serve(kept))
                }
                // An incoming frame displaced our first message; `receive` returns it.
                Err(Stop::Fault(Fault::Discarded)) if ours => {
                    engine.postpone();
                    engine.within_ams = false;
                    ours = false;
                    let waited = engine.quiet_until(Instant::now() + timers::RESPONSE).await;
                    engine.serve_or(waited, State::Ready)
                }
                _ => break,
            };
            if engine.within_ams {
                result = within_ams(result);
            }
        }
        if ours && result.is_ok() {
            engine.session.served = engine.port.link.last_sop;
        }
        state = match result {
            Ok(next) => next,
            Err(Stop::Fatal(error)) => return Err(error),
            Err(Stop::Fault(fault)) => engine.recover(fault).await?,
        };
    }
}

/// Why an operation ended early.
enum Stop<P, S> {
    Fault(Fault<P>),
    Fatal(Error<P, S>),
}

impl<P, S> From<Fault<P>> for Stop<P, S> {
    fn from(fault: Fault<P>) -> Self {
        Self::Fault(fault)
    }
}

type Outcome<P, S> = Result<State, Stop<P, S>>;

enum State {
    /// No contract: PE_SRC_Startup, _Send_Capabilities, _Discovery, _Disabled.
    Offering,
    /// No contract, and the last Request was refused: another copy of the same
    /// offer would only repeat that (PE_SRC_Wait_New_Capabilities).
    Refused,
    /// In an Explicit Contract.
    Ready,
    /// With [`Engine::task`].
    Starting,
    Busy,
    /// A message of the sink comes first.
    Serve(Kept),
    /// Send the present offer. A Request answers it (§§9.2.3.3–9.2.3.5).
    Advertise,
    Offered,
    Negotiate(Packet),
    /// Hand the connection over to the other half of a dual-role port.
    Leaving(Handover),
}

/// An AMS this port starts from Ready.
#[derive(Debug, Clone, Copy)]
enum Task {
    Advertise,
    LeaveEpr,
    SinkModes,
    Cable,
    /// Switch VCONN on after it has failed.
    PowerCable,
    /// Take VCONN back to discover the plug.
    Vconn,
    Command(Command),
}

/// Everything a Hard Reset forgets.
struct Session {
    mode: Mode,
    /// The Explicit Contract.
    active: Option<Request>,
    /// The last acknowledged advertisement.
    offered: Option<Advertisement>,
    rp: Rp,
    rp_since: Instant,
    /// Latest start of the first advertisement after VBUS came up.
    first_cap: Instant,
    /// Earliest start of an advertisement after a power role swap (§7.31.7.1).
    not_before: Instant,
    /// The partner used PD already, so it has to answer (§9.2.5.1.1).
    connected: bool,
    /// A Soft_Reset is not over until the next negotiation is. Another error
    /// before that requires Hard Reset (§7.1.1).
    recovering: bool,
    /// Advertise as soon as possible.
    advertise: bool,
    /// Advertise only if that would tell the sink something new.
    review: bool,
    /// Leave EPR Mode as soon as an SPR supply is in use.
    exiting: bool,
    /// The sink's answer to Get_Sink_Cap_Extended decides whether PPS and SPR
    /// AVS are worth offering (§§3.2.4, 3.2.5.2). Until then neither is.
    sink_modes: Option<u8>,
    /// Take VCONN to discover the plug, as soon as the rules allow it.
    reclaim: bool,
    failed_swaps: u8,
    limit: CableLimit,
    /// `limit` is final: discovered, or known without asking.
    rated: bool,
    /// Keep looking for the plug in the background.
    searching: bool,
    unheard: u8,
    /// Last message that reached the policy engine, for the PPS watchdog.
    /// Retries are filtered below it and do not count (§7.31.16.2).
    served: Instant,
}

impl Session {
    fn new(config: &Config) -> Self {
        let marked = config.cable == CableConnection::Marked;
        Self {
            mode: Mode::Spr,
            active: None,
            offered: None,
            rp: Rp::TypeC,
            rp_since: Instant::MIN,
            first_cap: Instant::MIN,
            not_before: Instant::MIN,
            connected: false,
            recovering: false,
            advertise: false,
            review: false,
            exiting: false,
            sink_modes: None,
            reclaim: false,
            failed_swaps: 0,
            limit: config.initial_cable(),
            rated: !marked,
            searching: marked,
            unheard: 0,
            served: Instant::MIN,
        }
    }

    /// The same right after a power role swap. The plug can only be asked if
    /// this port supplies VCONN. An EPR source has to take it for that after the
    /// first contract (§7.31.18.4).
    fn swapped<P: SourcePhy>(config: &Config, link: &pd_protocol::Link<'_, P>) -> Self {
        let new = Self::new(config);
        let not_before = link.last_sop + timers::SWAP_START;
        // In a Fast Role Swap VBUS was there before the messages.
        let vbus = link.fast_swap.unwrap_or(link.last_sop);
        Self {
            first_cap: not_before.max(vbus + timers::FIRST_CAP),
            not_before,
            connected: true,
            reclaim: new.searching && config.epr && P::VCONN_SWAP && !link.vconn,
            ..new
        }
    }
}

struct Engine<'c, 'a, P, S, Dpm: Policy, N> {
    port: Exchange<'a, 'c, P, Local<'a, Dpm>>,
    supply: &'a mut S,
    sink: &'a mut N,
    config: Config,
    /// The last offer from the policy that fits the port.
    offer: Offer,
    session: Session,
    /// The partner has used PD on this attachment.
    was_connected: bool,
    /// HardResetCounter. Zeroed only by an acknowledged advertisement.
    resets: u8,
    no_response: Option<Instant>,
    /// What [`Engine::initiate`] is doing.
    task: Task,
    /// Serving the sink's own AMS, where nothing may come in between.
    within_ams: bool,
}

impl<P: SourcePhy, S: Supply, Dpm: Policy, N: SinkHalf<Dpm>> Engine<'_, '_, P, S, Dpm, N> {
    fn event(&mut self, event: Event) {
        self.port.host.policy.event(event);
    }

    fn rev3(&self) -> bool {
        self.port.link.revision() == SpecRevision::Rev3
    }

    /// Tell the protocol layer which messages the mode forbids.
    fn apply_contract(&mut self) {
        self.port.link.contract = match (&self.session.active, self.session.mode) {
            (None, _) => Contract::Default,
            (Some(_), Mode::Spr) => Contract::Spr,
            (Some(active), Mode::Epr) => Contract::Epr {
                epr_object: !active.spr_object(),
            },
        };
    }

    /// Bring up vSafe5V, and VCONN if the cable asked for it.
    /// `None` if a Hard Reset arrived meanwhile.
    async fn power_up(&mut self) -> Result<Option<State>, Error<P::Error, S::Error>> {
        let phy = &mut *self.port.link.phy;
        phy.set_rp(Rp::TypeC).await.map_err(Error::Phy)?;
        with_timeout(timers::TURN_ON, self.supply.vbus_on())
            .await
            .map_err(|_| Error::SupplyTimeout)?
            .map_err(Error::Supply)?;
        self.session.first_cap = Instant::now() + timers::FIRST_CAP;
        if self.config.cable == CableConnection::Marked {
            match phy.set_vconn(true).await {
                Ok(()) => self.port.link.cable = Some(Cable::attached()),
                Err(TxError::Phy(e)) => return Err(Error::Phy(e)),
                Err(TxError::HardReset) => {
                    // VCONN may be on. The reset turns it off.
                    self.port.link.cable = Some(Cable::attached());
                    return Ok(None);
                }
                // The power that has just come on is lost again.
                Err(TxError::FastRoleSwap) if N::DUAL_ROLE => {
                    self.port.link.interrupt_vconn();
                    return Ok(Some(State::Leaving(self.port.fast_swap())));
                }
                // Carry on within the limits of an unknown cable. The role
                // stays here all the same: it belongs to the port with Rp.
                Err(_) => {
                    self.port.link.vconn_retry = Some(Instant::now() + timers::VCONN_FAILED);
                    self.event(Event::VconnSource(false));
                }
            }
        }
        Ok(Some(State::Offering))
    }

    async fn set_rp(&mut self, rp: Rp) -> Result<(), Fault<P::Error>> {
        if self.session.rp != rp {
            self.port.link.phy.set_rp(rp).await.map_err(Fault::Phy)?;
            self.session.rp = rp;
            self.session.rp_since = Instant::now();
        }
        Ok(())
    }

    /// Take the bus for an AMS of our own, on any SOP* (§§5.2.2, 7.2). Rp has
    /// this meaning only in an Explicit Contract between PD 3.x ports.
    async fn start_ams(&mut self) -> Result<(), Fault<P::Error>> {
        let mut until = Instant::now();
        if self.rev3() && self.session.active.is_some() {
            self.set_rp(Rp::SinkTxNg).await?;
            until = self.session.rp_since + timers::SINK_TX;
        }
        self.idle_until(until).await
    }

    /// Wait for a moment without traffic from the partner.
    async fn quiet_until(&mut self, until: Instant) -> Result<(), Fault<P::Error>> {
        let waited = self.port.wait_frame(until, Receive::Sop).await;
        self.silence(waited)
    }

    /// The same between two exchanges, where a plug may answer as well.
    async fn idle_until(&mut self, until: Instant) -> Result<(), Fault<P::Error>> {
        let waited = self.port.wait_idle(until).await;
        self.silence(waited)
    }

    /// The outcome of a wait in which nothing should happen.
    fn silence(&mut self, waited: Result<Frame, Fault<P::Error>>) -> Result<(), Fault<P::Error>> {
        match waited {
            Err(Fault::Timeout) => Ok(()),
            Ok(frame) => Err(Fault::Intervening(self.port.link.keep(frame))),
            Err(e) => Err(e),
        }
    }

    // ---- Offering ----

    /// Offer until somebody acknowledges (§§9.2.3.1–9.2.3.3, 9.2.3.7).
    async fn connect(&mut self) -> Outcome<P::Error, S::Error> {
        // The plug's rating belongs in the first offer if it answers in time.
        let plug = self.session.searching && self.port.link.cable.is_some();
        let mut due = if plug && !self.session.recovering {
            self.session.first_cap
        } else {
            Instant::now().max(self.session.not_before)
        };
        let mut sent = 0;
        loop {
            let probe = self
                .probe_at()
                .filter(|&at| at.max(Instant::now()) + timers::DISCOVERY_SLOT <= due);
            let until = probe.unwrap_or(due);
            let until = self.no_response.map_or(until, |at| until.min(at));
            match self.port.wait_frame(until, Receive::Sop).await {
                Err(Fault::Timeout) => {}
                Ok(Frame::Complete(Packet::Control(C::GetSourceCap))) => {
                    due = Instant::now().max(self.session.not_before);
                }
                Ok(_) => return Err(Fault::Protocol.into()),
                Err(e) => return Err(e.into()),
            }
            let now = Instant::now();
            if self.no_response.is_some_and(|at| now >= at) {
                if self.resets <= HARD_RESET_COUNT {
                    return Err(Fault::HardRequired.into());
                }
                if self.was_connected {
                    return Err(Stop::Fatal(Error::NoResponse));
                }
                // It never spoke PD, so there is nothing to recover.
                self.no_response = None;
            }
            if probe.is_some_and(|at| now >= at) {
                match self.discover_cable(true).await {
                    // The next `receive` returns what displaced it.
                    Err(Fault::Discarded) => {
                        if let Some(cable) = &mut self.port.link.cable {
                            cable.discovery.retry_at = now + timers::RESPONSE;
                        }
                        continue;
                    }
                    result => result?,
                }
                if self.session.rated && sent == 0 {
                    due = Instant::now().max(self.session.not_before);
                }
                continue;
            }
            if now < due {
                continue;
            }
            match self.send_capabilities().await {
                Ok(()) => return Ok(State::Offered),
                // Nobody there yet, unless the partner answered already.
                Err(Fault::Unacknowledged)
                    if !self.session.recovering && !self.session.connected =>
                {
                    if sent < CAPS_COUNT {
                        sent += 1;
                        if sent == CAPS_COUNT {
                            self.event(Event::NoPartner);
                        }
                    }
                    due = now
                        + if sent < CAPS_COUNT {
                            timers::SEND_CAP
                        } else {
                            timers::SEND_CAP_IDLE
                        };
                }
                // The next `receive` returns what displaced the offer.
                Err(Fault::Discarded) => due = now + timers::RESPONSE,
                Err(e) => return Err(e.into()),
            }
        }
    }

    /// PE_SRC_Wait_New_Capabilities (§9.2.3.13).
    async fn wait_offer(&mut self) -> Outcome<P::Error, S::Error> {
        loop {
            let port = &mut self.port;
            let next = async {
                match port.queued.take() {
                    Some(command) => command,
                    None => port.host.policy.command().await,
                }
            };
            match select(port.link.frame(Receive::Sop), next).await {
                Either::First(frame) => {
                    return match frame? {
                        Frame::Complete(Packet::Control(C::GetSourceCap)) => Ok(State::Offering),
                        _ => Err(Fault::Protocol.into()),
                    };
                }
                Either::Second(Command::UpdateOffer) => return Ok(State::Offering),
                Either::Second(command) => {
                    self.port.preempt(command)?;
                    self.port.refuse(command);
                }
            }
        }
    }

    /// Read what the policy can supply now. Keep the previous offer if the new
    /// one contradicts the port's static description.
    fn refresh_offer(&mut self) {
        let offer = self.port.host.policy.offer();
        // §7.9.1.5: no power on offer only while the sink takes none.
        let idle = self.session.active.is_some_and(|active| {
            matches!(active.pdo(), SourcePdo::Fixed(p) if p.is_vsafe5v()) && active.current().0 == 0
        });
        if self.config.permits(&offer) && (idle || !offer.no_power()) {
            self.offer = offer;
        } else {
            self.event(Event::InvalidCommand);
        }
        self.port.host.pps = self.offer.pps();
    }

    fn advertisement(&self, mode: Mode, epr_supplies: bool) -> Advertisement {
        let modes = self.session.sink_modes.unwrap_or(0);
        Advertisement::new(
            &self.offer,
            &self.config,
            Terms {
                mode,
                revision: self.port.link.revision(),
                cable: self.session.limit,
                unchunked: self.port.link.phy.supports_unchunked(),
                avs: modes & sink_modes::AVS != 0,
                pps: modes & sink_modes::PPS_CHARGING != 0,
                epr_supplies,
            },
        )
    }

    async fn send_capabilities(&mut self) -> Result<(), Fault<P::Error>> {
        self.session.advertise = true;
        if self.port.queued == Some(Command::UpdateOffer) {
            self.port.queued = None;
        }
        self.refresh_offer();
        let offered = self.advertisement(self.session.mode, !self.session.exiting);
        match offered.mode() {
            Mode::Spr => {
                self.port
                    .link
                    .data(D::SourceCapabilities, offered.words(), Normal)
                    .await?
            }
            Mode::Epr => {
                let (block, len) = offered.block();
                self.port
                    .extended(X::EprSourceCapabilities, &block[..len])
                    .await
                    // The AMS is under way once the first chunk arrived.
                    .map_err(|fault| match fault {
                        Fault::Intervening(_) => Fault::Protocol,
                        other => other,
                    })?
            }
        }
        self.session.offered = Some(offered);
        self.session.advertise = false;
        self.session.review = false;
        self.was_connected = true;
        self.resets = 0;
        self.no_response = None;
        Ok(())
    }

    async fn await_request(&mut self) -> Outcome<P::Error, S::Error> {
        let until = self.port.link.response_deadline();
        match self.port.required_frame(until, Receive::Answer).await? {
            Frame::Complete(packet) => Ok(State::Negotiate(packet)),
            _ => Err(Fault::Protocol.into()),
        }
    }

    // ---- Negotiation ----

    async fn negotiate(&mut self, packet: Packet) -> Outcome<P::Error, S::Error> {
        let (rdo, echo) = match (self.session.mode, packet) {
            (Mode::Spr, Packet::Data(D::Request)) => match *self.port.link.words() {
                [rdo] => (Rdo(rdo), None),
                _ => return Err(Fault::Protocol.into()),
            },
            (Mode::Epr, Packet::Data(D::EprRequest)) => match *self.port.link.words() {
                [rdo, pdo] => (Rdo(rdo), Some(pdo)),
                _ => return Err(Fault::Protocol.into()),
            },
            _ => return Err(Fault::Protocol.into()),
        };
        let offered = self.session.offered.ok_or(Fault::Protocol)?;
        self.latch_partner(rdo);
        let refused = match offered.request(rdo, echo) {
            Ok(request) => match self.port.host.policy.evaluate(&request) {
                Decision::Accept => return self.supply(request).await,
                refusal => Some((request, refusal)),
            },
            Err(Refusal::HardReset) => return Err(Fault::HardRequired.into()),
            Err(Refusal::Reject) => None,
        };
        let kept = (self.session.active.as_ref()).is_some_and(|active| offered.honours(active));
        self.refuse(kept, refused).await
    }

    /// The first Request decides how both ports talk (§§6.1.3.1, 6.5.1.1).
    fn latch_partner(&mut self, rdo: Rdo) {
        let rev3 = self.rev3();
        let link = &mut self.port.link;
        let unchunked =
            rev3 && link.phy.supports_unchunked() && rdo.flags().unchunked_extended_messages;
        link.unchunked.get_or_insert(unchunked);
    }

    /// PE_SRC_Capability_Response (§9.2.3.8). `kept` if the contract still stands.
    async fn refuse(
        &mut self,
        kept: bool,
        request: Option<(Request, Decision)>,
    ) -> Outcome<P::Error, S::Error> {
        // Wait needs a contract to fall back on (§§7.9.2.2, 9.2.3.8).
        let decision = match request {
            Some((_, Decision::Wait)) if kept => Decision::Wait,
            _ => Decision::Reject,
        };
        let answer = match decision {
            Decision::Wait => C::Wait,
            _ => C::Reject,
        };
        self.port
            .link
            .control(answer, Normal)
            .await
            .map_err(Fault::during_ams)?;
        if let Some((request, _)) = request {
            self.event(Event::Refused(request, decision));
        }
        if self.session.active.is_none() {
            self.session.recovering = false;
            return Ok(State::Refused);
        }
        if !kept {
            return Err(Fault::HardRequired.into());
        }
        self.session.recovering = false;
        Ok(State::Ready)
    }

    /// PE_SRC_Transition_Supply (§9.2.3.5). Until PS_RDY is acknowledged every
    /// error, and any message at all, requires Hard Reset (Table 7.1, note 3).
    async fn supply(&mut self, request: Request) -> Outcome<P::Error, S::Error> {
        let timing = request.transition(self.session.active.as_ref());
        self.port
            .link
            .control(C::Accept, Normal)
            .await
            .map_err(Fault::escalate)?;
        let accepted = self.port.link.last_sop;
        self.event(Event::Transition(request));
        self.quiet_until(accepted + timing.lead)
            .await
            .map_err(Fault::escalate)?;
        let deadline = accepted + timing.limit;
        match select(
            self.supply.transition(&request),
            self.port.wait_frame(deadline, Receive::Sop),
        )
        .await
        {
            Either::First(result) => {
                result.map_err(|e| Stop::Fatal(Error::Supply(e)))?;
            }
            Either::Second(Ok(_)) => return Err(Fault::HardRequired.into()),
            Either::Second(Err(e)) => return Err(e.escalate().into()),
        }
        if Instant::now() >= deadline {
            return Err(Fault::HardRequired.into());
        }
        self.port
            .link
            .control(C::PsRdy, Normal)
            .await
            .map_err(Fault::escalate)?;
        self.session.active = Some(request);
        self.session.served = self.port.link.last_sop;
        self.session.recovering = false;
        // §7.9.2.1: offer more to a sink that asked for it, if there is more.
        self.session.review |= request.capability_mismatch();
        self.event(Event::Contract(request));
        Ok(State::Ready)
    }

    // ---- Ready ----

    /// When silence on SOP becomes an error (§§7.31.16.2, 7.31.18.3).
    fn watchdog(&self) -> Option<Instant> {
        let epr =
            (self.session.mode == Mode::Epr).then(|| self.port.link.last_sop + timers::KEEP_ALIVE);
        let pps = matches!(self.session.active?.pdo(), SourcePdo::Pps(_))
            .then(|| self.session.served + timers::PPS_TIMEOUT);
        epr.into_iter().chain(pps).min()
    }

    fn sink_is_silent(&self) -> bool {
        self.watchdog().is_some_and(|at| Instant::now() >= at)
    }

    /// What this port wants to start on its own, most urgent first.
    fn due(&mut self) -> Option<Task> {
        if self.session.advertise {
            return Some(Task::Advertise);
        }
        if self.session.exiting {
            let spr = (self.session.active.as_ref()).is_some_and(Request::spr_object);
            return Some(if spr { Task::LeaveEpr } else { Task::Advertise });
        }
        if self.sink_modes_at().is_some_and(|at| Instant::now() >= at) {
            return Some(Task::SinkModes);
        }
        if core::mem::take(&mut self.session.review) {
            self.refresh_offer();
            if Some(self.advertisement(self.session.mode, true)) != self.session.offered {
                self.session.advertise = true;
                return Some(Task::Advertise);
            }
        }
        if self.power_at().is_some_and(|at| Instant::now() >= at) {
            return Some(Task::PowerCable);
        }
        if self.reclaim_at().is_some_and(|at| Instant::now() >= at) {
            return Some(Task::Vconn);
        }
        self.probe_start()
            .is_some_and(|at| Instant::now() >= at)
            .then_some(Task::Cable)
    }

    /// When to ask for the Sink Modes, if they matter. As a sink, this port may just
    /// have been refused the same (§7.4.5).
    fn sink_modes_at(&self) -> Option<Instant> {
        let curious = self.session.sink_modes.is_none() && self.offer.programmable();
        (self.rev3() && curious).then_some(self.port.link.ams_after)
    }

    /// When to take VCONN. Without PD 3.x there is no EPR, so no need either.
    fn reclaim_at(&self) -> Option<Instant> {
        let link = &self.port.link;
        let useful = !link.no_vconn && link.can_discover();
        (self.session.reclaim && self.rev3() && useful).then(|| self.vconn_at())
    }

    /// When to try VCONN again after a failure. This port hears nothing while the
    /// driver works. In PD 3.x it can make the sink wait, but not in PD 2.0.
    fn power_at(&self) -> Option<Instant> {
        self.port.link.unpowered().filter(|_| self.rev3())
    }

    /// The earliest moment for a VCONN_Swap: some time after the sink took VCONN,
    /// and after a refusal (§§7.13, 7.4.5).
    fn vconn_at(&self) -> Instant {
        self.port.link.vconn_after.max(self.port.link.ams_after)
    }

    async fn ready(&mut self) -> Outcome<P::Error, S::Error> {
        if self.rev3() {
            self.set_rp(Rp::SinkTxOk).await?;
        }
        if let Some(task) = self.due() {
            return self.start(task);
        }
        let ams_after = self.port.link.ams_after;
        if Instant::now() < ams_after {
            // If it was the plug that refused, the sink may be silent for longer.
            let until = self.watchdog().map_or(ams_after, |at| at.min(ams_after));
            let waited = self.idle_until(until).await;
            if waited.is_ok() && self.sink_is_silent() {
                return Err(Fault::HardRequired.into());
            }
            return self.serve_or(waited, State::Ready);
        }
        let wake = [
            self.watchdog(),
            self.sink_modes_at(),
            self.probe_start(),
            self.reclaim_at(),
            self.power_at(),
        ]
        .into_iter()
        .flatten()
        .min();
        // An invalid local command is not wire activity and must not restart
        // this timer.
        let mut timer = core::pin::pin!(async {
            match wake {
                Some(at) if Instant::now() < at => Timer::at(at).await,
                Some(_) => {}
                None => pending().await,
            }
        });
        loop {
            let port = &mut self.port;
            let next = async {
                match port.queued.take() {
                    Some(command) => command,
                    None => port.host.policy.command().await,
                }
            };
            let command = match select3(port.link.idle_frame(), timer.as_mut(), next).await {
                Either3::First(frame) => {
                    return Ok(State::Serve(self.port.link.keep(frame?)));
                }
                Either3::Second(()) => {
                    // Duplicate and ignored frames also count as traffic, but
                    // did not wake this loop.
                    if self.sink_is_silent() {
                        return Err(Fault::HardRequired.into());
                    }
                    return Ok(State::Ready);
                }
                Either3::Third(command) => command,
            };
            self.port.preempt(command)?;
            match command {
                Command::UpdateOffer => {
                    self.session.advertise = true;
                    return Ok(State::Ready);
                }
                Command::ExitEpr if self.session.mode == Mode::Epr => {
                    self.session.exiting = true;
                    return Ok(State::Ready);
                }
                command if self.allows(command) => {
                    return self.start(Task::Command(command));
                }
                command => self.port.refuse(command),
            }
        }
    }

    fn allows(&self, command: Command) -> bool {
        match command {
            Command::SendAlert(alert) => {
                let alert = alert.alert();
                self.rev3()
                    // The placeholder status of a PPS port explains no event.
                    && (!alert.wants_status() || self.port.host.policy.status().is_some())
                    && self.port.can_alert(alert)
            }
            Command::SwapVconn => self.port.can_swap_vconn(),
            Command::SwapDataRole => P::DATA_ROLE_SWAP && !self.port.any_modes(),
            Command::SwapPowerRole => N::DUAL_ROLE && self.session.mode == Mode::Spr,
            Command::EnterUsb(target, _) => self.port.can_enter_usb(target),
            Command::ResetData => self.port.can_reset_data(),
            Command::Mode(mode) => self.port.can_command_mode(mode),
            Command::SendPayload(target, kind) => self.port.can_send_payload(target, kind),
            Command::Query(query) => {
                self.port.can_ask(query)
                    && match query {
                        Query::SinkCapabilities => true,
                        Query::EprSinkCapabilities => self.rev3() && self.config.epr,
                        // Whoever never sinks has no use for them.
                        Query::SourceCapabilities => N::DUAL_ROLE,
                        Query::EprSourceCapabilities => {
                            self.rev3() && self.sink.epr_capabilities().is_some()
                        }
                        // Only a sink asks this (Table 7.4).
                        Query::PpsStatus => false,
                        // A DFP may discover in PD 2.0 as well.
                        _ => self.rev3() || query.target().is_some(),
                    }
            }
            Command::ExitEpr
            | Command::UpdateOffer
            | Command::FastRoleSwap
            | Command::HardReset => false,
        }
    }

    fn start(&mut self, task: Task) -> Outcome<P::Error, S::Error> {
        self.task = task;
        Ok(State::Starting)
    }

    /// Go on with `next`, unless a message of the sink came first.
    fn serve_or(
        &mut self,
        waited: Result<(), Fault<P::Error>>,
        next: State,
    ) -> Outcome<P::Error, S::Error> {
        match waited {
            Ok(()) => Ok(next),
            Err(Fault::Intervening(kept)) => Ok(State::Serve(kept)),
            Err(fault) => Err(fault.into()),
        }
    }

    /// Take the bus for [`Self::task`].
    async fn prepare(&mut self) -> Outcome<P::Error, S::Error> {
        let mut ready = Ok(());
        if let Task::Command(Command::Query(Query::CableIdentity)) = self.task
            && let Some(at) = self.port.link.cable.as_ref().map(|c| c.ready_at)
            && Instant::now() < at
        {
            ready = self.quiet_until(at).await;
        }
        if ready.is_ok() {
            ready = self.start_ams().await;
        }
        if ready.is_err() {
            self.postpone();
        }
        self.serve_or(ready, State::Busy)
    }

    async fn initiate(&mut self) -> Outcome<P::Error, S::Error> {
        match self.task {
            Task::Advertise => Ok(State::Advertise),
            Task::LeaveEpr => {
                self.send_epr_mode(Action::Exit).await?;
                Ok(self.leave_epr())
            }
            Task::SinkModes => self.ask_sink_modes().await,
            Task::Cable => match self.search_cable().await {
                Ok(()) => Ok(State::Ready),
                Err(e) => Err(e.into()),
            },
            // No message, but the sink has to wait: see `power_at`.
            Task::PowerCable => match self.power_cable().await {
                Ok(_) => Ok(State::Ready),
                Err(e) => Err(e.into()),
            },
            Task::Vconn => {
                let swapped = self.swap_vconn().await;
                // Only a refusal is final. Whatever else went wrong, the plug still
                // has to be discovered.
                let again = match &swapped {
                    Ok(None | Some(Event::Rejected)) => false,
                    Ok(Some(Event::Wait)) => true,
                    Err(fault) if fault.unsent() => true,
                    _ => {
                        self.session.failed_swaps = self.session.failed_swaps.saturating_add(1);
                        self.session.failed_swaps < FAILED_SWAPS
                    }
                };
                self.session.reclaim = again && !self.port.link.vconn;
                if !matches!(swapped, Ok(None)) {
                    self.hold_off();
                }
                swapped.map(|_| State::Ready).map_err(Stop::Fault)
            }
            Task::Command(Command::Query(query)) => self.query(query).await,
            Task::Command(Command::SendAlert(alert)) => self.send_alert(alert).await,
            Task::Command(
                command @ (Command::Mode(_) | Command::EnterUsb(..) | Command::SendPayload(..)),
            ) => self.command_usb(command).await,
            Task::Command(Command::ResetData) => {
                let vconn = self.port.link.vconn;
                match self.port.reset_data(Normal).await {
                    Ok(true) => {
                        self.follow_vconn(vconn);
                        Ok(State::Ready)
                    }
                    Ok(false) => self.swapped(Ok(Some(Event::NotSupported))),
                    Err(fault) => Err(fault.into()),
                }
            }
            Task::Command(Command::SwapVconn) => {
                let refusal = self.swap_vconn().await;
                self.swapped(refusal)
            }
            Task::Command(Command::SwapDataRole) => {
                let refusal = self.port.swap_data(Normal).await.and_then(refusal);
                self.swapped(refusal)
            }
            Task::Command(Command::SwapPowerRole) => match self.port.swap_power(Normal).await {
                Ok(Answer::Got(true)) => Ok(State::Leaving(Handover::Swap)),
                answer => {
                    let refusal = answer.and_then(refusal);
                    self.swapped(refusal)
                }
            },
            Task::Command(_) => Ok(State::Ready),
        }
    }

    fn swapped(
        &mut self,
        refusal: Result<Option<Event>, Fault<P::Error>>,
    ) -> Outcome<P::Error, S::Error> {
        if let Some(event) = refusal? {
            self.event(event);
            self.hold_off();
        }
        Ok(State::Ready)
    }

    /// The sink was faster: serve it, then try again (§9.2.5.1.1). Nothing was
    /// sent yet. The engine's own tasks stay due by themselves.
    fn postpone(&mut self) {
        if let Task::Command(command) = self.task {
            if self.port.queued.is_none() {
                self.port.queued = Some(command);
            } else {
                self.interrupted(command);
            }
        }
    }

    /// This command was not sent and won't be replayed.
    fn interrupted(&mut self, command: Command) {
        self.event(Event::Interrupted);
        self.port.failed(&command);
    }

    /// Local commands wait for tAMSRepeat after a negative reply (§7.31.4.2).
    fn hold_off(&mut self) {
        self.port.link.ams_after = Instant::now() + timers::REPEAT;
    }

    // ---- Questions ----

    async fn query(&mut self, query: Query) -> Outcome<P::Error, S::Error> {
        let answer = match query.target() {
            None => self.port.ask(query, Normal).await?,
            Some(DiscoveryTarget::Partner) => self.port.ask_partner(query, Normal).await?,
            Some(DiscoveryTarget::Cable) => match self.ask_cable(query, true).await? {
                Some(answer) => answer,
                None => {
                    self.event(Event::Interrupted);
                    return Ok(State::Ready);
                }
            },
        };
        self.finish(answer)
    }

    fn finish(&mut self, answer: Answer<Reply>) -> Outcome<P::Error, S::Error> {
        match answer {
            Answer::Got(reply) => {
                if let Reply::SinkCapabilitiesExtended(caps) = reply {
                    self.session.sink_modes = Some(caps.sink_modes());
                    self.session.review = true;
                }
                self.session.served = self.port.link.last_sop;
                self.event(Event::Reply(reply));
            }
            Answer::NotSupported => {
                self.event(Event::NotSupported);
                self.hold_off();
            }
            Answer::Rejected => {
                self.event(Event::Rejected);
                self.hold_off();
            }
            Answer::Timeout(late) => {
                self.event(Event::QueryTimeout);
                if let Some(kept) = late {
                    self.within_ams = true;
                    return Ok(State::Serve(kept));
                }
            }
        }
        Ok(State::Ready)
    }

    /// Which optional supplies can this sink use? One that does not say may know
    /// PPS (§3.2.5.2), but not SPR AVS: sinks that know it have to say so
    /// (§3.2.4). Ask only once, whatever the outcome.
    async fn ask_sink_modes(&mut self) -> Outcome<P::Error, S::Error> {
        let result = self.port.ask(Query::SinkCapabilitiesExtended, Normal).await;
        if matches!(result, Err(Fault::Discarded)) {
            return Err(Fault::Discarded.into());
        }
        self.session.sink_modes = Some(sink_modes::PPS_CHARGING);
        self.session.review = true;
        match result? {
            got @ Answer::Got(_) => return self.finish(got),
            Answer::Timeout(Some(kept)) => return Ok(State::Serve(kept)),
            Answer::Timeout(None) => {}
            Answer::NotSupported | Answer::Rejected => self.hold_off(),
        }
        Ok(State::Ready)
    }

    async fn send_alert(&mut self, alert: SourceAlert) -> Outcome<P::Error, S::Error> {
        let raw = alert.alert();
        self.port.link.data(D::Alert, &[raw.0], Normal).await?;
        self.event(Event::AlertSent(alert));
        if self.port.alerted(raw).await? {
            self.event(Event::AlertFinished);
        } else {
            self.event(Event::NotSupported);
            self.hold_off();
        }
        Ok(State::Ready)
    }

    // ---- Cable and VCONN ----

    /// When to look for a silent plug again, if at all.
    fn probe_at(&self) -> Option<Instant> {
        let cable = self.port.link.cable.as_ref()?;
        // In PD 2.0 only a DFP may address the plug.
        let entitled = self.rev3() || self.port.link.is_dfp();
        (self.session.searching && entitled && self.port.link.can_discover()).then(|| {
            let ready_at = cable.ready_at.max(cable.discovery.retry_at);
            ready_at.max(self.port.link.ams_after)
        })
    }

    /// The same, minus the time it takes to claim the bus in a contract.
    fn probe_start(&self) -> Option<Instant> {
        let at = self.probe_at()?;
        Some(if self.rev3() {
            at.checked_sub(timers::SINK_TX).unwrap_or(at)
        } else {
            at
        })
    }

    async fn search_cable(&mut self) -> Result<(), Fault<P::Error>> {
        if let Some(at) = self.probe_at() {
            self.quiet_until(at).await?;
        }
        self.discover_cable(true).await
    }

    /// One Discover Identity attempt on SOP′. A plug's faults stay with it.
    async fn discover_cable(&mut self, own_ams: bool) -> Result<(), Fault<P::Error>> {
        let before = self.port.link.last_cable;
        match self.ask_cable(Query::CableIdentity, own_ams).await? {
            Some(Answer::Got(reply)) => self.event(Event::Reply(reply)),
            // No GoodCRC. The protocol layer spaces and counts these.
            Some(Answer::Timeout(_)) if self.port.link.last_cable == before => {}
            Some(Answer::Timeout(_)) => {
                // Something is there but ignores the request. It may still
                // answer Revision 2.0 (§6.1.3.2).
                self.session.unheard += 1;
                match self.session.unheard {
                    // It may have answered a request whose GoodCRC was lost,
                    // and ignores the retry. An answer in Revision 2.0 says
                    // nothing about EPR, so do not be hasty.
                    ..UNHEARD_REV3 => {}
                    UNHEARD_REV3..UNHEARD_LIMIT => {
                        if let Some(cable) = &mut self.port.link.cable {
                            cable.probe_at(SpecRevision::Rev2);
                        }
                    }
                    _ => self.session.searching = false,
                }
            }
            // One wrong message does not make a bad cable. If even Soft_Reset
            // failed, the search is over already.
            None => {
                self.session.unheard += 1;
                self.session.searching &= self.session.unheard < UNHEARD_LIMIT;
            }
            Some(answer) => {
                self.session.searching = false;
                if matches!(answer, Answer::NotSupported | Answer::Rejected) {
                    self.hold_off();
                }
            }
        }
        Ok(())
    }

    /// Synchronize a plug before the first message to it. False if it had to be
    /// reset instead.
    async fn prepare_plug(
        &mut self,
        plug: CablePlug,
        own_ams: bool,
    ) -> Result<bool, Fault<P::Error>> {
        if (self.port.link.cable.as_ref()).is_some_and(|c| c.synced(plug)) {
            return Ok(true);
        }
        if !self.sync_cable(plug).await? {
            return Ok(false);
        }
        // Every query is a separate AMS, even on SOP′.
        if own_ams {
            self.start_ams().await?;
        }
        Ok(true)
    }

    /// What the partner or a plug is to do with the USB pins, and payloads.
    async fn command_usb(&mut self, command: Command) -> Outcome<P::Error, S::Error> {
        let plug = match command {
            Command::Mode(mode) => mode.plug(),
            Command::EnterUsb(target, _) | Command::SendPayload(target, _) => target.plug(),
            _ => None,
        };
        if let Some(plug) = plug {
            match self.prepare_plug(plug, true).await {
                Ok(true) => {}
                Ok(false) => {
                    self.interrupted(command);
                    return Ok(State::Ready);
                }
                // The command itself was not sent, so it can wait.
                Err(Fault::Intervening(kept)) => return Err(Fault::Displaced(kept).into()),
                Err(fault) => {
                    if !fault.unsent() {
                        self.port.failed(&command);
                    }
                    return Err(fault.into());
                }
            }
        }
        let result = match command {
            Command::Mode(mode) => self.port.command_mode(mode, Normal).await,
            Command::EnterUsb(target, request) => {
                self.port.enter_usb(target, request, Normal).await
            }
            Command::SendPayload(target, kind) => {
                self.port.send_payload(target, kind, Normal).await
            }
            _ => Ok(true),
        };
        match (result, plug) {
            (Err(Fault::CableProtocol), Some(plug)) => {
                self.event(Event::Interrupted);
                match self.sync_cable(plug).await {
                    Ok(_) | Err(Fault::Discarded) => {}
                    // The failure is not reported again.
                    Err(Fault::Intervening(kept)) => return Ok(State::Serve(kept)),
                    Err(e) => return Err(e.during_ams().into()),
                }
            }
            (result, _) => {
                if !result? {
                    self.hold_off();
                }
            }
        }
        Ok(State::Ready)
    }

    /// Ask a plug, synchronizing it first if necessary. None if it had to be
    /// reset instead. `own_ams` is false inside an AMS of the sink, which will
    /// not start another one anyway.
    async fn ask_cable(
        &mut self,
        query: Query,
        own_ams: bool,
    ) -> Result<Option<Answer<Reply>>, Fault<P::Error>> {
        let plug = query.plug();
        if !self.prepare_plug(plug, own_ams).await? {
            return Ok(None);
        }
        let answer = match self.port.ask_cable(query, Normal).await {
            Err(Fault::CableProtocol) => {
                return match self.sync_cable(plug).await {
                    Ok(_) | Err(Fault::Discarded) => Ok(None),
                    Err(e) => Err(e.during_ams()),
                };
            }
            answer => answer?,
        };
        if let Answer::Got(reply) = &answer {
            match reply {
                Reply::CableIdentity(id) => self.rate_cable(cable_limit(id)),
                Reply::IdentityNak => self.rate_cable(self.config.initial_cable()),
                _ => {}
            }
        }
        Ok(Some(answer))
    }

    fn rate_cable(&mut self, limit: CableLimit) {
        self.session.review |= limit != self.session.limit;
        self.session.limit = limit;
        self.session.rated = true;
        self.session.searching = false;
    }

    /// Reset a plug's message counters. If it does not cooperate, power-cycle
    /// it with Cable Reset, which needs an Explicit Contract (§§7.1.4,
    /// 9.2.26.2.3). The port partner is not involved.
    async fn sync_cable(&mut self, plug: CablePlug) -> Result<bool, Fault<P::Error>> {
        if self.port.sync_cable(plug, Normal).await?.is_ok() {
            return Ok(true);
        }
        self.session.searching = false;
        if self.session.active.is_some() {
            self.port.reset_cable().await?;
        }
        Ok(false)
    }

    /// Exchange the VCONN Source role. Returns what the partner said if it
    /// refused.
    async fn swap_vconn(&mut self) -> Result<Option<Event>, Fault<P::Error>> {
        let before = self.port.link.vconn;
        let answer = self.port.swap_vconn(Normal).await;
        self.follow_vconn(before);
        refusal(answer?)
    }

    /// An exchange may have changed who supplies VCONN, even if it failed in the
    /// end.
    fn follow_vconn(&mut self, before: bool) {
        if before != self.port.link.vconn {
            self.session.searching = self.port.link.vconn && !self.session.rated;
            self.session.reclaim = false;
        }
    }

    /// Supply the cable after an earlier failure. False if it fails again.
    async fn power_cable(&mut self) -> Result<bool, Fault<P::Error>> {
        let link = &mut self.port.link;
        match link.phy.set_vconn(true).await {
            Ok(()) => {
                link.cable = Some(Cable::attached());
                self.event(Event::VconnSource(true));
                Ok(true)
            }
            Err(TxError::Phy(e)) => Err(Fault::Phy(e)),
            Err(TxError::HardReset) => {
                // VCONN may be on. The reset turns it off.
                link.cable = Some(Cable::attached());
                Err(Fault::HardReceived)
            }
            Err(TxError::FastRoleSwap) => {
                link.interrupt_vconn();
                Err(Fault::FastRoleSwap)
            }
            Err(_) => {
                link.vconn_retry = Some(Instant::now() + timers::VCONN_FAILED);
                Ok(false)
            }
        }
    }

    /// The present VCONN Source may not refuse (§7.13), and this port can take
    /// the role back unless that has failed before.
    async fn incoming_vconn(&mut self) -> Result<Response, Fault<P::Error>> {
        if !P::VCONN_SWAP {
            return Ok(Response::Unsupported);
        }
        if !self.port.link.vconn && self.port.link.no_vconn {
            return Ok(Response::Control(C::Reject));
        }
        // §7.31.18.4: an EPR source has two seconds to discover the plug,
        // including the time to take VCONN back.
        let searching = self.probe_at().is_some() || self.port.link.unpowered().is_some();
        let reclaim = self.config.epr && searching;
        let before = self.port.link.vconn;
        let result = self.port.incoming_vconn_swap().await;
        self.follow_vconn(before);
        if before && !self.port.link.vconn {
            self.session.reclaim = reclaim;
        }
        result.map(|()| Response::None)
    }

    // ---- EPR Mode ----

    async fn send_epr_mode(&mut self, action: Action) -> Result<(), Fault<P::Error>> {
        self.port
            .link
            .data(D::EprMode, &[EprModeObject::new(action).0], Normal)
            .await
    }

    /// The sink asks for EPR Mode (§§7.30.1.2, 9.2.27.1). It is the sink's AMS
    /// up to and including the first EPR_Source_Capabilities.
    async fn enter_epr(&mut self) -> Outcome<P::Error, S::Error> {
        let deadline = self.port.link.last_sop + timers::ENTER_EPR;
        let flags = self.session.active.map(|active| active.rdo().flags());
        let mut refusal = if !self.session.offered.is_some_and(|o| o.epr_capable()) {
            Some(EnterFailure::PdoNotEprCapable)
        } else if !flags.is_some_and(|f| f.epr_capable) {
            Some(EnterFailure::RdoNotEprCapable)
        } else {
            None
        };
        if refusal.is_none() {
            // A sink answers any earlier failure with Soft_Reset (§7.30.1.1,
            // step 4c). The policy's veto may come at any point (§7.30.1.2).
            self.send_epr_mode(Action::EnterAcknowledged).await?;
            refusal = if self.port.host.policy.enter_epr() {
                self.qualify_cable(deadline).await?
            } else {
                Some(EnterFailure::SourceUnable)
            };
        }
        self.send_epr_mode(refusal.map_or(Action::EnterSucceeded, Action::EnterFailed))
            .await?;
        if let Some(reason) = refusal {
            self.event(Event::EnterFailed(reason));
            return Ok(State::Ready);
        }
        self.session.mode = Mode::Epr;
        self.apply_contract();
        self.event(Event::EnteredEpr);
        Ok(State::Advertise)
    }

    /// EPR needs a cable that was asked, not one that is assumed to do.
    async fn qualify_cable(
        &mut self,
        deadline: Instant,
    ) -> Result<Option<EnterFailure>, Fault<P::Error>> {
        let mut asked = true;
        if !self.session.rated && self.port.link.can_discover() {
            asked = false;
            if self.port.link.unpowered().is_some() && !self.power_cable().await? {
                return Ok(Some(EnterFailure::VconnSourceFailed));
            }
            if !self.port.link.vconn {
                let at = self.vconn_at().max(Instant::now());
                let late = at + timers::VCONN_AND_DISCOVERY > deadline;
                if !P::VCONN_SWAP || self.port.link.no_vconn || late {
                    return Ok(Some(EnterFailure::VconnSourceFailed));
                }
                self.quiet_until(at).await?;
                if self.swap_vconn().await?.is_some() {
                    self.hold_off();
                    return Ok(Some(EnterFailure::VconnSourceFailed));
                }
            }
            self.session.searching = true;
            while let Some(at) = self.probe_at()
                && at.max(Instant::now()) + timers::DISCOVERY_SLOT <= deadline
            {
                self.quiet_until(at).await?;
                self.discover_cable(false).await?;
                asked = true;
            }
        }
        // Without time for a single question, VCONN has come too late.
        Ok((!self.session.limit.epr).then_some(if asked {
            EnterFailure::CableNotEprCapable
        } else {
            EnterFailure::VconnSourceFailed
        }))
    }

    /// EPR_Mode Exit was acknowledged with an SPR supply in use. The next
    /// Source_Capabilities is due within tFirstSourceCap (§7.30.7.1).
    fn leave_epr(&mut self) -> State {
        self.session.mode = Mode::Spr;
        self.session.exiting = false;
        self.apply_contract();
        self.event(Event::ExitedEpr);
        State::Advertise
    }

    // ---- The sink's requests ----

    async fn incoming(&mut self, frame: Frame) -> Outcome<P::Error, S::Error> {
        if frame.from_plug() {
            if !self.port.incoming_from_plug(frame).await? {
                self.hold_off();
            }
            return Ok(State::Ready);
        }
        let packet = self.port.complete(frame, None).await?;
        self.session.served = self.port.link.last_sop;
        let Some(packet) = self.port.respond(packet).await? else {
            return Ok(State::Ready);
        };
        let rev3 = self.rev3();
        let response = match packet {
            Packet::Data(D::Request) => return Ok(State::Negotiate(packet)),
            Packet::Data(D::EprRequest) if self.config.epr => {
                return Ok(State::Negotiate(packet));
            }
            Packet::Control(C::GetSourceCap) => match self.session.mode {
                Mode::Spr => {
                    self.within_ams = true;
                    return Ok(State::Advertise);
                }
                Mode::Epr => {
                    // For information only (§9.2.3.15).
                    self.refresh_offer();
                    let caps = self.advertisement(Mode::Spr, true);
                    Response::data(D::SourceCapabilities, caps.words())
                }
            },
            Packet::Data(D::EprMode) => match epr_action(self.port.link.words()) {
                Some(Action::Enter { .. }) if self.session.mode == Mode::Spr => {
                    self.within_ams = true;
                    return self.enter_epr().await;
                }
                // The protocol layer refused this while an EPR supply is in use.
                Some(Action::Exit) if self.session.mode == Mode::Epr => {
                    self.within_ams = true;
                    return Ok(self.leave_epr());
                }
                Some(Action::Invalid(_)) => Response::None,
                _ => return Err(Fault::Protocol.into()),
            },
            Packet::Extended(X::ExtendedControl) => {
                let block = self.port.link.block();
                if block.starts_with(&Ec::EprKeepAlive.to_bytes()) && self.session.mode == Mode::Epr
                {
                    Response::extended(X::ExtendedControl, &Ec::EprKeepAliveAck.to_bytes())
                } else if block.starts_with(&Ec::EprGetSourceCap.to_bytes()) && self.config.epr {
                    if self.session.mode == Mode::Epr {
                        self.within_ams = true;
                        return Ok(State::Advertise);
                    }
                    self.refresh_offer();
                    let block = self.advertisement(Mode::Epr, true).block();
                    Response::Extended(X::EprSourceCapabilities, block)
                } else if block.starts_with(&Ec::EprGetSinkCap.to_bytes())
                    && let Some(block) = self.sink.epr_capabilities()
                {
                    Response::Extended(X::EprSinkCapabilities, block)
                } else {
                    Response::Unsupported
                }
            }
            // What this port needs as a sink.
            Packet::Control(C::GetSinkCap) if N::DUAL_ROLE => {
                let words = self.sink.capabilities(self.port.link.revision());
                Response::Data(D::SinkCapabilities, words)
            }
            Packet::Control(C::GetSinkCapExtended) if rev3 && N::DUAL_ROLE => {
                let block = self.sink.capabilities_extended();
                Response::extended(X::SinkCapabilitiesExtended, &block)
            }
            Packet::Control(C::GetSourceCapExtended) if rev3 => {
                let (spr, epr) = self.config.pdp_ratings();
                let block = self.config.extended.to_bytes(spr, epr);
                Response::extended(X::SourceCapabilitiesExtended, &block)
            }
            Packet::Control(C::GetSourceInfo) if rev3 => self.give_source_info()?,
            Packet::Control(C::GetPpsStatus) if rev3 && self.offer.pps() => {
                let mut status = self.port.host.policy.pps_status();
                let pps = matches!(
                    self.session.active.map(|a| a.pdo()),
                    Some(SourcePdo::Pps(_))
                );
                // Table 6.67: only a PPS contract has a current limit mode.
                if status.current_limit() && !pps {
                    status = PpsStatus::UNSUPPORTED;
                }
                Response::extended(X::PpsStatus, &status.0)
            }
            Packet::Control(C::VconnSwap) => self.incoming_vconn().await?,
            Packet::Control(C::DrSwap) => self.port.incoming_data_swap().await?,
            Packet::Control(C::DataReset) if self.port.can_reset_data() => {
                let vconn = self.port.link.vconn;
                self.port.incoming_data_reset().await?;
                self.follow_vconn(vconn);
                Response::None
            }
            Packet::Control(C::DataResetComplete) if self.port.can_reset_data() => {
                return Err(Fault::Protocol.into());
            }
            Packet::Control(C::PrSwap) if self.session.mode == Mode::Epr => {
                Response::Control(C::Reject)
            }
            Packet::Control(C::PrSwap) if N::DUAL_ROLE => {
                let decision = self.sink.accept_swap(&mut *self.port.host.policy);
                if self.port.incoming_power_swap(decision).await? {
                    return Ok(State::Leaving(Handover::Swap));
                }
                Response::None
            }
            // This port has signaled nothing (§9.2.20.5.2).
            Packet::Control(C::FrSwap) if rev3 && self.sink.fast_swap() => {
                return Err(Fault::HardRequired.into());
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
                let pdo = self.session.active.map(|a| a.pdo());
                if matches!(pdo, Some(SourcePdo::Fixed(p)) if p.is_vsafe5v()) {
                    self.port.bist(self.port.link.words()[0] >> 28).await?;
                }
                Response::None
            }
            // The late answer to a vendor message, a payload or an Alert.
            Packet::Control(C::NotSupported) if rev3 => {
                self.event(Event::NotSupported);
                self.hold_off();
                Response::None
            }
            // Answers to questions nobody asked (Table 7.1).
            Packet::Control(C::Accept | C::Wait | C::Reject | C::PsRdy)
            | Packet::Data(D::SinkCapabilities) => return Err(Fault::Protocol.into()),
            Packet::Data(D::SourceCapabilities) | Packet::Extended(X::EprSourceCapabilities)
                if N::DUAL_ROLE =>
            {
                return Err(Fault::Protocol.into());
            }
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
            ) if rev3 => return Err(Fault::Protocol.into()),
            _ => Response::Unsupported,
        };
        self.port.answer_with(response).await?;
        Ok(State::Ready)
    }

    fn give_source_info(&mut self) -> Result<Response, Fault<P::Error>> {
        let offered = self.session.offered.ok_or(Fault::Protocol)?;
        self.refresh_offer();
        let info = (self.config).source_info(&self.offer, self.session.limit, &offered);
        let words = [info.sido1, info.sido2.unwrap_or(0)];
        let count = 1 + usize::from(info.sido2.is_some());
        Ok(Response::data(D::SourceInfo, &words[..count]))
    }

    // ---- Recovery ----

    async fn recover(
        &mut self,
        mut fault: Fault<P::Error>,
    ) -> Result<State, Error<P::Error, S::Error>> {
        // Soft_Reset is welcome in any state, but nothing else is (§10.4.2).
        if self.port.link.in_fast_swap() && matches!(fault, Fault::Protocol | Fault::Discarded) {
            return Ok(State::Leaving(Handover::Failed));
        }
        let received = match fault {
            Fault::SoftReceived(revision) => Some(revision),
            _ => None,
        };
        let soft = matches!(
            fault,
            Fault::Protocol | Fault::Unacknowledged | Fault::Timeout | Fault::Discarded
        );
        if received.is_some() || (soft && !self.session.recovering) {
            self.event(Event::SoftReset);
            match self.port.soft_reset(received).await {
                Ok(()) => {
                    self.session.recovering = true;
                    self.session.advertise = true;
                    return Ok(if self.session.active.is_some() {
                        State::Ready
                    } else {
                        State::Offering
                    });
                }
                Err(e) => fault = e.escalate(),
            }
        }
        match fault {
            Fault::FastRoleSwap if N::DUAL_ROLE => {
                return Ok(State::Leaving(self.port.fast_swap()));
            }
            Fault::Phy(e) => return Err(Error::Phy(e)),
            Fault::DataRoleConflict => return Err(Error::DataRoleConflict),
            Fault::DataResetFailed => return Err(Error::DataResetFailed),
            Fault::HardReceived => {}
            _ => {
                self.resets = self.resets.saturating_add(1);
                match self.port.link.phy.transmit_hard_reset().await {
                    Ok(()) | Err(TxError::HardReset) => {}
                    Err(TxError::FastRoleSwap) if self.port.link.data_reset => {
                        return Err(Error::DataResetFailed);
                    }
                    // The signal was faster, and the contract still stands.
                    Err(TxError::FastRoleSwap) if N::DUAL_ROLE => {
                        return Ok(State::Leaving(self.port.fast_swap()));
                    }
                    Err(TxError::Phy(e)) => return Err(Error::Phy(e)),
                    Err(_) => return Err(Error::HardResetFailed),
                }
            }
        }
        self.hard_reset(Instant::now()).await
    }

    async fn hard_reset(
        &mut self,
        mut signaled: Instant,
    ) -> Result<State, Error<P::Error, S::Error>> {
        loop {
            self.power_down(signaled).await?;
            if let Some(state) = self.power_up().await? {
                return Ok(state);
            }
            signaled = Instant::now();
        }
    }

    /// PE_SRC_Transition_to_default (§§4.4, 9.2.3.9–9.2.3.11).
    async fn power_down(&mut self, signaled: Instant) -> Result<(), Error<P::Error, S::Error>> {
        self.event(Event::HardReset);
        self.no_response = Some(signaled + timers::NO_RESPONSE);
        let vconn = self.port.link.cable.is_some();
        let recovery = match self.session.mode {
            Mode::Spr => timers::RECOVER_SPR,
            Mode::Epr => timers::RECOVER_EPR,
        };
        if let Err(Fault::Phy(e)) = self.port.hard_reset().await {
            return Err(Error::Phy(e));
        }
        self.session = Session::new(&self.config);
        Timer::at(signaled + timers::PS_HARD_RESET).await;
        if vconn {
            match self.port.link.cut_vconn().await {
                Ok(()) => {}
                Err(TxError::Phy(e)) => return Err(Error::Phy(e)),
                Err(_) => return Err(Error::HardResetFailed),
            }
        }
        with_timeout(timers::SAFE_0V, self.supply.vbus_off())
            .await
            .map_err(|_| Error::SupplyTimeout)?
            .map_err(Error::Supply)?;
        match self.port.link.discard_for(recovery).await {
            Err(Fault::Phy(e)) => Err(Error::Phy(e)),
            _ => Ok(()),
        }
    }
}

/// A failure inside the sink's own AMS is a protocol error, not lost
/// arbitration, and foreign traffic is not a new AMS (Table 7.1).
fn within_ams<P, S>(result: Outcome<P, S>) -> Outcome<P, S> {
    result.map_err(|stop| match stop {
        Stop::Fault(Fault::Intervening(_)) => Fault::Protocol.into(),
        Stop::Fault(fault) => fault.during_ams().into(),
        fatal => fatal,
    })
}

/// What the partner said to a request for a swap, if it refused.
fn refusal<E>(answer: Answer<bool>) -> Result<Option<Event>, Fault<E>> {
    Ok(Some(match answer {
        Answer::Got(true) => return Ok(None),
        Answer::Got(false) => Event::Wait,
        Answer::Rejected => Event::Rejected,
        Answer::NotSupported => Event::NotSupported,
        Answer::Timeout(None) => Event::QueryTimeout,
        Answer::Timeout(Some(kept)) => return Err(Fault::Intervening(kept)),
    }))
}

/// A plug that does not state its rating carries 3 A (§3.2.1). EPR needs the
/// EPR bit, 50 V and 5 A together (§7.30.1.2, step 10).
fn cable_limit(id: &CableIdentity) -> CableLimit {
    const DEFAULT_CURRENT: Milliamps = Milliamps(3_000);
    const EPR_CURRENT: Milliamps = Milliamps(5_000);
    const EPR_VOLTAGE: Millivolts = Millivolts(50_000);
    let max_current = id.max_current().unwrap_or(DEFAULT_CURRENT);
    CableLimit {
        max_current,
        epr: id.epr_capable() == Some(true)
            && id.max_vbus().is_some_and(|v| v >= EPR_VOLTAGE)
            && max_current >= EPR_CURRENT,
    }
}

fn epr_action(words: &[u32]) -> Option<Action> {
    let [word] = words else { return None };
    Some(EprModeObject(*word).action())
}
