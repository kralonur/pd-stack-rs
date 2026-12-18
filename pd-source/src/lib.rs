//! Allocation-free, async USB PD source (R3.3 V1.0). One [`run`] per attach.
//!
//! The application owns Type-C attachment, the power stage's protection and
//! how much power is available. The PHY owns GoodCRC, retries, Rp and VCONN.
//! The source owns all SOP traffic, the cable's SOP′ traffic, VBUS sequencing
//! through [`Supply`] and every PD timer between them. Provide an
//! `embassy-time` driver; no particular executor is required. Drop the run
//! future on detach, then remove VBUS and VCONN.
#![no_std]

#[doc(hidden)]
pub mod dual;
mod engine;
mod power;
mod timers;

use core::future::{Future, pending, ready};
use pd_message::country::CountryInfo;
use pd_message::enter_usb::EnterUsb;
use pd_message::epr_mode::EnterFailure;
use pd_message::status::{Alert, BatteryRef, BatterySnapshot, PpsStatus, SourceAlert, Status};
use pd_message::vdm::{PortIdentity, SvidModes, VdmHeader};

pub use engine::run;
pub use pd_message::DataRole;
pub use pd_protocol::{
    AltMode, CablePlug, CableSyncError, DataReset, DiscoveredSvid, DiscoveryTarget,
    MAX_ACTIVE_MODES, Mode, ModeCommand, ModeDecision, ModeEntry, ModeError, ModeEvent, ModeTarget,
    PayloadAnswer, PayloadKind, Query, Reply, SvidCommand, Svids, UsbAnswer, UsbDecision,
    VdmAnswer, VendorAnswer, VendorMessage,
};
pub use power::{CableConnection, Config, Offer, Rating, Request};

/// The power stage behind VBUS. The engine sequences it; protection against
/// over-current, over-voltage and over-temperature stays in the application,
/// which reports a fault with [`Command::HardReset`] or by dropping the run.
///
/// The engine drops an unfinished `transition` when a Hard Reset or a protocol
/// error interrupts it, and always calls `vbus_off` next. So `vbus_off` must
/// work from any intermediate state.
pub trait Supply {
    /// Converter or bus failure.
    type Error: core::fmt::Debug;

    /// Drive vSafe5V at the port's USB Type-C Current and return once it is in
    /// range. Called after attach, when VBUS may already be on, and after each
    /// Hard Reset. Allowed time: tSrcTurnOn, 275 ms (Table 4.7).
    fn vbus_on(&mut self) -> impl Future<Output = Result<(), Self::Error>>;

    /// Stop driving VBUS, discharge it, and return once it is below vSafe0V.
    /// Allowed time: tSafe0V, 650 ms (Table 4.7). The engine then waits
    /// tSrcRecover before `vbus_on`.
    fn vbus_off(&mut self) -> impl Future<Output = Result<(), Self::Error>>;

    /// Move to the accepted operating point and return once the output is
    /// settled and can deliver the new current. The engine has already waited
    /// tSrcTransition where the sink needs time to reduce its load. It gives up
    /// and sends a Hard Reset if PS_RDY would be late: about 285 ms for SPR and
    /// 720 ms for EPR. Within one PPS supply it is 25 ms for up to 0.5 V, 275 ms
    /// for more and 250 ms for a new current limit. An AVS step of up to 1 V has
    /// 50 ms, but only about 20 ms of them remain if the current decreases as
    /// well (Tables 4.7 and 4.9). An error ends the run.
    fn transition(&mut self, request: &Request) -> impl Future<Output = Result<(), Self::Error>>;
}

/// The answer to a sink's Request that fits the present offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decision {
    Accept,
    /// Not now: the sink may ask again after 100 ms. Sent as Reject before the
    /// first contract, where Wait should not be used (§7.9.2.2).
    Wait,
    Reject,
}

/// Application-initiated operations, serviced between atomic message sequences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// The available power changed: read [`Policy::offer`] and advertise it.
    /// Always starts a new negotiation, even if the offer is the same.
    /// Before reducing it, send [`SourceAlert::REDUCING_CAPABILITIES`] and wait
    /// at least two seconds, so the sink can prepare (§7.14).
    UpdateOffer,
    Query(Query),
    /// Report a detected change. Status-related events need [`Policy::status`].
    SendAlert(SourceAlert),
    /// Give VCONN to the partner, or take it back.
    SwapVconn,
    /// Ask the partner to exchange DFP and UFP. Needs a PHY with
    /// `DATA_ROLE_SWAP` and no active Alternate Modes. Stop USB communication
    /// first: the swap is like a detach for USB (§7.12.1).
    SwapDataRole,
    /// Ask the partner to exchange source and sink. Only for a dual-role port,
    /// which `pd-drp` runs, and not in EPR Mode (§7.10).
    SwapPowerRole,
    /// This port has just lost its power: signal a Fast Role Swap, so that the
    /// partner takes over VBUS (§10.4). Only for a port that `pd-drp` runs and
    /// that announces Fast Role Swap in its sink capabilities, and only in an
    /// Explicit Contract. Not needed if the hardware signals by itself: see
    /// [`DualRolePhy::signal_fast_role_swap`](pd_phy::DualRolePhy::signal_fast_role_swap).
    /// Like [`Self::HardReset`] this interrupts any wait. A
    /// Data Reset under way cannot end any more: [`Error::DataResetFailed`].
    FastRoleSwap,
    /// Enter, exit or use an Alternate Mode. In PD 2.0 as well.
    Mode(ModeCommand),
    /// Send the data that [`Policy::payload`] holds for this kind, in PD 3.x.
    /// [`Event::PayloadSent`] or [`Event::PayloadFailed`] follows. An answer
    /// arrives later in [`Policy::payload_received`], or
    /// [`Event::NotSupported`]; the protocol inside the payload defines how long
    /// to wait. Do not ask anything else meanwhile. A plug needs
    /// [`Query::CableIdentity`] first, and only the near one takes part in
    /// authentication.
    SendPayload(ModeTarget, PayloadKind),
    /// Only as DFP: have the partner or a plug of an active cable enter a USB
    /// mode. [`Event::EnterUsb`] follows. A USB4 host sends this after the
    /// first [`Event::Contract`], after becoming DFP and after a Data Reset. Do
    /// so right at the event: the 500 ms of tEnterUSB began with the first
    /// offer, the Accept of the swap or the end of the Data Reset (§7.31.17).
    /// USB Type-C defines whether the plugs or the partner come first. After a
    /// refusal the engine keeps 100 ms of distance (§7.4.5). A USB4 device should
    /// give it this time before it starts anything itself (§7.31.17). A plug needs
    /// [`Query::CableIdentity`] first, and again whenever this port has started to
    /// source VCONN. A plug leaves its USB mode after [`Event::CableSyncFailed`].
    EnterUsb(ModeTarget, EnterUsb),
    /// Reset the USB connection and all Alternate Modes, and power-cycle the
    /// cable's electronics, without touching VBUS (§7.1.2). Needs
    /// [`Policy::supports_data_reset`]. [`Event::DataReset`] follows if the
    /// partner agrees.
    /// A DFP has to bring up VCONN in the end. If that has failed before, the Data
    /// Reset fails too, with [`Error::DataResetFailed`], so do not send this after
    /// every attach.
    ResetData,
    /// Leave EPR Mode. The engine first withdraws the EPR supplies and
    /// negotiates an SPR contract if an EPR one is active (§7.30.5).
    ExitEpr,
    HardReset,
}

/// Policy notifications in protocol order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// The partner acknowledged none of nCapsCount advertisements, so it has
    /// no USB PD. VBUS stays at 5 V and the USB Type-C Current. The engine
    /// keeps offering at a low rate.
    NoPartner,
    /// Accept was acknowledged. [`Supply::transition`] follows.
    Transition(Request),
    /// PS_RDY was acknowledged: the contract is in force. Check
    /// [`Request::capability_mismatch`] to learn whether the sink wants more.
    /// If the next [`Policy::offer`] differs, the engine advertises it
    /// (§7.9.2.1).
    Contract(Request),
    /// A valid Request that was answered with Wait or Reject. Carries the
    /// answer that was sent, which can be Reject although policy chose Wait.
    Refused(Request, Decision),
    NotSupported,
    /// The partner refused a query or a swap.
    Rejected,
    /// The partner asked to retry the swap later.
    Wait,
    /// A local command was stale or not permitted in this state; nothing sent.
    InvalidCommand,
    /// An exchange was displaced by incoming traffic or cable recovery.
    Interrupted,
    QueryTimeout,
    Reply(Reply),
    /// Sink alert; policy decides which information to query (Table 7.9).
    Alert(Alert),
    /// GoodCRC received. Clear only the reported Alert bits (§7.14.1).
    AlertSent(SourceAlert),
    /// Normal end of the Get_Status wait, including timeout.
    AlertFinished,
    /// GoodCRC received for this local Status. Clear only these event flags.
    StatusSent(Status),
    /// The plug did not resynchronize; a Cable Reset follows.
    CableSyncFailed(CablePlug, CableSyncError),
    /// Whether this port supplies VCONN has changed: by VCONN_Swap, also if the
    /// partner does not know that message and so leaves VCONN to this port
    /// (§7.13), or in a Data Reset. `false` at the start means that VCONN could
    /// not be switched on. The port then still counts as the VCONN Source, and
    /// tries again every second in a PD 3.x contract.
    VconnSource(bool),
    /// This port is now the DFP (USB host) or UFP (device), after a DR_Swap or
    /// because a Hard Reset undid one. Discover the partner again.
    DataRole(DataRole),
    Mode(ModeEvent),
    /// The receiver has got all of a payload.
    PayloadSent(ModeTarget, PayloadKind),
    /// It has not, or not all of it: the receiver may not support this kind, or
    /// something else came in between.
    PayloadFailed(ModeTarget, PayloadKind),
    /// Who has answered [`Command::EnterUsb`], and how.
    EnterUsb(ModeTarget, UsbAnswer),
    /// Either side has asked for a Data Reset.
    DataReset(DataReset),
    EnteredEpr,
    /// The sink asked for EPR Mode and was refused. Both ports stay in SPR.
    EnterFailed(EnterFailure),
    ExitedEpr,
    /// SOP counters reset. The supply stays as it is; a new offer follows. A
    /// local exchange in progress ends here, without an event of its own.
    SoftReset,
    /// The contract ended. VBUS is about to be removed and then restored. A
    /// local exchange in progress ends here, and so does a waiting command.
    HardReset,
}

/// Local device policy. Keep every callback except `command` synchronous and
/// bounded: the source has at most tReceiverResponse (15 ms) to respond.
pub trait Policy {
    /// What the port can supply right now, before any cable limit. Read before
    /// every advertisement; the engine lowers it to what the cable carries and
    /// leaves out supplies the partner cannot use.
    fn offer(&mut self) -> Offer;

    /// The last word on a Request that fits the offer. The engine rejects or
    /// resets on anything else without asking.
    fn evaluate(&mut self, _request: &Request) -> Decision {
        Decision::Accept
    }

    fn event(&mut self, event: Event);

    /// May the port enter EPR Mode now? False answers "unable at this time",
    /// after which the sink may ask again.
    fn enter_epr(&mut self) -> bool {
        true
    }

    /// Take this data role at the partner's request? The new role applies as
    /// soon as [`Event::DataRole`] arrives. Requires PHY opt-in too. While modes
    /// are active in the cable the engine answers Wait: exit them first.
    fn accept_data_role_swap(&mut self, _role: DataRole) -> bool {
        false
    }

    /// Local Discover Identity response, read once at startup. USB3 and USB4
    /// ports, and ports with Alternate Modes, must provide one (§8.6.1.1). None
    /// sends NAK.
    fn identity(&self) -> Option<PortIdentity> {
        None
    }

    /// Alternate Modes that the port offers as UFP, on SOP. Keep the list stable
    /// during attachment, and announce it in [`Self::identity`].
    fn modes(&self) -> &[SvidModes<'_>] {
        &[]
    }

    /// The DFP wants to enter one of [`Self::modes`]. Get the pins ready and
    /// resolve to [`ModeDecision::Entered`], or refuse. The engine drops the
    /// future after about 20 ms and answers BUSY, or earlier if a reset or
    /// another message comes in. Undo everything then.
    /// [`ModeEvent::Entered`] confirms the entry; [`ModeEvent::Exited`] ends it,
    /// even if the confirmation never came.
    fn enter_mode(
        &mut self,
        _mode: AltMode,
        _vdo: Option<u32>,
    ) -> impl Future<Output = ModeDecision> {
        ready(ModeDecision::Nak)
    }

    /// Resolve as soon as the pins of a mode that has just ended are in USB
    /// operation or in the USB Safe State. The answer to Exit Mode waits for
    /// this, but at most about 20 ms (§8.6.5).
    fn pins_safe(&mut self) -> impl Future<Output = ()> {
        ready(())
    }

    /// A structured command that the SVID of one of [`Self::modes`], or of an
    /// active mode, defines. The answer is due within about 10 ms, else the
    /// engine sends BUSY.
    fn svid_command(
        &mut self,
        _request: VdmHeader,
        _vdos: &[u32],
    ) -> impl Future<Output = VdmAnswer> {
        ready(VdmAnswer::Nak)
    }

    /// The DFP sent an unstructured VDM for an active mode (§8.4).
    fn vendor_message(&mut self, _message: VendorMessage) -> VendorAnswer {
        VendorAnswer::NotSupported
    }

    /// What to send when the engine wants to transmit a payload of this kind:
    /// for [`Command::SendPayload`] or [`PayloadAnswer::Reply`]. At most 260
    /// bytes. The engine reads it again for every chunk, so keep it unchanged
    /// until [`Event::PayloadSent`] or [`Event::PayloadFailed`].
    fn payload(&self, _to: ModeTarget, _kind: PayloadKind) -> &[u8] {
        &[]
    }

    /// The partner or a plug has sent a complete payload: a message of USB
    /// Type-C Authentication or of USB PD Firmware Update, or extended vendor
    /// data (§§7.27, 7.28, 6.5.20). The content comes from outside: check it. A
    /// port that supports one of the protocols answers its requests. The answer
    /// to a plug is ignored.
    fn payload_received(
        &mut self,
        _from: ModeTarget,
        _kind: PayloadKind,
        _data: &[u8],
    ) -> PayloadAnswer {
        PayloadAnswer::NotSupported
    }

    /// The DFP asks this port to enter a USB mode (§7.29). USB4 ports must not
    /// answer [`UsbDecision::NotSupported`].
    fn enter_usb(&mut self, _request: EnterUsb) -> UsbDecision {
        UsbDecision::NotSupported
    }

    /// Can the application reset its USB connection on [`Event::DataReset`]?
    /// USB4 ports must. If not, the engine answers Not_Supported. Needs
    /// `Phy::VCONN_SWAP`: the DFP power-cycles VCONN (§4.6).
    fn supports_data_reset(&self) -> bool {
        false
    }

    /// Port manufacturer string, up to 21 bytes without the NUL terminator.
    fn manufacturer_name(&self) -> &[u8] {
        &[]
    }

    /// Snapshot of a slot advertised in `extended.battery_info`. Fixed
    /// batteries must be present.
    fn battery(&self, _slot: BatteryRef) -> BatterySnapshot {
        BatterySnapshot::EMPTY
    }

    /// Local agency records, at most 12 distinct countries.
    fn country_info(&self) -> &[CountryInfo] {
        &[]
    }

    /// Current local snapshot for Get_Status. Keep events latched until
    /// [`Event::StatusSent`]. None declines the request, except that a port
    /// offering PPS must answer (§7.14) and then reports no events.
    fn status(&self) -> Option<Status> {
        None
    }

    /// Measured PPS output for Get_PPS_Status. The default reports that the
    /// port does not measure it.
    fn pps_status(&self) -> PpsStatus {
        PpsStatus::UNSUPPORTED
    }

    /// Must be cancel-safe: incoming traffic and protocol timers take priority.
    /// A hard reset also preempts every wait. During waits one other command
    /// can queue; further commands receive nothing but [`Event::InvalidCommand`].
    /// The same goes for BIST Test Data Mode and power role swaps, where only
    /// [`Command::HardReset`] is accepted.
    fn command(&mut self) -> impl Future<Output = Command> {
        pending()
    }
}

/// Terminal conditions. On return the application must remove VBUS and VCONN
/// and perform USB Type-C error recovery.
#[derive(Debug, thiserror::Error)]
pub enum Error<P, S> {
    #[error("invalid source configuration")]
    InvalidConfig,
    #[error("PHY failure")]
    Phy(P),
    #[error("power supply failure")]
    Supply(S),
    /// VBUS missed vSafe0V or vSafe5V during a Hard Reset.
    #[error("VBUS did not reach its default level in time")]
    SupplyTimeout,
    #[error("both ports are DFP; Type-C error recovery required")]
    DataRoleConflict,
    /// A Data Reset stopped halfway (§9.2.6).
    #[error("data reset failed; Type-C error recovery required")]
    DataResetFailed,
    /// A partner that used PD on this attachment no longer answers, even after
    /// nHardResetCount Hard Resets (§9.2.3.4).
    #[error("sink did not respond after hard reset retries")]
    NoResponse,
    /// Hard Reset Signaling was not sent, or VCONN could not be verified off
    /// during the reset. VBUS and VCONN may still be on.
    #[error("could not complete hard reset")]
    HardResetFailed,
}
