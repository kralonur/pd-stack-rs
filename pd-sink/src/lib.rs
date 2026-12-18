//! Allocation-free, async USB PD sink (R3.3 V1.0). One [`run`] per attach.
//!
//! The application owns Type-C attachment, electrical limits and power-path
//! switching. The PHY owns GoodCRC and retries. The sink owns all SOP traffic
//! between them. Provide an `embassy-time` driver; no particular executor is
//! required. Drop the run future on detach and return the load to default.
#![no_std]

#[doc(hidden)]
pub mod dual;
mod engine;
mod power;
mod timers;

use core::future::{Future, pending, ready};
use pd_message::country::{CountryCode, CountryCodes, CountryInfo};
use pd_message::enter_usb::EnterUsb;
use pd_message::epr_mode::EnterFailure;
use pd_message::message::Objects;
use pd_message::status::{
    Alert, BatteryCapabilities, BatteryRef, BatterySnapshot, BatteryStatus, CableStatus,
    ManufacturerInfo, PartnerSinkCaps, PpsStatus, Revision, SinkAlert, SourceCapsExtended,
    SourceInfo, Status,
};
use pd_message::vdm::{CableIdentity, Identity, Modes, PortIdentity, SvidModes, VdmHeader};

pub use engine::run;
pub use pd_message::DataRole;
pub use pd_protocol::{
    AltMode, CablePlug, CableSyncError, DataReset, DiscoveredSvid, DiscoveryTarget,
    MAX_ACTIVE_MODES, Mode, ModeCommand, ModeDecision, ModeEntry, ModeError, ModeEvent, ModeTarget,
    PayloadAnswer, PayloadKind, SvidCommand, Svids, UsbAnswer, UsbDecision, VdmAnswer,
    VendorAnswer, VendorMessage,
};
pub use power::{Capabilities, Config, Demand, Request, Standby};

/// Application-initiated operations, serviced between atomic message sequences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// Change the operating point without waiting for a new advertisement.
    /// In PD 3.x, do not reuse a rejected RDO until fresh capabilities or
    /// a new contract. After two distinct rejections request fresh capabilities
    /// with [`Command::GetSourceCapabilities`].
    Request(Request),
    /// Fetch and evaluate a fresh advertisement for the current mode.
    GetSourceCapabilities,
    /// Read EPR capabilities while staying in SPR. Requires a local EPR sink.
    GetEprOffer,
    /// Read SPR capabilities while staying in EPR (§9.2.4.12).
    GetSprOffer,
    /// Report a detected change. Only Status-related events require a
    /// Status provider. After an acknowledged button press send its release.
    SendAlert(SinkAlert),
    GetStatus,
    /// Read actual voltage and current while a PPS contract is active.
    GetPpsStatus,
    GetSourceCapabilitiesExtended,
    GetSourceInfo,
    GetRevision,
    GetManufacturerInfo,
    GetCountryCodes,
    GetCountryInfo(CountryCode),
    /// Query the manufacturer of a battery behind the partner, not the port.
    GetBatteryManufacturerInfo(BatteryRef),
    GetBatteryCapabilities(BatteryRef),
    GetBatteryStatus(BatteryRef),
    /// Read a dual-role partner's sink PDOs without changing power roles.
    GetSinkCapabilities,
    /// The same for EPR, for a dual-role port that could be an EPR source.
    GetEprSinkCapabilities,
    /// Read a dual-role partner’s extended sink information (§7.19.3).
    GetSinkCapabilitiesExtended,
    /// Identify the port partner (SOP), not the cable.
    DiscoverIdentity,
    /// Opt-in VCONN handoff. Never swaps VBUS or data roles.
    SwapVconn,
    /// Ask the partner to exchange DFP and UFP. Needs a PHY with
    /// `DATA_ROLE_SWAP` and no active Alternate Modes. Stop USB communication
    /// first: the swap is like a detach for USB (§7.12.1).
    SwapDataRole,
    /// Ask the partner to exchange source and sink. Only for a dual-role port,
    /// which `pd-drp` runs, and not in EPR Mode (§7.10).
    SwapPowerRole,
    /// Enter, exit or use an Alternate Mode. In PD 2.0 as well.
    Mode(ModeCommand),
    /// Send the data that [`Policy::payload`] holds for this kind, in PD 3.x.
    /// [`Event::PayloadSent`] or [`Event::PayloadFailed`] follows, or
    /// [`Event::Deferred`] if the source does not let this port begin. An answer
    /// arrives later in [`Policy::payload_received`], or
    /// [`Event::NotSupported`]; the protocol inside the payload defines how long
    /// to wait. Do not ask anything else meanwhile. A plug needs
    /// [`Command::DiscoverCable`] first, and only the near one takes part in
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
    /// [`Command::DiscoverCable`] first, and again whenever this port has started
    /// to source VCONN. A plug leaves its USB mode after
    /// [`Event::CableSyncFailed`].
    EnterUsb(ModeTarget, EnterUsb),
    /// Reset the USB connection and all Alternate Modes, and power-cycle the
    /// cable's electronics, without touching VBUS (§7.1.2). Needs
    /// [`Policy::supports_data_reset`]. [`Event::DataReset`] follows if the
    /// partner agrees.
    /// A DFP has to bring up VCONN in the end. If that has failed before, the Data
    /// Reset fails too, with [`Error::DataResetFailed`], so do not send this after
    /// every attach.
    ResetData,
    /// Identify the cable (SOP′). Requires VCONN ownership. If this port is the
    /// UFP and has taken VCONN by swap, a cable that stays silent, such as one
    /// without electronics, costs a Hard Reset (§9.2.26.2.4). So do not ask
    /// without need.
    DiscoverCable,
    /// Request one page after a modal identity ACK. Repeat while Svids::more().
    DiscoverSvids(DiscoveryTarget),
    /// Inspect, but do not enter, the modes for an advertised SVID.
    DiscoverModes(DiscoveredSvid),
    /// On SOP′, after discovering a PD 3.x cable.
    GetCableManufacturerInfo,
    /// Read the specification revision of an active cable on SOP′ (§7.25).
    GetCableRevision,
    /// On SOP′ or SOP″, after discovering a PD 3.x active cable.
    GetCableStatus(CablePlug),
    /// Requires an explicit contract with both EPR Capable bits set. If the source
    /// rejects the first Request in EPR Mode, a Hard Reset has to follow
    /// (§9.2.4.5), so do not send this after every contract without end.
    EnterEpr,
    /// First negotiate an SPR object (positions 1–7) while still in EPR mode.
    ExitEpr,
    HardReset,
}

/// Policy notifications in protocol order. Only `Contract` authorizes use of
/// the new supply. `Wait` and `Rejected` leave the previous contract in place.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Accept received. Apply any standby ceiling within 15 ms (§4.2.3).
    /// Even without standby, observe current reductions and do not increase
    /// the load until [`Event::Contract`] (§4.5).
    Transition {
        request: Request,
        standby: Option<Standby>,
    },
    /// PS_RDY received: the new operating point is available.
    Contract(Request),
    Wait,
    Rejected,
    NotSupported,
    /// A local command was stale or not permitted in this state; nothing sent.
    InvalidCommand,
    /// SinkTxOK was withheld or lost at submission. This command
    /// was not sent and won't be replayed. A prerequisite cable
    /// Soft_Reset may have completed. Periodic maintenance stays due.
    Deferred(Command),
    /// An exchange was displaced by incoming traffic or cable recovery.
    Interrupted,
    QueryTimeout,
    /// Source alert; policy decides which information to refresh (Table 7.9).
    Alert(Alert),
    /// GoodCRC received. Clear only the reported Alert bits (§7.14.1).
    AlertSent(SinkAlert),
    /// Normal end of the Get_Status wait, including timeout (§9.2.8.3.2).
    AlertFinished,
    /// GoodCRC received for this local Status. Clear only acknowledged event
    /// flags, preserving later changes and the real-time CV/CL indicator.
    StatusSent(Status),
    /// Partner snapshot; older 3.x ports may omit the Power fields.
    Status(Status),
    /// Informational EPR PDOs, zero-padded to preserve object positions.
    /// Inspect with [`pd_message::pdo::SourcePdo::list`]. Not a selectable
    /// offer: entry requires fresh capabilities (§6.5.17.1).
    EprOffer([u32; pd_protocol::MAX_PDOS]),
    /// Informational SPR PDOs; these do not replace the EPR offer.
    /// Pass `words.as_slice()` to [`pd_message::pdo::SourcePdo::list`].
    SprOffer(Objects),
    PpsStatus(PpsStatus),
    SourceCapabilitiesExtended(SourceCapsExtended),
    SourceInfo(SourceInfo),
    Revision(Revision),
    ManufacturerInfo(ManufacturerInfo),
    CountryCodes(CountryCodes),
    /// Response for the requested code, including the "Unsupported Code" sentinel.
    CountryInfo(CountryInfo),
    BatteryManufacturerInfo(BatteryRef, ManufacturerInfo),
    BatteryCapabilities(BatteryRef, BatteryCapabilities),
    BatteryStatus(BatteryRef, BatteryStatus),
    /// Partner sink PDOs; use [`pd_message::pdo::SinkFixed::first`] for flags
    /// and [`pd_message::pdo::SinkPdo::list`] for all supplies. A port that can
    /// do a Fast Role Swap asks a dual-role partner for them by itself (§10.2).
    SinkCapabilities(Objects),
    /// The same for EPR, zero-padded to preserve object positions.
    EprSinkCapabilities([u32; pd_protocol::MAX_PDOS]),
    SinkCapabilitiesExtended(PartnerSinkCaps),
    /// Inspect [`Identity::ufp_vdo`] and [`Identity::dfp_vdo`] independently.
    Identity(Identity),
    /// Physical details and active electronics are version-dependent.
    CableIdentity(CableIdentity),
    /// Report which plug failed before the required UFP Hard Reset.
    CableSyncFailed(CablePlug, CableSyncError),
    IdentityNak,
    IdentityBusy,
    Svids(Svids),
    Modes(DiscoveredSvid, Modes),
    /// NAK/BUSY during SVID or mode discovery.
    DiscoveryNak(DiscoveryTarget),
    DiscoveryBusy(DiscoveryTarget),
    CableManufacturerInfo(ManufacturerInfo),
    CableRevision(Revision),
    CableStatus(CablePlug, CableStatus),
    /// True once this sink has taken responsibility for VCONN: by VCONN_Swap, also
    /// if the source does not know that message and so leaves VCONN to the sink
    /// (§7.13), or in a Data Reset.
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
    /// Entry was acknowledged but failed. Remain in SPR. Only SourceUnable
    /// explicitly invites a retry; reserved reason codes report Unknown.
    EnterFailed(EnterFailure),
    ExitedEpr,
    /// SOP counters reset. The active supply remains in force until a new
    /// contract or Hard Reset. Recovery includes the ensuing negotiation. A
    /// local exchange in progress ends here, without an event of its own.
    SoftReset,
    /// Immediately return to the default load. All requests and VCONN ownership are lost.
    ///
    /// The source now cycles VBUS. This is not a detach: keep the engine running
    /// until VBUS has returned. The source may also miss the reset and keep VBUS
    /// up, so from the next [`Contract`](Self::Contract) on, a loss of VBUS is a
    /// detach again.
    HardReset,
}

/// Local device policy. Keep `select` and `event` synchronous and bounded:
/// the sink has at most tReceiverResponse (15 ms, Table 7.10) to respond.
/// A channel receiver fits `command`; do not block the engine sending events.
pub trait Policy {
    /// Choose an offer within the device's electrical limits. Returning `None`
    /// selects 5 V, capped at the lesser of the two first PDO currents, with
    /// Capability Mismatch set. A stale choice also falls back to 5 V.
    ///
    /// Use [`Capabilities::request`] for an exact demand on one object or
    /// [`Capabilities::request_up_to`] if less current is acceptable.
    /// For a load that accepts any fixed rail from 5 to 9 V at 1 A:
    /// ```
    /// use pd_message::units::{Milliamps, Millivolts};
    /// use pd_sink::{Capabilities, Request};
    ///
    /// fn choose(caps: &Capabilities) -> Option<Request> {
    ///     caps.highest_fixed(Millivolts(5_000)..=Millivolts(9_000), Milliamps(1_000), false)
    /// }
    /// ```
    fn select(&mut self, source: &Capabilities) -> Option<Request>;

    fn event(&mut self, event: Event);

    /// Local Discover Identity response, read once at startup. Select a
    /// plug or receptacle and match the first PDO's USB communications bit.
    /// USB3 and USB4 ports, and ports with Alternate Modes, must provide an
    /// identity (§8.6.1.1). None sends NAK.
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
    /// USB4 ports must. If not, the engine answers Not_Supported. As DFP this
    /// port also needs `Phy::VCONN_SWAP`: the DFP power-cycles VCONN (§4.6).
    fn supports_data_reset(&self) -> bool {
        false
    }

    /// Port manufacturer string, up to 21 bytes without the NUL terminator.
    /// VID and PID come from the local extended sink capabilities.
    fn manufacturer_name(&self) -> &[u8] {
        &[]
    }

    /// Snapshot of an advertised slot. Called for fixed batteries before
    /// PHY access and on demand. Fixed batteries must be present; return
    /// [`BatterySnapshot::EMPTY`] for unoccupied hot-swappable slots.
    fn battery(&self, _slot: BatteryRef) -> BatterySnapshot {
        BatterySnapshot::EMPTY
    }

    /// Local agency records, at most 12 distinct countries. Keep the list
    /// stable during attachment. The empty list disables both country AMSs.
    fn country_info(&self) -> &[CountryInfo] {
        &[]
    }

    /// Current local snapshot for Get_Status. None or invalid data declines
    /// the request. Keep events latched until [`Event::StatusSent`].
    fn status(&self) -> Option<Status> {
        None
    }

    /// No capabilities arrived within 465 ms of attach, or of a Reject, Wait
    /// or Soft_Reset before the first contract. Return true to send Hard
    /// Reset, which revives a PD source that stopped advertising but also
    /// cuts VBUS for up to about two seconds. Return false to stay at USB
    /// Type-C current and keep listening. The question repeats every 465 ms,
    /// so a depleted battery can delay the reset until it can carry the load.
    /// Not consulted once any Hard Reset has occurred on this attachment:
    /// retries are then mandatory (§9.2.4.3). They end when the source has
    /// refused four Requests without a contract in between: the engine then
    /// waits for a new offer at USB Type-C current.
    fn reset_silent_source(&mut self) -> bool {
        true
    }

    /// With an explicit contract, retry after tSinkRequest on Wait. Return
    /// false to require a new command instead. Periodic refresh still applies.
    /// A new offer or a reset cancels the retry, and with PD 2.0 any other message
    /// as well, without an event. If a PD 3.x source withholds SinkTxOK,
    /// [`Event::Deferred`] returns the Request.
    fn retry_after_wait(&mut self, _request: Request) -> bool {
        true
    }

    /// Allow taking VCONN at the partner's request. Requires PHY opt-in too.
    /// Relinquishing VCONN on request is mandatory (§7.13).
    fn accept_vconn_swap(&mut self) -> bool {
        false
    }

    /// Take this data role at the partner's request? The new role applies as
    /// soon as [`Event::DataRole`] arrives. Requires PHY opt-in too. While modes
    /// are active in the cable the engine answers Wait: exit them first.
    fn accept_data_role_swap(&mut self, _role: DataRole) -> bool {
        false
    }

    /// Must be cancel-safe: incoming traffic and protocol timers take priority.
    /// A hard reset also preempts response, chunk, retry and arbitration waits.
    /// During waits one other command can queue for revalidation in Ready;
    /// further commands receive nothing but [`Event::InvalidCommand`]. The same
    /// goes for BIST Test Data Mode and power role swaps, where only
    /// [`Command::HardReset`] is accepted.
    fn command(&mut self) -> impl Future<Output = Command> {
        pending()
    }
}

/// Terminal conditions. On return the application must remove the negotiated
/// load; protocol-level resets are handled internally. All except
/// [`Error::NoResponse`] are faults that need Type-C recovery.
#[derive(Debug, thiserror::Error)]
pub enum Error<E> {
    #[error("invalid sink capabilities")]
    InvalidConfig,
    #[error("PHY failure")]
    Phy(E),
    #[error("both ports are UFP; Type-C error recovery required")]
    DataRoleConflict,
    /// A Data Reset stopped halfway (§9.2.6).
    #[error("data reset failed; Type-C error recovery required")]
    DataResetFailed,
    /// The partner does not speak PD, e.g. a plain 5 V charger, or stopped
    /// responding. VBUS is at the default 5 V. This is not a fault: stay at
    /// USB Type-C current until detach, without calling [`run`] in a loop.
    #[error("source did not respond after hard reset retries")]
    NoResponse,
    #[error("could not transmit hard reset")]
    HardResetFailed,
    /// A PD source did not cycle VBUS, which may still be at a negotiated
    /// voltage.
    #[error("VBUS did not cycle after hard reset")]
    VbusTimeout,
}
