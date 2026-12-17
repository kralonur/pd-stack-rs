//! PHY interface between a USB PD port controller and the protocol layer.
//!
//! The PHY owns everything below the Message boundary (USB PD R3.3 V1.0,
//! chapter 5): BMC, CRC, GoodCRC replies, CRCReceiveTimer and the nRetryCount
//! retries (section 7.31.1, Table 7.12). The protocol layer above owns
//! MessageID counters, duplicate detection and every other timer of section 7.31.
//!
//! USB Type-C attach and detach detection is out of scope: the caller starts
//! the policy engine on attach and drops it on detach.
#![no_std]

pub mod software;

use core::future::Future;
pub use embassy_time::Instant;
use pd_message::{DataRole, PowerRole};

/// The port roles in every SOP header this port sends, GoodCRC included
/// (Table 6.2). SOP′ and SOP″ headers carry no port roles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Roles {
    pub power: PowerRole,
    pub data: DataRole,
}

impl Roles {
    /// Roles after attaching with Rd: Sink and UFP.
    pub const SINK: Self = Self {
        power: PowerRole::Sink,
        data: DataRole::Ufp,
    };
    /// Roles after attaching with Rp: Source and DFP.
    pub const SOURCE: Self = Self {
        power: PowerRole::Source,
        data: DataRole::Dfp,
    };
}

/// Packet start type (SOP*, Figure 6.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Sop {
    /// SOP: Port Partner.
    Sop,
    /// SOP': near Cable Plug.
    SopPrime,
    /// SOP'': far Cable Plug.
    SopDoublePrime,
}

/// A received frame: the bytes between SOP* and CRC were written to the
/// caller's buffer, the CRC was checked and GoodCRC was sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Received {
    /// Packet start type of the frame.
    pub sop: Sop,
    /// Frame length in bytes, header included.
    pub len: usize,
    /// End of the GoodCRC sent for this frame, not when a queued frame was
    /// dequeued. Use the same monotonic clock as [`Phy::transmit`].
    pub acknowledged_at: Instant,
}

/// Whether a last-moment Rp check applies to this transmission (§7.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxMode {
    /// First packet of a sink-initiated AMS under PD 3.x collision avoidance.
    /// A source controls Rp itself and never uses this mode.
    StartAms,
    /// Responses, continuations, recovery, PD 2.0 partner traffic and
    /// everything a source sends.
    Normal,
}

/// Receive failures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum RxError<E> {
    /// Hard Reset Signaling was received (section 7.1.3).
    #[error("hard reset received")]
    HardReset,
    /// The Fast Role Swap signal was detected, see
    /// [`SinkPhy::watch_fast_role_swap`]. Frames received before it are void.
    #[error("fast role swap signaled")]
    FastRoleSwap,
    /// Controller or bus failure.
    #[error("phy failure")]
    Phy(E),
}

/// Transmit failures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum TxError<E> {
    /// Malformed outgoing message, or an attempt to wait for a GoodCRC to a GoodCRC.
    #[error("invalid transmit frame")]
    InvalidFrame,
    /// No GoodCRC after nRetryCount retries (section 7.31.1). The protocol
    /// layer decides whether to reset, including the SOP′ discovery exception.
    #[error("no goodcrc")]
    NoGoodCrc,
    /// Only for [`TxMode::StartAms`]: permission was lost **before** queuing
    /// anything. No MessageID was consumed. Never use for a queued discard.
    #[error("transmission deferred")]
    Deferred,
    /// Transmission abandoned because an SOP frame arrived first (section 7.3);
    /// that frame is returned by the next `receive`. This includes repeats of
    /// an earlier frame, which void nothing (Figure 9.10): the protocol layer
    /// recognizes them and submits the same frame again.
    #[error("discarded")]
    Discarded,
    /// Hard Reset Signaling was received before or during transmission.
    #[error("hard reset received")]
    HardReset,
    /// The Fast Role Swap signal was detected before or during transmission,
    /// see [`SinkPhy::watch_fast_role_swap`].
    #[error("fast role swap signaled")]
    FastRoleSwap,
    /// Controller or bus failure.
    #[error("phy failure")]
    Phy(E),
}

/// The USB PD controller functions both power roles need. Also implement
/// [`SinkPhy`] to run a sink, [`SourcePhy`] to run a source, or both.
pub trait Phy {
    /// Controller or bus error.
    type Error: core::fmt::Debug;

    /// Opt in only if the controller can exchange unpadded SOP frames up to
    /// [`pd_message::MAX_FRAME_LEN`] bytes and disable retries for unchunked
    /// data blocks above 26 bytes (§7.32.2). Keep stable for the attachment.
    /// SOP′ and SOP″ always use chunked extended messages.
    fn supports_unchunked(&self) -> bool {
        false
    }

    /// Set only if the PHY implements `set_vconn`, SOP′ transactions and
    /// automatic VCONN shutoff on detach, error recovery and hard reset.
    const VCONN_SWAP: bool = false;

    /// Also supports transmitting, receiving and acknowledging SOP″ while
    /// sourcing VCONN. Used only for a confirmed second active-cable controller.
    const SOP_DOUBLE_PRIME: bool = false;

    /// Switch power to the unused CC pin and enable/disable SOP′ reception
    /// and GoodCRC accordingly. Return only when the requested state is
    /// verified: off means below vRaReconnect, so that the plugs of a cable see
    /// a power cycle. Leave time for PS_RDY within tVconnSourceOn (50 ms); shut
    /// off within tVconnSourceOff (25 ms), Table 7.10. In a Data Reset, VCONN
    /// has to fall below vVconnDischarge as well, stay there for 10 ms
    /// (tVCONNReapplied) and be back 25 ms after it went off (tVCONNPowerCycle,
    /// Table 4.9). The engine waits for the 10 ms after this returns.
    /// Return [`TxError::HardReset`] or [`TxError::FastRoleSwap`] at once if one of
    /// them happens, with VCONN as it is: the engine switches it again. Return
    /// [`TxError::Discarded`] if VCONN does not come up, for example because of a
    /// short circuit: a source carries on without it and tries again later, but
    /// a swap ends in a Hard Reset. Do not take longer than 100 ms for that: the
    /// first offer of a source waits, and a sink may reset a source that is silent
    /// for 310 ms (tTypeCSinkWaitCap).
    fn set_vconn(
        &mut self,
        _enabled: bool,
    ) -> impl Future<Output = Result<(), TxError<Self::Error>>> {
        async { Err(TxError::Discarded) }
    }

    /// Set only if `set_roles` works while connected. Without it the port
    /// keeps the data role it attached with and refuses DR_Swap.
    const DATA_ROLE_SWAP: bool = false;

    /// Use these roles in every GoodCRC on SOP from now on. Rp, Rd, VBUS and
    /// VCONN stay as they are. Called at the start of a run, right after the
    /// Accept of a DR_Swap, and on a Hard Reset, after which Rp again means DFP
    /// and Rd UFP. Only used with [`Self::DATA_ROLE_SWAP`].
    fn set_roles(&mut self, _roles: Roles) -> impl Future<Output = Result<(), Self::Error>> {
        async { Ok(()) }
    }

    /// Send Cable Reset Signaling (section 7.1.4), which only a DFP may do, and
    /// return when it is on the wire. Used after a plug failed a Soft_Reset.
    /// Without controller support keep the default, `Err(TxError::Discarded)`.
    fn transmit_cable_reset(&mut self) -> impl Future<Output = Result<(), TxError<Self::Error>>> {
        async { Err(TxError::Discarded) }
    }

    /// Waits for the next frame, writing it to `buf`. Duplicate filtering is
    /// not expected; MessageID checks belong to the protocol layer.
    ///
    /// Must be cancel-safe: the protocol layer races this future against
    /// timers, and dropping it before it completes must not lose a frame
    /// that was already acknowledged with GoodCRC.
    fn receive(
        &mut self,
        buf: &mut [u8],
    ) -> impl Future<Output = Result<Received, RxError<Self::Error>>>;

    /// Sends `frame` (header onwards, no CRC) on `sop` and returns once its
    /// GoodCRC with a matching MessageID was received. Use the revision in
    /// the outbound header for retries, independently for each SOP type.
    /// Ignore the revision bits in received GoodCRC (§6.1.3). Controllers
    /// without automatic retries can use [`software::transmit`].
    ///
    /// Return the instant of the GoodCRC EOP, before any further controller
    /// work (§7.31.2). Timestamp each RX/TX completion individually. Without
    /// hardware timestamps, sample [`Instant::now`] at the earliest reliable
    /// observation, not after draining a FIFO or releasing a bus.
    ///
    /// For [`TxMode::StartAms`], ensure SinkTxOK still holds at submission.
    /// If not, return [`TxError::Deferred`] without queuing this packet.
    fn transmit(
        &mut self,
        sop: Sop,
        frame: &[u8],
        mode: TxMode,
    ) -> impl Future<Output = Result<Instant, TxError<Self::Error>>>;

    /// Sends Hard Reset Signaling (section 7.1.3) and returns when it is on the
    /// wire. Discard frames that are still queued, as for a received Hard Reset.
    /// Return [`TxError::FastRoleSwap`] only if it was not sent. Once it is on the
    /// wire, finish it, and leave a signal of the own hardware to the next call.
    /// The protocol layer also ignores frames acknowledged before it.
    fn transmit_hard_reset(&mut self) -> impl Future<Output = Result<(), TxError<Self::Error>>>;

    /// BIST Carrier Mode (section 5.4.1): transmits the BMC carrier for
    /// tBISTContMode (section 7.31.6.2) and returns after it stopped. PHYs without carrier
    /// support return `Err(TxError::Discarded)`, the default.
    fn transmit_bist_carrier(&mut self) -> impl Future<Output = Result<(), TxError<Self::Error>>> {
        async { Err(TxError::Discarded) }
    }
}

/// A PHY that can sense the source's Rp and VBUS. Configure the controller
/// for [`Roles::SINK`].
pub trait SinkPhy: Phy {
    /// True when the Source presents Rp = SinkTxOK (3 A at 5 V), so a Sink may
    /// start an AMS under Revision 3.x collision avoidance (sections 5.2.2, 7.2).
    /// Return a sample promptly; do not wait for permission here. The engine
    /// must service incoming frames and resets while permission is withheld.
    /// If Rp cannot be measured, return `Ok(false)` rather than guessing.
    fn sink_tx_ok(&mut self) -> impl Future<Output = Result<bool, Self::Error>>;

    /// Resolves once VBUS presence equals `present` (vSafe5V when true, below
    /// the disconnect threshold when false). Must be cancel-safe. VBUS drops and
    /// returns without a Detach.
    fn wait_for_vbus(&mut self, present: bool) -> impl Future<Output = Result<(), Self::Error>>;

    /// Set only if `watch_fast_role_swap` works. Used by dual-role ports.
    const FAST_ROLE_SWAP: bool = false;

    /// Watch CC for the Fast Role Swap signal (section 10.4.1), or stop. Report
    /// one that lasts at least tFRSwapRx (30 to 50 µs) as
    /// [`RxError::FastRoleSwap`] or [`TxError::FastRoleSwap`], once, from
    /// whichever call comes first, and stop watching. Do not report it for a
    /// transmission that had already got its GoodCRC.
    ///
    /// Frames from before the signal are void, but keep them for [`Phy::receive`],
    /// with their time: the partner knows that they arrived. An Accept or PS_RDY
    /// among them may have changed the data roles or the VCONN Source. But drop one
    /// whose GoodCRC was still on the line, since the partner did not hear that.
    ///
    /// The power path cannot wait for the engine: while this is on, the
    /// hardware has to react to the signal by itself. It stops sinking at once
    /// and sources vSafe5V within 150 µs (tSrcFRSwap) of VBUS falling to it.
    ///
    /// The engine stops the watch when the contract ends in another way. That
    /// also voids a signal that has not been reported yet, and the power path
    /// must not source VBUS any more.
    fn watch_fast_role_swap(&mut self, _on: bool) -> impl Future<Output = Result<(), Self::Error>> {
        async { Ok(()) }
    }
}

/// The pull-up a source presents on CC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rp {
    /// The port's own USB Type-C Current advertisement. Used outside an
    /// Explicit Contract, when Rp still tells the sink what it may draw.
    TypeC,
    /// 1.5 A at 5 V: the sink must not start an AMS (Table 5.1).
    SinkTxNg,
    /// 3 A at 5 V: the sink may start an AMS (Table 5.1).
    SinkTxOk,
}

/// A PHY that can present Rp. Configure the controller for [`Roles::SOURCE`].
/// VBUS belongs to the power supply, not to this trait.
pub trait SourcePhy: Phy {
    /// Present `rp` and return once it is applied. The engine starts tSinkTx
    /// when this returns. Attach detection must keep treating every value as a
    /// source termination.
    fn set_rp(&mut self, rp: Rp) -> impl Future<Output = Result<(), Self::Error>>;
}

/// A PHY that can change between Rp and Rd while it stays connected, for a
/// dual-role port. [`Phy::DATA_ROLE_SWAP`] is mandatory here: after a power role
/// swap a source can be the UFP and a sink the DFP.
pub trait DualRolePhy: SinkPhy + SourcePhy {
    /// Set only if `signal_fast_role_swap` works.
    const FAST_ROLE_SWAP_SIGNAL: bool = false;

    /// Present [`Rp::TypeC`] as a source or Rd as a sink, and use `roles` in
    /// every GoodCRC on SOP from now on. VBUS and VCONN stay as they are. Return
    /// once all that is applied. Called at the start of a run as well, when Rp
    /// or Rd may already be right.
    ///
    /// Attach detection must neither take this nor the partner's change, which
    /// comes earlier or later, for a Detach.
    fn set_power_role(&mut self, roles: Roles) -> impl Future<Output = Result<(), Self::Error>>;

    /// Send the Fast Role Swap signal: pull CC low for tFRSwapTx, 60 to 120 µs
    /// (section 10.4). Return the time of its leading edge. Keep what has arrived for
    /// [`Phy::receive`], as for [`SinkPhy::watch_fast_role_swap`]: a Hard Reset
    /// counts as well. Only for a port that announces Fast Role Swap in its sink
    /// capabilities.
    ///
    /// The hardware may also signal by itself when it loses its power as a source.
    /// It must not do so when the engine has VBUS switched off, as in a Hard Reset or
    /// a Power Role Swap. Report the signal like that of the partner, before any
    /// FR_Swap: it ends a transmission that has not got its GoodCRC yet. The engine
    /// then calls this function, which only returns the time.
    ///
    /// There is one signal for one loss of power. If the engine was the first to
    /// call this, that counts as the report, and the hardware must not signal any
    /// more. A signal is settled when this has returned its time, and at the latest
    /// when Rp becomes [`Rp::TypeC`] again, even if nobody has read the report. After
    /// that a call sends a new one.
    ///
    /// Without an Explicit Contract nobody answers the signal. The run ends in Type-C
    /// Error Recovery then. Only from a Hard Reset until Rp becomes [`Rp::TypeC`]
    /// again it carries on: it is up to the supply to report that VBUS cannot come
    /// back.
    fn signal_fast_role_swap(&mut self) -> impl Future<Output = Result<Instant, Self::Error>> {
        async { Ok(Instant::now()) }
    }
}
