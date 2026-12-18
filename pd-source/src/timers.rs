//! Timers of a source (USB PD R3.3 V1.0, Tables 4.7, 4.9 and 7.10). Use nominal
//! values where specified, and stay clear of limits the sink enforces.

use embassy_time::Duration;
pub use pd_protocol::timers::{REPEAT, RESPONSE};

/// tSrcTurnOn: from vSafe0V to vSafe5V.
pub const TURN_ON: Duration = Duration::from_millis(275);
/// tSafe0V: from the start of the discharge.
pub const SAFE_0V: Duration = Duration::from_millis(650);
/// tSrcRecover, 0.66–1.0 s, before VBUS may return after a Hard Reset.
pub const RECOVER_SPR: Duration = Duration::from_millis(800);
/// tSrcRecover in EPR Mode, 1.085–1.425 s.
pub const RECOVER_EPR: Duration = Duration::from_millis(1_250);
/// tPSHardReset, 25–35 ms: let the sink see the signaling first.
pub const PS_HARD_RESET: Duration = Duration::from_millis(30);
/// tFirstSourceCap is 250 ms at most. Leave time for transmission and retries.
pub const FIRST_CAP: Duration = Duration::from_millis(230);
/// tSwapSourceStart: the new sink needs at least 20 ms before it listens.
pub const SWAP_START: Duration = Duration::from_millis(25);
/// tTypeCSendSourceCap, 100–200 ms between unanswered advertisements.
pub const SEND_CAP: Duration = Duration::from_millis(150);
/// tTypeCSendSourceCapIdle, 0.1–5 s, for a partner that never answered.
pub const SEND_CAP_IDLE: Duration = Duration::from_millis(2_000);
/// tNoResponse, 4.5–5.5 s from Hard Reset to an acknowledged advertisement.
pub const NO_RESPONSE: Duration = Duration::from_millis(5_000);
/// tSinkTx, 16–20 ms between SinkTxNG and the first message of an AMS.
pub const SINK_TX: Duration = Duration::from_millis(18);
/// tPPSTimeout, 12–15 s without an AMS under a PPS contract.
pub const PPS_TIMEOUT: Duration = Duration::from_millis(13_500);
/// tSourceEPRKeepAlive, 0.75–1.0 s without SOP traffic in EPR Mode.
pub const KEEP_ALIVE: Duration = Duration::from_millis(875);
/// The sink allows tEnterEPR (450–550 ms) for the whole entry. Give up on the
/// cable early enough to still report why.
pub const ENTER_EPR: Duration = Duration::from_millis(400);
/// Worst case for one Discover Identity on SOP′, retries included.
pub const DISCOVERY_SLOT: Duration = Duration::from_millis(40);
/// From VCONN_Swap to the plug's answer: tReceiverResponse, tVconnSourceOn and
/// tVCONNStable first.
pub const VCONN_AND_DISCOVERY: Duration = Duration::from_millis(15 + 50 + 50 + 40);
/// Local policy: how long to leave VCONN off after it has failed.
pub const VCONN_FAILED: Duration = Duration::from_millis(1_000);
