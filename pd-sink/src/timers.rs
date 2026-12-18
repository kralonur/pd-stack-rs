//! Timers of a sink (USB PD R3.3 V1.0, Table 7.10). Use nominal values where
//! specified.

use embassy_time::Duration;
pub use pd_protocol::timers::REPEAT;

/// tTypeCSinkWaitCap, from VBUS present or reset/entry/exit completion.
pub const WAIT_CAP: Duration = Duration::from_millis(465);
/// Local policy: how long to wait for VCONN, which should be here before a Fast
/// Role Swap, after the source has asked for patience or not answered.
pub const VCONN_WAIT: Duration = Duration::from_millis(500);
/// tPSTransition, from Accept to PS_RDY in SPR mode.
pub const SPR_TRANSITION: Duration = Duration::from_millis(500);
/// tPSTransition in EPR mode, including requests for SPR objects.
pub const EPR_TRANSITION: Duration = Duration::from_millis(925);
/// Local PPS refresh policy: two opportunities (4 s and 8 s) plus 2 s of
/// margin for contention before the 10 s tPPSRequest maximum (Table 7.10).
pub const PPS_REFRESH: Duration = Duration::from_secs(4);
/// tEnterEPR, for the entire entry sequence, not each response individually.
pub const ENTER_EPR: Duration = Duration::from_millis(500);
/// tSinkEPRKeepAlive, while idle in PE_SNK_Ready.
pub const KEEP_ALIVE: Duration = Duration::from_millis(375);
/// Local command wait budget, not a PD timer. Allow five maximum tSinkTx
/// intervals (20 ms each) for an incoming source AMS before deferring.
pub const ARBITRATION_WAIT: Duration = Duration::from_millis(100);
/// Recheck a blocked transmission once per tSinkDelay, still listening for SOP.
pub const CHECK_RP: Duration = Duration::from_millis(5);
/// Upper bound for observing VBUS fall: tPSHardReset + tSafe0V (Table 4.9).
pub const VBUS_OFF: Duration = Duration::from_millis(35 + 650);
/// Listen for what displaced a message, or for the answer to a Request without
/// a GoodCRC. Leave time for a Soft_Reset within tProtErrSoftReset (15 ms).
pub const EARLY_ANSWER: Duration = Duration::from_millis(10);
/// Nothing valid arrives while VBUS is off, for at least tSrcRecover (660 ms).
pub const DISCARD: Duration = Duration::from_millis(20);
/// From the disconnect threshold, allow tSafe0V, worst-case EPR tSrcRecover
/// and tSrcTurnOn (Tables 4.7 and 4.9).
pub const VBUS_ON: Duration = Duration::from_millis(650 + 1425 + 275);
