//! USB PD R3.3 V1.0, Table 7.10: timers that mean the same in both power
//! roles. Use nominal values where specified.

use embassy_time::Duration;

/// tSenderResponse, within the 27–50 ms window; start after GoodCRC.
pub const RESPONSE: Duration = Duration::from_millis(40);
/// PD 2.0 V1.3 §6.5.2 tSenderResponse (24–30 ms).
pub const LEGACY_RESPONSE: Duration = Duration::from_millis(27);
/// tReceiverResponse: an answer is due within this time.
pub const RECEIVER_RESPONSE: Duration = Duration::from_millis(15);
/// Time for a driver to hand over the frame that displaced a message.
pub const DISPLACED: Duration = Duration::from_millis(2);
/// USB Type-C tVCONNStable: allow the eMarker to power up before SOP′ (§8.6.1.2.1).
pub const VCONN_STABLE: Duration = Duration::from_millis(50);
/// tVDMSenderResponse (24–50 ms), also within the PD 2.0 24–30 ms range.
pub const VDM_RESPONSE: Duration = Duration::from_millis(27);
/// tVDMWaitModeEntry and tVDMWaitModeExit, 40–50 ms.
pub const MODE_ENTRY: Duration = Duration::from_millis(45);
pub const MODE_EXIT: Duration = Duration::from_millis(45);
/// Time for the application, so that the answer to Enter Mode or Exit Mode
/// starts within tVDMEnterMode or tVDMExitMode (25 ms).
pub const MODE_ANSWER: Duration = Duration::from_millis(22);
/// The same for other structured VDMs (tVDMReceiverResponse, 15 ms).
pub const VDM_ANSWER: Duration = Duration::from_millis(12);
/// tDiscoverIdentity, between SOP′ attempts without GoodCRC (§7.31.12.4).
pub const DISCOVER_IDENTITY: Duration = Duration::from_millis(45);
/// tVDMBusy, minimum delay before retrying a busy structured VDM.
pub const VDM_BUSY: Duration = Duration::from_millis(50);
/// tVconnSourceOn: the new VCONN source must send PS_RDY within this
/// interval after Accept (§7.13.1). Distinct from cable stabilization.
pub const VCONN_ON: Duration = Duration::from_millis(50);
/// tVconnSourceTimeout from Accept until PS_RDY during handoff.
pub const VCONN_TIMEOUT: Duration = Duration::from_millis(150);
/// tDataReset, from Accept until the DFP completes the Data Reset (200–250 ms).
pub const DATA_RESET: Duration = Duration::from_millis(225);
/// tDataResetFail (300–400 ms), when a DFP gives up.
pub const DATA_RESET_FAIL: Duration = Duration::from_millis(350);
/// tDataResetFailUFP (450–550 ms).
pub const DATA_RESET_FAIL_UFP: Duration = Duration::from_millis(500);
/// tVconnSourceDischarge (160–240 ms), for the UFP's PS_RDY in a Data Reset.
pub const VCONN_DISCHARGE: Duration = Duration::from_millis(200);
/// tVCONNZero, from the Accept of a Data Reset until VCONN is discharged.
pub const VCONN_ZERO: Duration = Duration::from_millis(125);
/// VCONN stays off for at least tVCONNReapplied (10 ms) and is back within
/// tVCONNPowerCycle (25 ms).
pub const VCONN_REAPPLIED: Duration = Duration::from_millis(12);
/// tVconnSwapDelayDFP and tVconnSwapDelayUFP, before asking for VCONN again
/// after giving it away at the partner's request.
pub const VCONN_RETRY_DFP: Duration = Duration::from_millis(100);
pub const VCONN_RETRY_UFP: Duration = Duration::from_millis(500);
/// tAttentionSpacing and tAttentionAverage (PD 2.0 V1.3 Table 6-32).
pub const ATTENTION_SPACING: Duration = Duration::from_millis(250);
pub const ATTENTION_AVERAGE: Duration = Duration::from_secs(10);
/// tSinkRequest and tAMSRepeat, minimum delay after Wait or a negative reply.
pub const REPEAT: Duration = Duration::from_millis(100);
/// tChunkSenderRequest and tChunkSenderResponse, between successive chunks.
pub const CHUNK: Duration = Duration::from_millis(27);
/// tChunkReceiverRequest, to ask for the next chunk.
pub const CHUNK_REQUEST: Duration = Duration::from_millis(15);
/// Listen for what displaced a message, or for the answer to a request without
/// a GoodCRC. Leave time for a Soft_Reset within tProtErrSoftReset (15 ms).
pub const EARLY_ANSWER: Duration = Duration::from_millis(10);
/// After the signal of a Fast Role Swap, a GoodCRC for an earlier message may take
/// so long: tTransmit and 149 bits at 270 kbit/s. FR_Swap and its GoodCRC need
/// 900 µs or more.
pub const LAST_GOODCRC: Duration = Duration::from_micros(750);
