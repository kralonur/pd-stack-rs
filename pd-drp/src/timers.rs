//! Timers of a power role swap (USB PD R3.3 V1.0, Tables 4.7, 4.9, 7.10 and
//! 10.2). Use nominal values where specified.

use embassy_time::Duration;

/// tSrcTransition, at least 25 ms: the sink reduces its load first.
pub const SRC_TRANSITION: Duration = Duration::from_millis(26);
/// tSrcSwapStdby, for the discharge to vSafe0V.
pub const SWAP_STANDBY: Duration = Duration::from_millis(650);
/// tNewSrc, from the old source's PS_RDY until VBUS is back.
pub const NEW_SOURCE: Duration = Duration::from_millis(275);
/// tPSSourceOff in SPR Mode, 750–920 ms.
pub const SOURCE_OFF: Duration = Duration::from_millis(835);
/// tPSSourceOff in EPR Mode, 1120–1400 ms. Only for Fast Role Swap.
pub const SOURCE_OFF_EPR: Duration = Duration::from_millis(1_260);
/// tPSSourceOn, 390–480 ms.
pub const SOURCE_ON: Duration = Duration::from_millis(435);
/// tFRSResponse, from the signal to the end of FR_Swap.
pub const FAST_RESPONSE: Duration = Duration::from_millis(50);
/// For the driver to hand over a message from before the signal. FR_Swap has to
/// follow within tFRSwapInit, 15 ms after the signal.
pub const OLD_MESSAGE: Duration = Duration::from_millis(5);
/// tSafe5V, for the discharge to vSafe5V.
pub const SAFE_5V: Duration = Duration::from_millis(275);
