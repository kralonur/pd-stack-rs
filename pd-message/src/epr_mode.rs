//! EPR_Mode Data Object (section 6.4.9, Table 6.28).

use crate::bits::{get, set};

/// Reason in an Enter Failed EPR_Mode Message (Table 6.28, Data for Action 04h).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EnterFailure {
    /// 00h - Unknown cause.
    Unknown,
    /// 01h - Cable not EPR Capable.
    CableNotEprCapable,
    /// 02h - Source failed to become VCONN Source.
    VconnSourceFailed,
    /// 03h - EPR Capable bit not set in RDO.
    RdoNotEprCapable,
    /// 04h - Source unable to enter EPR Mode; the Sink May retry.
    SourceUnable,
    /// 05h - EPR Capable bit not set in PDO.
    PdoNotEprCapable,
    /// Any other value: Invalid.
    Invalid(u8),
}

/// Decoded EPR_Mode action (Table 6.28, bits 31..24).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EprModeAction {
    /// 01h - Enter EPR Mode, sent by a Sink with its EPR Sink Operational PDP in watts.
    Enter {
        /// EPR Sink Operational PDP in watts; Shall match Sink_Capabilities_Extended.
        operational_pdp_w: u8,
    },
    /// 02h - Enter Acknowledged (Source only).
    EnterAcknowledged,
    /// 03h - Enter Succeeded (Source only).
    EnterSucceeded,
    /// 04h - Enter Failed (Source only).
    EnterFailed(EnterFailure),
    /// 05h - Exit EPR Mode (Source or Sink).
    Exit,
    /// Any other action: receiver Should ignore the Message.
    Invalid(u8),
}

/// Raw EPR_Mode Data Object.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EprModeObject(pub u32);

impl EprModeObject {
    /// Builds the object for an action.
    pub const fn new(action: EprModeAction) -> Self {
        let (code, data) = match action {
            EprModeAction::Enter { operational_pdp_w } => (0x01, operational_pdp_w),
            EprModeAction::EnterAcknowledged => (0x02, 0),
            EprModeAction::EnterSucceeded => (0x03, 0),
            EprModeAction::EnterFailed(reason) => (
                0x04,
                match reason {
                    EnterFailure::Unknown => 0x00,
                    EnterFailure::CableNotEprCapable => 0x01,
                    EnterFailure::VconnSourceFailed => 0x02,
                    EnterFailure::RdoNotEprCapable => 0x03,
                    EnterFailure::SourceUnable => 0x04,
                    EnterFailure::PdoNotEprCapable => 0x05,
                    EnterFailure::Invalid(other) => other,
                },
            ),
            EprModeAction::Exit => (0x05, 0),
            EprModeAction::Invalid(code) => (code, 0),
        };
        Self(set(set(0, 31, 24, code as u32), 23, 16, data as u32))
    }

    /// Decodes the Action and Data fields.
    pub const fn action(self) -> EprModeAction {
        let data = get(self.0, 23, 16) as u8;
        match get(self.0, 31, 24) as u8 {
            0x01 => EprModeAction::Enter {
                operational_pdp_w: data,
            },
            0x02 => EprModeAction::EnterAcknowledged,
            0x03 => EprModeAction::EnterSucceeded,
            0x04 => EprModeAction::EnterFailed(match data {
                0x00 => EnterFailure::Unknown,
                0x01 => EnterFailure::CableNotEprCapable,
                0x02 => EnterFailure::VconnSourceFailed,
                0x03 => EnterFailure::RdoNotEprCapable,
                0x04 => EnterFailure::SourceUnable,
                0x05 => EnterFailure::PdoNotEprCapable,
                other => EnterFailure::Invalid(other),
            }),
            0x05 => EprModeAction::Exit,
            other => EprModeAction::Invalid(other),
        }
    }
}
