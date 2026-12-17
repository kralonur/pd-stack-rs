//! Message Header (section 6.2.1, Table 6.2) and Message Type tables
//! (Tables 6.4, 6.5 and 6.56).

use crate::bits::{get, set, set_flag};

/// Present Power Role of the sender (Table 6.2, bit 8 on SOP).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PowerRole {
    /// 0b - Sink.
    Sink,
    /// 1b - Source.
    Source,
}

/// Present Data Role of the sender (Table 6.2, bit 5 on SOP).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataRole {
    /// 0b - UFP.
    Ufp,
    /// 1b - DFP.
    Dfp,
}

/// Specification Revision field (Table 6.2, bits 7..6).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SpecRevision {
    /// 01b - Revision 2.0. 00b (Revision 1.0, Deprecated) is also read as 2.0.
    Rev2,
    /// 10b - Revision 3.x.
    Rev3,
}

impl SpecRevision {
    /// Decodes bits 7..6; `None` for the Reserved value 11b.
    pub const fn from_bits(bits: u8) -> Option<Self> {
        match bits & 0b11 {
            0b00 | 0b01 => Some(Self::Rev2),
            0b10 => Some(Self::Rev3),
            _ => None,
        }
    }

    /// Field value transmitted for this revision.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Rev2 => 0b01,
            Self::Rev3 => 0b10,
        }
    }
}

macro_rules! message_types {
    ($(#[$meta:meta])* $name:ident { $($(#[$vmeta:meta])* $variant:ident = $value:literal,)* }) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $($(#[$vmeta])* $variant,)*
            /// Reserved or Deprecated value; receiver responds with Not_Supported.
            Reserved(u8),
        }

        impl $name {
            /// Decodes the 5-bit Message Type field.
            pub const fn from_bits(bits: u8) -> Self {
                match bits & 0x1f {
                    $($value => Self::$variant,)*
                    other => Self::Reserved(other),
                }
            }

            /// Encodes the 5-bit Message Type field.
            pub const fn bits(self) -> u8 {
                match self {
                    $(Self::$variant => $value,)*
                    Self::Reserved(bits) => bits & 0x1f,
                }
            }
        }
    };
}

message_types! {
    /// Control Message Types (Table 6.4). GotoMin (00010b) and Ping (00101b) are
    /// Deprecated and decode as `Reserved`.
    ControlType {
        /// 00001b
        GoodCrc = 0b00001,
        /// 00011b
        Accept = 0b00011,
        /// 00100b
        Reject = 0b00100,
        /// 00110b
        PsRdy = 0b00110,
        /// 00111b
        GetSourceCap = 0b00111,
        /// 01000b
        GetSinkCap = 0b01000,
        /// 01001b
        DrSwap = 0b01001,
        /// 01010b
        PrSwap = 0b01010,
        /// 01011b
        VconnSwap = 0b01011,
        /// 01100b
        Wait = 0b01100,
        /// 01101b
        SoftReset = 0b01101,
        /// 01110b
        DataReset = 0b01110,
        /// 01111b
        DataResetComplete = 0b01111,
        /// 10000b
        NotSupported = 0b10000,
        /// 10001b
        GetSourceCapExtended = 0b10001,
        /// 10010b
        GetStatus = 0b10010,
        /// 10011b
        FrSwap = 0b10011,
        /// 10100b
        GetPpsStatus = 0b10100,
        /// 10101b
        GetCountryCodes = 0b10101,
        /// 10110b
        GetSinkCapExtended = 0b10110,
        /// 10111b
        GetSourceInfo = 0b10111,
        /// 11000b
        GetRevision = 0b11000,
    }
}

message_types! {
    /// Data Message Types (Table 6.5).
    DataType {
        /// 00001b
        SourceCapabilities = 0b00001,
        /// 00010b
        Request = 0b00010,
        /// 00011b
        Bist = 0b00011,
        /// 00100b
        SinkCapabilities = 0b00100,
        /// 00101b
        BatteryStatus = 0b00101,
        /// 00110b
        Alert = 0b00110,
        /// 00111b
        GetCountryInfo = 0b00111,
        /// 01000b
        EnterUsb = 0b01000,
        /// 01001b
        EprRequest = 0b01001,
        /// 01010b
        EprMode = 0b01010,
        /// 01011b
        SourceInfo = 0b01011,
        /// 01100b
        Revision = 0b01100,
        /// 01111b
        VendorDefined = 0b01111,
    }
}

message_types! {
    /// Extended Message Types (Table 6.56).
    ExtendedType {
        /// 00001b
        SourceCapabilitiesExtended = 0b00001,
        /// 00010b
        Status = 0b00010,
        /// 00011b
        GetBatteryCap = 0b00011,
        /// 00100b
        GetBatteryStatus = 0b00100,
        /// 00101b
        BatteryCapabilities = 0b00101,
        /// 00110b
        GetManufacturerInfo = 0b00110,
        /// 00111b
        ManufacturerInfo = 0b00111,
        /// 01000b
        SecurityRequest = 0b01000,
        /// 01001b
        SecurityResponse = 0b01001,
        /// 01010b
        FirmwareUpdateRequest = 0b01010,
        /// 01011b
        FirmwareUpdateResponse = 0b01011,
        /// 01100b
        PpsStatus = 0b01100,
        /// 01101b
        CountryInfo = 0b01101,
        /// 01110b
        CountryCodes = 0b01110,
        /// 01111b
        SinkCapabilitiesExtended = 0b01111,
        /// 10000b
        ExtendedControl = 0b10000,
        /// 10001b
        EprSourceCapabilities = 0b10001,
        /// 10010b
        EprSinkCapabilities = 0b10010,
        /// 11110b
        VendorDefinedExtended = 0b11110,
    }
}

/// Message Type resolved with the Extended and Number of Data Objects fields
/// (Table 6.2, bits 4..0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MessageType {
    /// Extended = 0 and Number of Data Objects = 0.
    Control(ControlType),
    /// Extended = 0 and Number of Data Objects > 0.
    Data(DataType),
    /// Extended = 1.
    Extended(ExtendedType),
}

/// 16-bit Message Header, transmitted least-significant byte first (section 6.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Header(pub u16);

impl Header {
    /// Builds a SOP header for a Port. Number of Data Objects is filled in by the encoder.
    pub const fn new(
        message_type: MessageType,
        message_id: u8,
        power_role: PowerRole,
        data_role: DataRole,
        revision: SpecRevision,
    ) -> Self {
        let (extended, kind) = match message_type {
            MessageType::Control(t) => (false, t.bits()),
            MessageType::Data(t) => (false, t.bits()),
            MessageType::Extended(t) => (true, t.bits()),
        };
        let mut raw = kind as u32;
        raw = set_flag(raw, 15, extended);
        raw = set(raw, 11, 9, message_id as u32);
        raw = set_flag(raw, 8, matches!(power_role, PowerRole::Source));
        raw = set(raw, 7, 6, revision.bits() as u32);
        raw = set_flag(raw, 5, matches!(data_role, DataRole::Dfp));
        Self(raw as u16)
    }

    /// Reads a header from the first two frame bytes.
    pub const fn from_bytes(bytes: [u8; 2]) -> Self {
        Self(u16::from_le_bytes(bytes))
    }

    /// Bytes in transmission order.
    pub const fn to_bytes(self) -> [u8; 2] {
        self.0.to_le_bytes()
    }

    /// Extended field (bit 15).
    pub const fn extended(self) -> bool {
        self.0 & (1 << 15) != 0
    }

    /// Number of Data Objects field (bits 14..12).
    pub const fn object_count(self) -> usize {
        get(self.0 as u32, 14, 12) as usize
    }

    /// Returns the header with the Number of Data Objects field replaced.
    pub const fn with_object_count(self, count: usize) -> Self {
        Self(set(self.0 as u32, 14, 12, count as u32) as u16)
    }

    /// MessageID field (bits 11..9).
    pub const fn message_id(self) -> u8 {
        get(self.0 as u32, 11, 9) as u8
    }

    /// Returns the header with the MessageID field replaced.
    pub const fn with_message_id(self, id: u8) -> Self {
        Self(set(self.0 as u32, 11, 9, id as u32) as u16)
    }

    /// Port Power Role (SOP only; on SOP'/SOP'' this bit is Cable Plug).
    pub const fn power_role(self) -> PowerRole {
        if self.0 & (1 << 8) != 0 {
            PowerRole::Source
        } else {
            PowerRole::Sink
        }
    }

    /// Cable Plug field (SOP'/SOP'' only): true when sent by a Cable Plug or VPD.
    pub const fn cable_plug(self) -> bool {
        self.0 & (1 << 8) != 0
    }

    /// Specification Revision; `None` when Reserved (11b).
    pub const fn revision(self) -> Option<SpecRevision> {
        SpecRevision::from_bits(get(self.0 as u32, 7, 6) as u8)
    }

    /// Port Data Role (SOP only; Reserved on SOP'/SOP'').
    pub const fn data_role(self) -> DataRole {
        if self.0 & (1 << 5) != 0 {
            DataRole::Dfp
        } else {
            DataRole::Ufp
        }
    }

    /// Raw 5-bit Message Type field (bits 4..0).
    pub const fn type_bits(self) -> u8 {
        (self.0 & 0x1f) as u8
    }

    /// Message Type resolved per the rule in Table 6.2, bits 4..0.
    pub const fn message_type(self) -> MessageType {
        let bits = self.type_bits();
        if self.extended() {
            MessageType::Extended(ExtendedType::from_bits(bits))
        } else if self.object_count() > 0 {
            MessageType::Data(DataType::from_bits(bits))
        } else {
            MessageType::Control(ControlType::from_bits(bits))
        }
    }
}
