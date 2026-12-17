//! Vendor Defined Messages (section 6.4.12): VDM Headers (Tables 6.32, 6.33)
//! and the Discover Identity VDOs a Sink sends or inspects (Tables 6.34–6.52).

mod cable;
mod port;

pub use cable::{ActiveCable, CableDetails, CableIdentity, CableKind, CableTechnology, Sbu};
pub use port::{
    DfpProduct, DfpVdo, IDENTITY_OBJECTS, ModeKinds, PortIdentity, UfpModes, UfpPower, UfpProduct,
    UfpVdo, Usb4Speed, UsbData, UsbLanes, VconnPower,
};

use crate::bits::{flag, get, set, set_flag};
use crate::message::Objects;

/// The most VDOs that fit next to a VDM Header.
pub const MAX_VDOS: usize = crate::MAX_DATA_OBJECTS - 1;

/// PD SID, FF00h, allocated to this specification by USB-IF (Table 6.33).
pub const PD_SID: u16 = 0xff00;

/// Command Type (Table 6.33, bits 7..6).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CommandType {
    /// 00b - Request from Initiator.
    Req,
    /// 01b - Acknowledge from Responder.
    Ack,
    /// 10b - Negative Acknowledge from Responder.
    Nak,
    /// 11b - Busy from Responder.
    Busy,
}

/// Structured VDM Command (Table 6.33, bits 4..0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Command {
    /// 1 - Discover Identity.
    DiscoverIdentity,
    /// 2 - Discover SVIDs.
    DiscoverSvids,
    /// 3 - Discover Modes.
    DiscoverModes,
    /// 4 - Enter Mode.
    EnterMode,
    /// 5 - Exit Mode.
    ExitMode,
    /// 6 - Attention.
    Attention,
    /// 16..31 - SVID Specific.
    SvidSpecific(u8),
    /// 0 or 7..15 - Invalid; receiver Shall respond with NAK.
    Invalid(u8),
}

impl Command {
    const fn from_bits(bits: u8) -> Self {
        match bits & 0x1f {
            1 => Self::DiscoverIdentity,
            2 => Self::DiscoverSvids,
            3 => Self::DiscoverModes,
            4 => Self::EnterMode,
            5 => Self::ExitMode,
            6 => Self::Attention,
            n @ 16..=31 => Self::SvidSpecific(n),
            n => Self::Invalid(n),
        }
    }

    const fn bits(self) -> u8 {
        match self {
            Self::DiscoverIdentity => 1,
            Self::DiscoverSvids => 2,
            Self::DiscoverModes => 3,
            Self::EnterMode => 4,
            Self::ExitMode => 5,
            Self::Attention => 6,
            Self::SvidSpecific(n) | Self::Invalid(n) => n & 0x1f,
        }
    }
}

/// Structured VDM Version (Table 6.33, bits 14..11).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SvdmVersion {
    /// Major 00b: Version 1.0 (Deprecated).
    V1_0,
    /// Major 01b, Minor 00b: Version 2.0.
    V2_0,
    /// Major 01b, Minor 01b: Version 2.1.
    V2_1,
}

/// VDM Header, the first object of a Vendor_Defined Message (Tables 6.32, 6.33).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct VdmHeader(pub u32);

impl VdmHeader {
    /// Structured VDM Header with Object Position 0.
    pub const fn structured(
        svid: u16,
        version: SvdmVersion,
        command_type: CommandType,
        command: Command,
    ) -> Self {
        let (major, minor) = match version {
            SvdmVersion::V1_0 => (0b00, 0b00),
            SvdmVersion::V2_0 => (0b01, 0b00),
            SvdmVersion::V2_1 => (0b01, 0b01),
        };
        let raw = set(0, 31, 16, svid as u32);
        let raw = set_flag(raw, 15, true);
        let raw = set(raw, 14, 13, major);
        let raw = set(raw, 12, 11, minor);
        let kind = match command_type {
            CommandType::Req => 0b00,
            CommandType::Ack => 0b01,
            CommandType::Nak => 0b10,
            CommandType::Busy => 0b11,
        };
        let raw = set(raw, 7, 6, kind);
        Self(set(raw, 4, 0, command.bits() as u32))
    }

    pub const fn discover_identity(version: SvdmVersion) -> Self {
        Self::structured(PD_SID, version, CommandType::Req, Command::DiscoverIdentity)
    }

    pub const fn is_discover_identity(self) -> bool {
        self.is_structured()
            && self.svid() == PD_SID
            && matches!(self.command(), Command::DiscoverIdentity)
    }

    /// The same header for the Alternate Mode at `position` of its SVID.
    pub const fn at_position(self, position: u8) -> Self {
        Self(set(self.0, 10, 8, position as u32))
    }

    /// The header of an answer to this request. It repeats the SVID, and the
    /// object position where that has a meaning (§§8.6, 8.6.4).
    pub const fn answer(self, version: SvdmVersion, kind: CommandType) -> Self {
        let response = Self::structured(self.svid(), version, kind, self.command());
        match (self.command(), version) {
            // The SVID also defines the minor version (Table 6.33).
            (Command::SvidSpecific(_), SvdmVersion::V2_0 | SvdmVersion::V2_1) => {
                Self(set(response.0, 12, 11, get(self.0, 12, 11)))
                    .at_position(self.object_position())
            }
            (Command::EnterMode | Command::ExitMode | Command::SvidSpecific(_), _) => {
                response.at_position(self.object_position())
            }
            _ => response,
        }
    }

    pub const fn nak(self, version: SvdmVersion) -> Self {
        self.answer(version, CommandType::Nak)
    }

    /// Standard or Vendor ID (bits 31..16).
    pub const fn svid(self) -> u16 {
        get(self.0, 31, 16) as u16
    }

    /// VDM Type (bit 15): true for a Structured VDM.
    pub const fn is_structured(self) -> bool {
        flag(self.0, 15)
    }

    /// Structured VDM Version; Major 10b/11b are read as 2.x (Table 6.33).
    pub const fn version(self) -> SvdmVersion {
        match (get(self.0, 14, 13), get(self.0, 12, 11)) {
            (0b00, _) => SvdmVersion::V1_0,
            (_, 0b00) => SvdmVersion::V2_0,
            _ => SvdmVersion::V2_1,
        }
    }

    /// Discovery commands have no SVID-specific minor version. Do not
    /// interpret an invalid 2.x minor as a known VDO layout (Table 6.33).
    pub const fn discovery_version(self) -> Option<SvdmVersion> {
        if get(self.0, 14, 13) != 0 && get(self.0, 12, 11) > 1 {
            None
        } else {
            Some(self.version())
        }
    }

    /// Object Position (bits 10..8).
    pub const fn object_position(self) -> u8 {
        get(self.0, 10, 8) as u8
    }

    /// Command Type (bits 7..6).
    pub const fn command_type(self) -> CommandType {
        match get(self.0, 7, 6) {
            0b00 => CommandType::Req,
            0b01 => CommandType::Ack,
            0b10 => CommandType::Nak,
            _ => CommandType::Busy,
        }
    }

    /// Command (bits 4..0).
    pub const fn command(self) -> Command {
        Command::from_bits(get(self.0, 4, 0) as u8)
    }
}

/// One Discover SVIDs ACK (§6.4.12.4). A full page is followed by
/// another request, even when the next page contains only a terminator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SvidPage(Objects);

impl SvidPage {
    pub fn from_ack(objects: Objects) -> Option<Self> {
        let (&header, vdos) = objects.as_slice().split_first()?;
        let header = VdmHeader(header);
        if !header.is_structured()
            || header.svid() != PD_SID
            || header.discovery_version().is_none()
            || header.command() != Command::DiscoverSvids
            || header.command_type() != CommandType::Ack
            || vdos.is_empty()
        {
            return None;
        }
        let mut seen = [0; 2 * (crate::MAX_DATA_OBJECTS - 1)];
        for (i, &word) in vdos.iter().enumerate() {
            // Table 6.55: high SVID first. Only the final VDO may have
            // zeros and they must form a suffix.
            let pair = [(word >> 16) as u16, word as u16];
            if pair[0] == 0 && pair[1] != 0 || pair[1] == 0 && i + 1 != vdos.len() {
                return None;
            }
            for (j, id) in pair.into_iter().enumerate() {
                let index = 2 * i + j;
                if id != 0 && seen[..index].contains(&id) {
                    return None;
                }
                seen[index] = id;
            }
        }
        let page = Self(objects);
        (page.more() || *vdos.last()? as u16 == 0).then_some(page)
    }

    /// Complete Discover SVIDs ACK, including the header and terminator.
    pub fn objects(&self) -> &[u32] {
        self.0.as_slice()
    }

    pub fn ids(&self) -> impl Iterator<Item = u16> {
        self.objects()[1..]
            .iter()
            .flat_map(|&word| [(word >> 16) as u16, word as u16])
            .take_while(|&id| id != 0)
    }

    pub fn more(&self) -> bool {
        let words = self.objects();
        words.len() == crate::MAX_DATA_OBJECTS && words[crate::MAX_DATA_OBJECTS - 1] as u16 != 0
    }
}

/// One to six SVID-specific Mode VDOs (§6.4.12.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Modes(Objects);

impl Modes {
    pub fn from_ack(objects: Objects) -> Option<Self> {
        let &[header, _, ..] = objects.as_slice() else {
            return None;
        };
        let header = VdmHeader(header);
        (header.is_structured()
            && header.discovery_version().is_some()
            && header.command() == Command::DiscoverModes
            && header.command_type() == CommandType::Ack)
            .then_some(Self(objects))
    }

    /// Complete ACK for inspection, including the selected SVID and version.
    pub fn objects(&self) -> &[u32] {
        self.0.as_slice()
    }

    pub fn vdos(&self) -> &[u32] {
        &self.objects()[1..]
    }
}

/// The Alternate Modes that a port offers under one SVID, as a UFP.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SvidModes<'a> {
    pub svid: u16,
    /// One to six VDOs. Their meaning belongs to the SVID; their position,
    /// counted from one, names the mode in Enter Mode.
    pub vdos: &'a [u32],
}

impl SvidModes<'_> {
    /// SVIDs in one Discover SVIDs ACK (§8.6.2).
    const PER_PAGE: usize = 2 * MAX_VDOS;

    /// Every SVID is listed once, and with at least one mode (§6.4.12.4).
    pub fn valid(list: &[SvidModes<'_>]) -> bool {
        list.iter().enumerate().all(|(i, entry)| {
            !matches!(entry.svid, 0 | PD_SID)
                && (1..=MAX_VDOS).contains(&entry.vdos.len())
                && list[..i].iter().all(|other| other.svid != entry.svid)
        })
    }

    /// Discover SVIDs ACK for the SVIDs from `first` on, its number of objects,
    /// and where the next page starts. 0 means that this was the last page.
    pub fn svids_ack(
        list: &[SvidModes<'_>],
        first: usize,
        version: SvdmVersion,
    ) -> ([u32; crate::MAX_DATA_OBJECTS], usize, usize) {
        let rest = list.get(first..).unwrap_or_default();
        let count = rest.len().min(Self::PER_PAGE);
        let mut words = [0; crate::MAX_DATA_OBJECTS];
        words[0] =
            VdmHeader::structured(PD_SID, version, CommandType::Ack, Command::DiscoverSvids).0;
        for (i, entry) in rest[..count].iter().enumerate() {
            words[1 + i / 2] |= u32::from(entry.svid) << if i % 2 == 0 { 16 } else { 0 };
        }
        if count == Self::PER_PAGE {
            (words, crate::MAX_DATA_OBJECTS, first + count)
        } else {
            // One or two zero SVIDs end the list.
            (words, 2 + count / 2, 0)
        }
    }

    /// Discover Modes ACK and its number of objects.
    pub fn modes_ack(&self, version: SvdmVersion) -> ([u32; crate::MAX_DATA_OBJECTS], usize) {
        let vdos = &self.vdos[..self.vdos.len().min(MAX_VDOS)];
        let mut words = [0; crate::MAX_DATA_OBJECTS];
        words[0] =
            VdmHeader::structured(self.svid, version, CommandType::Ack, Command::DiscoverModes).0;
        words[1..=vdos.len()].copy_from_slice(vdos);
        (words, 1 + vdos.len())
    }
}

/// The common Discover Identity ACK prefix, followed by product-specific VDOs
/// in their original positions (Figure 6.5). Applies to SOP and SOP′.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity(Objects);

impl Identity {
    pub fn from_ack(objects: Objects) -> Option<Self> {
        let &[header, _, _, _, ..] = objects.as_slice() else {
            return None;
        };
        let header = VdmHeader(header);
        (header.is_discover_identity()
            && header.discovery_version().is_some()
            && header.command_type() == CommandType::Ack)
            .then_some(Self(objects))
    }

    pub fn version(self) -> SvdmVersion {
        VdmHeader(self.0.as_slice()[0]).version()
    }

    /// Original ACK, including the VDM header and any unknown product VDOs.
    pub fn objects(&self) -> &[u32] {
        self.0.as_slice()
    }

    pub fn header(self) -> IdHeader {
        IdHeader(self.0.as_slice()[1])
    }
    pub fn xid(self) -> u32 {
        self.0.as_slice()[2]
    }
    pub fn product(self) -> ProductVdo {
        ProductVdo(self.0.as_slice()[3])
    }
    pub fn product_vdos(&self) -> &[u32] {
        &self.0.as_slice()[4..]
    }
}

/// Connector Type (Table 6.34, bits 22..21).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ConnectorType {
    /// 10b - USB Type-C Receptacle.
    Receptacle,
    /// 11b - USB Type-C Plug.
    Plug,
    /// 00b (Deprecated) or 01b (Invalid).
    Unknown,
}

/// ID Header VDO (Table 6.34).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IdHeader(pub u32);

/// Product Type (UFP) values (Table 6.34, bits 29..27).
pub mod ufp_product {
    /// 000b - Not a UFP.
    pub const NONE: u8 = 0b000;
    /// 001b - PDUSB Hub.
    pub const HUB: u8 = 0b001;
    /// 010b - PDUSB Peripheral.
    pub const PERIPHERAL: u8 = 0b010;
    /// 011b - PSD.
    pub const PSD: u8 = 0b011;
}

/// Product Type (DFP) values (Table 6.34, bits 25..23).
pub mod dfp_product {
    /// 000b - Not a DFP, or no other type fits (Table 6.37).
    pub const NONE: u8 = 0b000;
    /// 001b - PDUSB Hub.
    pub const HUB: u8 = 0b001;
    /// 010b - PDUSB Host.
    pub const HOST: u8 = 0b010;
    /// 011b - Power Brick.
    pub const POWER_BRICK: u8 = 0b011;
    /// 100b - Alternate Mode Controller (AMC).
    pub const AMC: u8 = 0b100;
}

/// Product Type (Cable Plug/VPD) values on SOP' (Table 6.34, bits 29..27).
pub mod cable_product {
    /// 011b - Passive Cable.
    pub const PASSIVE: u8 = 0b011;
    /// 100b - Active Cable.
    pub const ACTIVE: u8 = 0b100;
    /// 110b - VCONN Powered USB Device.
    pub const VPD: u8 = 0b110;
}

impl IdHeader {
    /// Communications Capable as USB Host (bit 31).
    pub const fn usb_host(self) -> bool {
        flag(self.0, 31)
    }
    /// Communications Capable as USB Device (bit 30).
    pub const fn usb_device(self) -> bool {
        flag(self.0, 30)
    }
    /// Product Type (UFP/Cable Plug/VPD), bits 29..27.
    pub const fn ufp_product_type(self) -> u8 {
        get(self.0, 29, 27) as u8
    }
    /// Alternate Modes Supported (bit 26).
    pub const fn alternate_modes(self) -> bool {
        flag(self.0, 26)
    }
    /// Product Type (DFP), bits 25..23.
    pub const fn dfp_product_type(self) -> u8 {
        get(self.0, 25, 23) as u8
    }
    /// Connector Type (bits 22..21).
    pub const fn connector(self) -> ConnectorType {
        match get(self.0, 22, 21) {
            0b10 => ConnectorType::Receptacle,
            0b11 => ConnectorType::Plug,
            _ => ConnectorType::Unknown,
        }
    }
    /// USB Vendor ID (bits 15..0).
    pub const fn vid(self) -> u16 {
        get(self.0, 15, 0) as u16
    }
}

/// Product VDO (Table 6.39).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ProductVdo(pub u32);

impl ProductVdo {
    /// Builds a Product VDO.
    pub const fn new(pid: u16, bcd_device: u16) -> Self {
        Self(((pid as u32) << 16) | bcd_device as u32)
    }
    /// USB Product ID (bits 31..16).
    pub const fn pid(self) -> u16 {
        get(self.0, 31, 16) as u16
    }
    /// bcdDevice (bits 15..0).
    pub const fn bcd_device(self) -> u16 {
        get(self.0, 15, 0) as u16
    }
}
