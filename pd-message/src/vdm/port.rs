//! Port partner product types in a Discover Identity ACK (§6.4.12.3).

use super::{
    Command, CommandType, ConnectorType, Identity, PD_SID, ProductVdo, SvdmVersion, VdmHeader,
    dfp_product, ufp_product,
};
use crate::bits::{flag, get, set, set_flag};
use crate::units::Milliwatts;

/// Version 1.3, the latest defined UFP/DFP VDO format (Tables 6.40, 6.43).
const V1_3: u8 = 0b011;

/// The fastest link of a USB4 port (Tables 6.40 and 6.43, USB Highest Speed).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Usb4Speed {
    Gen2,
    Gen3,
    Gen4,
}

/// USB data capabilities in a UFP or DFP VDO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbData {
    Usb2,
    /// Gen1 or Gen2, with independent USB2 and x2 lane capabilities.
    Usb3 {
        gen2: bool,
        two_lanes: bool,
        usb2: bool,
    },
    /// Needs Data Reset and Enter_USB. Such a port also has USB2.
    Usb4 {
        speed: Usb4Speed,
        /// USB3 as well, and whether that has two lanes.
        usb3: Option<UsbLanes>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbLanes {
    One,
    Two,
}

impl UsbData {
    /// USB4, USB3, USB2, two lanes and the speed code.
    fn fields(self) -> (bool, bool, bool, bool, u32) {
        match self {
            Self::Usb2 => (false, false, true, false, 0),
            Self::Usb3 {
                gen2,
                two_lanes,
                usb2,
            } => (false, true, usb2, two_lanes, if gen2 { 2 } else { 1 }),
            Self::Usb4 { speed, usb3 } => (
                true,
                usb3.is_some(),
                true,
                usb3 == Some(UsbLanes::Two),
                match speed {
                    Usb4Speed::Gen2 => 2,
                    Usb4Speed::Gen3 => 3,
                    Usb4Speed::Gen4 => 4,
                },
            ),
        }
    }

    pub fn usb4(self) -> bool {
        matches!(self, Self::Usb4 { .. })
    }
}

/// Which kinds of Alternate Modes a port supports in one data role (Tables
/// 6.40 and 6.43).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ModeKinds {
    /// Thunderbolt 3.
    pub tbt3: bool,
    /// Others that reconfigure signals of the connector, such as DisplayPort.
    pub reconfiguring: bool,
    /// Modes that leave the signals alone.
    pub other: bool,
}

impl ModeKinds {
    pub const NONE: Self = Self {
        tbt3: false,
        reconfiguring: false,
        other: false,
    };

    pub fn any(self) -> bool {
        self != Self::NONE
    }

    fn bits(self) -> u32 {
        u32::from(self.other) << 2 | u32::from(self.reconfiguring) << 1 | u32::from(self.tbt3)
    }
}

/// VCONN that an Alternate Mode adapter draws (Table 6.40, bits 10..8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VconnPower {
    W1,
    W1_5,
    W2,
    W3,
    W4,
    W5,
    W6,
}

/// The Alternate Modes a port offers as UFP.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct UfpModes {
    pub kinds: ModeKinds,
    /// The modes work without VBUS.
    pub no_vbus: bool,
    /// The modes need VCONN.
    pub vconn: Option<VconnPower>,
}

/// What the product is while its port is a UFP (Table 6.35).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UfpProduct {
    /// A PSD: draws power, has no USB data. Returns no UFP VDO.
    PowerOnly,
    Hub(UsbData),
    Peripheral(UsbData),
    /// Only a USB2 Billboard, which describes the Alternate Modes.
    Billboard,
}

/// What the product is while its port is a DFP (Table 6.37).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DfpProduct {
    /// No other type fits. Returns no DFP VDO.
    Undefined,
    PowerBrick,
    Hub(UsbData),
    Host(UsbData),
    /// Controls Alternate Modes, but is neither a USB host nor a hub.
    AlternateModeController,
}

/// Highest Port Number of the DFP VDO (Table 6.43, bits 4..0).
const MAX_PORT_NUMBER: u8 = 0x1f;

/// Number of objects in the longest Discover Identity ACK: VDM Header, ID
/// Header, Cert Stat, Product, UFP, pad and DFP (Figure 6.5).
pub const IDENTITY_OBJECTS: usize = 7;

/// Static Discover Identity response of a port. A port that can change its data
/// role describes both roles, whatever its present one (§6.4.12.3). VID, PID
/// and XID are shared with the extended capabilities (§6.1.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortIdentity {
    /// None for a port that is never a UFP.
    pub ufp: Option<UfpProduct>,
    /// None for a port that is never a DFP.
    pub dfp: Option<DfpProduct>,
    pub connector: ConnectorType,
    pub bcd_device: u16,
    /// Distinguishes the USB-C DFPs of one device, 0 to 31. 0 when unused.
    pub port_number: u8,
    pub ufp_modes: UfpModes,
    /// The Alternate Modes the port can control as DFP.
    pub dfp_modes: ModeKinds,
}

impl PortIdentity {
    /// A port that is always a UFP, without Alternate Modes.
    pub fn ufp(product: UfpProduct, connector: ConnectorType, bcd_device: u16) -> Self {
        Self {
            ufp: Some(product),
            dfp: None,
            connector,
            bcd_device,
            port_number: 0,
            ufp_modes: UfpModes::default(),
            dfp_modes: ModeKinds::NONE,
        }
    }

    /// A port that is always a DFP, without Alternate Modes.
    pub fn dfp(product: DfpProduct, connector: ConnectorType, bcd_device: u16) -> Self {
        Self {
            ufp: None,
            dfp: Some(product),
            ..Self::ufp(UfpProduct::PowerOnly, connector, bcd_device)
        }
    }

    /// The product enumerates USB devices (Table 6.34, bit 31). A hub does not:
    /// it is a USB device itself (Table 2.4; PD 2.0 Table G-3).
    pub fn usb_host(self) -> bool {
        matches!(self.dfp, Some(DfpProduct::Host(_)))
    }

    /// The product can be enumerated as a USB device (Table 6.34, bit 30).
    pub fn usb_device(self) -> bool {
        matches!(
            self.ufp,
            Some(UfpProduct::Hub(_) | UfpProduct::Peripheral(_) | UfpProduct::Billboard)
        ) || matches!(self.dfp, Some(DfpProduct::Hub(_)))
    }

    /// The port has USB data. Must match USB Communications Capable in the
    /// first PDO (Tables 6.8 and 6.17, bit 26).
    pub fn usb_communications(self) -> bool {
        self.usb_host() || self.usb_device()
    }

    /// USB4 in either data role.
    pub fn usb4(self) -> bool {
        matches!(self.ufp, Some(UfpProduct::Hub(usb) | UfpProduct::Peripheral(usb)) if usb.usb4())
            || matches!(self.dfp, Some(DfpProduct::Hub(usb) | DfpProduct::Host(usb)) if usb.usb4())
    }

    /// Alternate Modes Supported (Table 6.34, bit 26). It describes the UFP
    /// role only.
    pub fn alternate_modes(self) -> bool {
        self.ufp_modes.kinds.any()
    }

    /// Allowed field encodings (Tables 6.34, 6.40 and 6.43). An unknown
    /// connector type is deprecated. Modes need a VDO that describes them.
    pub fn valid(self) -> bool {
        let ufp_vdo = !matches!(self.ufp, None | Some(UfpProduct::PowerOnly));
        let dfp_vdo = !matches!(self.dfp, None | Some(DfpProduct::Undefined));
        self.connector != ConnectorType::Unknown
            && self.port_number <= MAX_PORT_NUMBER
            && (self.ufp.is_some() || self.dfp.is_some())
            && (ufp_vdo || self.ufp_modes == UfpModes::default())
            && (self.ufp_modes.kinds.any() || self.ufp_modes == UfpModes::default())
            && (dfp_vdo || !self.dfp_modes.any())
            && (self.dfp != Some(DfpProduct::AlternateModeController) || self.dfp_modes.any())
    }

    /// ACK including the VDM header, and the number of objects to send.
    pub fn ack(
        self,
        version: SvdmVersion,
        vid: u16,
        pid: u16,
        xid: u32,
    ) -> ([u32; IDENTITY_OBJECTS], usize) {
        // PD 2.0 Tables 6-23/24: B25…16 reserved, PSD is Undefined and there
        // are no VDOs for hubs, peripherals or a DFP.
        let legacy = version == SvdmVersion::V1_0;
        let (ufp_type, ufp_vdo) = match self.ufp {
            None => (ufp_product::NONE, None),
            Some(UfpProduct::PowerOnly) if legacy => (ufp_product::NONE, None),
            Some(UfpProduct::PowerOnly) => (ufp_product::PSD, None),
            Some(UfpProduct::Hub(usb)) => (ufp_product::HUB, Some(Some(usb))),
            Some(UfpProduct::Peripheral(usb)) => (ufp_product::PERIPHERAL, Some(Some(usb))),
            Some(UfpProduct::Billboard) => (ufp_product::PERIPHERAL, Some(None)),
        };
        let (dfp_type, dfp_vdo) = match self.dfp {
            _ if legacy => (dfp_product::NONE, None),
            None | Some(DfpProduct::Undefined) => (dfp_product::NONE, None),
            Some(DfpProduct::PowerBrick) => (dfp_product::POWER_BRICK, Some(None)),
            Some(DfpProduct::Hub(usb)) => (dfp_product::HUB, Some(Some(usb))),
            Some(DfpProduct::Host(usb)) => (dfp_product::HOST, Some(Some(usb))),
            Some(DfpProduct::AlternateModeController) => (dfp_product::AMC, Some(None)),
        };
        let connector = match self.connector {
            _ if legacy => 0b00,
            ConnectorType::Receptacle => 0b10,
            ConnectorType::Plug => 0b11,
            ConnectorType::Unknown => 0b00,
        };
        let raw = set_flag(vid.into(), 31, self.usb_host());
        let raw = set_flag(raw, 30, self.usb_device());
        let raw = set(raw, 29, 27, ufp_type.into());
        let raw = set_flag(raw, 26, self.alternate_modes());
        let raw = set(raw, 25, 23, dfp_type.into());
        let id_header = set(raw, 22, 21, connector);
        let mut words = [
            VdmHeader::structured(PD_SID, version, CommandType::Ack, Command::DiscoverIdentity).0,
            id_header,
            xid,
            ProductVdo::new(pid, self.bcd_device).0,
            0,
            0,
            0,
        ];
        let mut len = 4;
        if let Some(usb) = ufp_vdo.filter(|_| !legacy) {
            words[len] = UfpVdo::new(usb, self.ufp_modes).0;
            // A pad separates it from the DFP VDO (Figure 6.5).
            len += if dfp_vdo.is_some() { 2 } else { 1 };
        }
        if let Some(usb) = dfp_vdo {
            words[len] = DfpVdo::new(usb, self.dfp_modes, self.port_number).0;
            len += 1;
        }
        (words, len)
    }
}

impl UfpVdo {
    /// v1.3. Without USB data the port is a USB2 Billboard.
    fn new(usb: Option<UsbData>, modes: UfpModes) -> Self {
        let raw = set(0, 31, 29, V1_3.into());
        let raw = match usb {
            None => set(raw, 25, 24, 0b10),
            Some(usb) => {
                let (usb4, usb3, usb2, two_lanes, speed) = usb.fields();
                let raw = set_flag(raw, 27, usb4);
                let raw = set_flag(raw, 26, usb3);
                let raw = set(raw, 25, 24, usb2.into());
                let raw = set_flag(raw, 11, two_lanes);
                set(raw, 2, 0, speed)
            }
        };
        let raw = match modes.vconn {
            Some(power) => set(set_flag(raw, 7, true), 10, 8, power as u32),
            None => raw,
        };
        let raw = set_flag(raw, 6, modes.no_vbus);
        Self(set(raw, 5, 3, modes.kinds.bits()))
    }
}

impl DfpVdo {
    /// v1.3. Without USB data the port is a power brick or a mere Alternate
    /// Mode Controller.
    fn new(usb: Option<UsbData>, modes: ModeKinds, port_number: u8) -> Self {
        let (usb4, usb3, usb2, two_lanes, speed) =
            usb.map_or((false, false, false, false, 0), UsbData::fields);
        // A truncated number could name another port. 0 means unused.
        let port_number = if port_number <= MAX_PORT_NUMBER {
            port_number
        } else {
            0
        };
        let raw = set(0, 31, 29, V1_3.into());
        let raw = set_flag(raw, 26, usb4);
        let raw = set_flag(raw, 25, usb3);
        let raw = set_flag(raw, 24, usb2);
        let raw = set_flag(raw, 11, two_lanes);
        let raw = set(raw, 10, 8, modes.bits());
        let raw = set(raw, 7, 5, speed);
        Self(set(raw, 4, 0, port_number.into()))
    }
}

impl Identity {
    /// SOP UFP VDO for a PDUSB Hub or Peripheral. Version 1.0 requires
    /// a second power VDO; do not interpret a truncated pair (Tables 6.35, 6.41).
    pub fn ufp_vdo(&self) -> Option<UfpVdo> {
        if self.version() == SvdmVersion::V1_0
            || !matches!(
                self.header().ufp_product_type(),
                ufp_product::HUB | ufp_product::PERIPHERAL
            )
        {
            return None;
        }
        let words = self.product_vdos();
        let vdo = UfpVdo(*words.first()?);
        match vdo.version() {
            0 if words.len() < 2 => None,
            0..=V1_3 => Some(vdo),
            _ => None,
        }
    }

    /// Legacy UFP VDO 2, never the padding after a newer UFP (Table 6.42).
    pub fn ufp_power(&self) -> Option<UfpPower> {
        if self.ufp_vdo()?.version() != 0 {
            return None;
        }
        let power = self.product_vdos()[1];
        Some(UfpPower {
            usb4_min_w: get(power, 29, 23) as u8,
            usb4_max_w: get(power, 22, 16) as u8,
            usb3_min_w: get(power, 13, 7) as u8,
            usb3_max_w: get(power, 6, 0) as u8,
        })
    }

    /// SOP DFP VDO for a hub, host, power brick or alternate mode controller
    /// (Table 6.37). A dual-role device puts this *after* the UFP and a zero
    /// pad, or after the two legacy UFP VDOs (Figure 6.5).
    pub fn dfp_vdo(&self) -> Option<DfpVdo> {
        if self.version() == SvdmVersion::V1_0 || !matches!(self.header().dfp_product_type(), 1..=4)
        {
            return None;
        }
        let raw = match (self.header().ufp_product_type(), self.product_vdos()) {
            // A PSD has no UFP VDO, so nothing has to be padded.
            (ufp_product::NONE | ufp_product::PSD, &[dfp, ..]) => dfp,
            (ufp_product::HUB | ufp_product::PERIPHERAL, &[ufp, pad, dfp, ..])
                if pad == 0 || UfpVdo(ufp).version() == 0 =>
            {
                dfp
            }
            _ => return None,
        };
        let vdo = DfpVdo(raw);
        (vdo.version() <= V1_3).then_some(vdo)
    }
}

/// Minimum and full-function power requirements, in watts (Table 6.42).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UfpPower {
    pub usb4_min_w: u8,
    pub usb4_max_w: u8,
    pub usb3_min_w: u8,
    pub usb3_max_w: u8,
}

/// UFP VDO (Tables 6.40–6.41). The raw word retains all received bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct UfpVdo(pub u32);

impl UfpVdo {
    /// USB 2.0 only (01b in B25…24), no alternate modes.
    pub const USB2_ONLY: Self = Self(set((V1_3 as u32) << 29, 25, 24, 0b01));

    /// Minor version of this 1.x VDO.
    pub const fn version(self) -> u8 {
        get(self.0, 31, 29) as u8
    }

    /// B3 USB4, B2 USB3, B1…0 USB2 (0 none, 1 supported, 2 Billboard only).
    /// Invalid USB2 code 3 is received as 0 (Table 6.40).
    pub fn device_capability(self) -> u8 {
        let caps = get(self.0, 27, 24) as u8;
        if caps & 3 == 3 { caps & !3 } else { caps }
    }

    fn modern(self) -> bool {
        matches!(self.version(), 1..=V1_3)
    }

    /// Number of USB3 lanes, not defined for v1.0 or without USB3.
    pub fn usb_lanes(self) -> Option<u8> {
        (self.modern() && flag(self.0, 26)).then(|| 1 + u8::from(flag(self.0, 11)))
    }

    /// B2 no reconfiguration, B1 non-TBT3 reconfiguration, B0 TBT3.
    pub fn alternate_modes(self) -> u8 {
        get(self.0, 5, 3) as u8
    }

    /// B6 has inverted polarity. Only defined for alternate modes in v1.1+.
    pub fn vbus_required(self) -> Option<bool> {
        (self.modern() && self.alternate_modes() != 0).then(|| !flag(self.0, 6))
    }

    /// B7 is reserved on v1.0 and without alternate modes.
    pub fn vconn_required(self) -> Option<bool> {
        (self.modern() && self.alternate_modes() != 0).then(|| flag(self.0, 7))
    }

    /// Power required for full functionality. Code 7 is invalid (Table 6.40).
    pub fn vconn_power(self) -> Option<Milliwatts> {
        const POWER_MW: [u32; 7] = [1_000, 1_500, 2_000, 3_000, 4_000, 5_000, 6_000];
        if self.vconn_required() != Some(true) {
            return None;
        }
        POWER_MW
            .get(get(self.0, 10, 8) as usize)
            .copied()
            .map(Milliwatts)
    }

    /// Raw speed code (B2…0). Zero denotes USB2 only. Higher codes
    /// are compatible with the highest generation the receiver supports.
    pub const fn highest_speed(self) -> u8 {
        get(self.0, 2, 0) as u8
    }
}

/// DFP VDO (Tables 6.43–6.44). B21…5 are reserved before v1.3.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DfpVdo(u32);

impl DfpVdo {
    /// Minor version of this 1.x VDO.
    pub fn version(self) -> u8 {
        get(self.0, 31, 29) as u8
    }

    /// B2 USB4, B1 USB3, B0 USB2.
    pub fn usb_capabilities(self) -> u8 {
        get(self.0, 26, 24) as u8
    }

    /// Type-C port number; zero when unused.
    pub fn port_number(self) -> u8 {
        get(self.0, 4, 0) as u8
    }

    /// USB2 only (0) or Gen1–Gen4. Higher codes are Gen4-compatible.
    pub fn highest_speed(self) -> Option<u8> {
        (self.version() == V1_3 && self.usb_capabilities() != 0)
            .then(|| get(self.0, 7, 5).min(4) as u8)
    }

    /// Number of USB3 lanes, only when USB3 is supported.
    pub fn usb_lanes(self) -> Option<u8> {
        (self.version() == V1_3 && flag(self.0, 25)).then(|| 1 + u8::from(flag(self.0, 11)))
    }

    /// Same flags as [`UfpVdo::alternate_modes`], absent before v1.3.
    pub fn alternate_modes(self) -> Option<u8> {
        (self.version() == V1_3).then(|| get(self.0, 10, 8) as u8)
    }
}
