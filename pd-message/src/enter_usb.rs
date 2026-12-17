//! The Enter_USB Data Object (section 6.4.7, Table 6.27).

/// The USB mode the port partner is to enter. USB 3.2 and USB4 include USB 2.0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbMode {
    Usb2,
    Usb3,
    Usb4,
}

/// The cable's highest signaling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum CableSpeed {
    Usb2,
    Usb3Gen1,
    /// USB 3.2 Gen 2 and USB4 Gen 2.
    Gen2,
    Usb4Gen3,
    Usb4Gen4,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableType {
    Passive,
    ActiveRetimer,
    ActiveRedriver,
    OpticallyIsolated,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableCurrent {
    /// VBUS is not supported.
    None,
    A3,
    A5,
}

/// What the DFP asks its partner and the plugs of an active cable to enter. The
/// DFP finds out about the cable first (USB Type-C, "USB4 Discovery and Entry").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnterUsb {
    pub mode: UsbMode,
    /// The host can also be a USB4 device, and then a USB 2.0 device as well.
    pub usb4_device: bool,
    /// The host can also be a USB 3.2 device, and then a USB 2.0 device as well.
    pub usb3_device: bool,
    pub cable_speed: CableSpeed,
    pub cable_type: CableType,
    pub cable_current: CableCurrent,
    /// The host supports PCIe tunneling.
    pub pcie: bool,
    /// The host supports DisplayPort tunneling.
    pub dp: bool,
    /// The host's connection manager supports Thunderbolt 3.
    pub tbt3: bool,
    /// There is a host at the top of the USB tree. Hubs also ask without one.
    pub host_present: bool,
}

impl EnterUsb {
    /// A host that wants this mode over a USB 2.0 cable for 3 A. Set the other
    /// fields to what applies.
    pub const fn host(mode: UsbMode) -> Self {
        Self {
            mode,
            usb4_device: false,
            usb3_device: false,
            cable_speed: CableSpeed::Usb2,
            cable_type: CableType::Passive,
            cable_current: CableCurrent::A3,
            pcie: false,
            dp: false,
            tbt3: false,
            host_present: true,
        }
    }

    pub const fn raw(self) -> u32 {
        let mode = match self.mode {
            UsbMode::Usb2 => 0,
            UsbMode::Usb3 => 1,
            UsbMode::Usb4 => 2,
        };
        let speed = match self.cable_speed {
            CableSpeed::Usb2 => 0,
            CableSpeed::Usb3Gen1 => 1,
            CableSpeed::Gen2 => 2,
            CableSpeed::Usb4Gen3 => 3,
            CableSpeed::Usb4Gen4 => 4,
        };
        let kind = match self.cable_type {
            CableType::Passive => 0,
            CableType::ActiveRetimer => 1,
            CableType::ActiveRedriver => 2,
            CableType::OpticallyIsolated => 3,
        };
        let current = match self.cable_current {
            CableCurrent::None => 0,
            CableCurrent::A3 => 2,
            CableCurrent::A5 => 3,
        };
        mode << 28
            | (self.usb4_device as u32) << 26
            | (self.usb3_device as u32) << 25
            | speed << 21
            | kind << 19
            | current << 17
            | (self.pcie as u32) << 16
            | (self.dp as u32) << 15
            | (self.tbt3 as u32) << 14
            | (self.host_present as u32) << 13
    }

    /// Invalid values are read as Table 6.27 demands of a receiver.
    pub const fn from_raw(raw: u32) -> Self {
        Self {
            mode: match raw >> 28 & 7 {
                0 => UsbMode::Usb2,
                1 => UsbMode::Usb3,
                _ => UsbMode::Usb4,
            },
            usb4_device: raw & 1 << 26 != 0,
            usb3_device: raw & 1 << 25 != 0,
            cable_speed: match raw >> 21 & 7 {
                0 => CableSpeed::Usb2,
                1 => CableSpeed::Usb3Gen1,
                2 => CableSpeed::Gen2,
                3 => CableSpeed::Usb4Gen3,
                _ => CableSpeed::Usb4Gen4,
            },
            cable_type: match raw >> 19 & 3 {
                0 => CableType::Passive,
                1 => CableType::ActiveRetimer,
                2 => CableType::ActiveRedriver,
                _ => CableType::OpticallyIsolated,
            },
            cable_current: match raw >> 17 & 3 {
                2 => CableCurrent::A3,
                3 => CableCurrent::A5,
                _ => CableCurrent::None,
            },
            pcie: raw & 1 << 16 != 0,
            dp: raw & 1 << 15 != 0,
            tbt3: raw & 1 << 14 != 0,
            host_present: raw & 1 << 13 != 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Table 6.27, bit by bit.
    #[test]
    fn fields_are_where_the_table_says() {
        let host = EnterUsb::host(UsbMode::Usb2);
        assert_eq!(host.raw(), 0x0004_2000);
        for (object, raw) in [
            (EnterUsb::host(UsbMode::Usb3), 0x1004_2000),
            (EnterUsb::host(UsbMode::Usb4), 0x2004_2000),
            (
                EnterUsb {
                    usb4_device: true,
                    ..host
                },
                0x0404_2000,
            ),
            (
                EnterUsb {
                    usb3_device: true,
                    ..host
                },
                0x0204_2000,
            ),
            (
                EnterUsb {
                    cable_speed: CableSpeed::Usb3Gen1,
                    ..host
                },
                0x0024_2000,
            ),
            (
                EnterUsb {
                    cable_speed: CableSpeed::Gen2,
                    ..host
                },
                0x0044_2000,
            ),
            (
                EnterUsb {
                    cable_speed: CableSpeed::Usb4Gen3,
                    ..host
                },
                0x0064_2000,
            ),
            (
                EnterUsb {
                    cable_speed: CableSpeed::Usb4Gen4,
                    ..host
                },
                0x0084_2000,
            ),
            (
                EnterUsb {
                    cable_type: CableType::ActiveRetimer,
                    ..host
                },
                0x000c_2000,
            ),
            (
                EnterUsb {
                    cable_type: CableType::ActiveRedriver,
                    ..host
                },
                0x0014_2000,
            ),
            (
                EnterUsb {
                    cable_type: CableType::OpticallyIsolated,
                    ..host
                },
                0x001c_2000,
            ),
            (
                EnterUsb {
                    cable_current: CableCurrent::None,
                    ..host
                },
                0x0000_2000,
            ),
            (
                EnterUsb {
                    cable_current: CableCurrent::A5,
                    ..host
                },
                0x0006_2000,
            ),
            (EnterUsb { pcie: true, ..host }, 0x0005_2000),
            (EnterUsb { dp: true, ..host }, 0x0004_a000),
            (EnterUsb { tbt3: true, ..host }, 0x0004_6000),
            (
                EnterUsb {
                    host_present: false,
                    ..host
                },
                0x0004_0000,
            ),
        ] {
            assert_eq!(object.raw(), raw, "{object:?}");
            assert_eq!(EnterUsb::from_raw(raw), object);
        }
    }

    #[test]
    fn invalid_values_are_read_as_prescribed_and_reserved_bits_ignored() {
        for mode in 3..8 {
            assert_eq!(EnterUsb::from_raw(mode << 28).mode, UsbMode::Usb4);
        }
        for speed in 5..8 {
            let object = EnterUsb::from_raw(speed << 21);
            assert_eq!(object.cable_speed, CableSpeed::Usb4Gen4);
        }
        let object = EnterUsb::from_raw(1 << 17);
        assert_eq!(object.cable_current, CableCurrent::None);
        let reserved = 1 << 31 | 1 << 27 | 1 << 24 | 0x1fff;
        assert_eq!(EnterUsb::from_raw(reserved), EnterUsb::from_raw(0));
    }
}
