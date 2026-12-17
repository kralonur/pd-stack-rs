//! Source-side encoders against bytes worked out by hand from the tables, and
//! against the decoders a sink uses for the same messages.

use pd_message::message::{Objects, encode_data};
use pd_message::pdo::{
    Battery, EprAvs, PeakCurrent, Pps, SourceFixed, SourcePdo, SprAvs, Variable,
};
use pd_message::status::{
    Alert, BatteryRef, ExtendedAlert, LocalSourceCaps, PeakCurrent as PeakEntry, PpsStatus,
    SourceAlert, SourceCapsExtended, SourceInfo, Status, Temperature,
};
use pd_message::units::{Milliamps, Millivolts, Milliwatts};
use pd_message::vdm::{
    ConnectorType, DfpProduct, Identity, ModeKinds, PortIdentity, SvdmVersion, UfpModes,
    UfpProduct, Usb4Speed, UsbData, UsbLanes, VconnPower, dfp_product,
};
use pd_message::{
    Body, DataRole, Header, Message, MessageType, PowerRole, SpecRevision, header::DataType,
};

const V5: Millivolts = Millivolts(5_000);
const A3: Milliamps = Milliamps(3_000);

/// OCP, OTP and OVP latched, over-temperature, system state S0.
const ALL_EVENTS: Status = Status::new([0, 0, 0, 0x0e, 0x06, 0, 1]);

#[test]
fn source_status_fields_and_reserved_bits() {
    // 45 °C; AC and a non-battery supply; OCP; normal temperature; limited by
    // the cable (B1) and an event (B4); S0 with the LED on.
    let status = Status::new([45, 0x16, 0, 0x02, 0x02, 0x12, 0x09]);
    assert!(status.valid_for_source());
    assert!(!status.valid_for_sink()); // Power Status is source only
    let received = Status::from_block(status.as_bytes()).unwrap();
    assert_eq!(received, status);
    assert_eq!(received.internal_temp_c(), Some(45));
    assert_eq!(received.external_power(), 3);
    assert!(received.non_battery_powered() && !received.battery_powered());
    assert!(received.ocp() && !received.otp() && !received.ovp());
    assert_eq!(received.temperature(), Temperature::Normal);
    assert_eq!(received.power_limited(), Some(0b01001));
    assert_eq!(
        (received.power_state(), received.power_indicator()),
        (Some(1), Some(1))
    );

    // Bits of Table 6.60 that may be set on their own.
    const ALONE: [u8; 7] = [0xff, 0x3a, 0, 0x1a, 0x06, 0x2e, 0x1f];
    for (i, allowed) in ALONE.into_iter().enumerate() {
        for bit in 0..8 {
            let mut bytes = [0; 7];
            bytes[i] = 1 << bit;
            let (status, allowed) = (Status::new(bytes), allowed & bytes[i] != 0);
            assert_eq!(status.valid_for_source(), allowed, "byte {i} bit {bit}");
            assert_eq!(status.valid_for_sink(), allowed && i != 5);
        }
    }
    for (bytes, valid) in [
        ([0, 0x06, 0, 0, 0, 0, 0], true),     // AC
        ([0, 0x08, 0xff, 0, 0, 0, 0], true),  // battery slots with B3
        ([0, 0, 0, 0x04, 0x06, 0, 0], true),  // OTP with over-temperature
        ([0, 0, 0, 0x04, 0x04, 0, 0], false), // OTP with only a warning
        ([0, 0, 0, 0, 0x06, 0, 0], false),    // over-temperature without OTP
        ([0, 0, 0, 0x08, 0, 0x10, 0], true),  // limited by OVP
        ([0, 0, 0, 0x10, 0, 0x10, 0], false), // CL mode is not an event
        ([0, 0, 0, 0, 0, 0, 7], false),       // invalid power state
    ] {
        assert_eq!(Status::new(bytes).valid_for_source(), valid, "{bytes:?}");
    }
    // A local block is never shortened like an older partner's.
    assert!(!Status::from_block(&[0; 6]).unwrap().valid_for_source());
}

#[test]
fn source_alert_accepts_only_source_events_that_status_confirms() {
    // B30…26 and the Update events B15…12 stand alone.
    for bit in 0..32 {
        let alert = Alert(1 << bit);
        let expected = matches!(bit, 12..=15 | 26..=30);
        assert_eq!(
            SourceAlert::new(alert, ALL_EVENTS).map(SourceAlert::alert),
            expected.then_some(alert),
            "bit {bit}"
        );
        // Input and operating condition changes have no event flag.
        let expected = matches!(bit, 12..=15 | 28 | 29);
        let quiet = SourceAlert::new(alert, Status::new([0; 7]));
        assert_eq!(quiet.is_some(), expected, "bit {bit}");
    }
    // Power state change is DFP only, 5 is source only, 2 to 4 are UFP only.
    for kind in 0..16 {
        let alert = SourceAlert::new(Alert((1 << 31) | kind), ALL_EVENTS);
        assert_eq!(alert.is_some(), matches!(kind, 1 | 5), "type {kind}");
    }
    let quiet = Status::new([0; 7]);
    assert!(SourceAlert::new(Alert(0x8000_0001), quiet).is_none()); // state not supported
    assert!(SourceAlert::new(Alert(0x8000_0005), quiet).is_some());

    // Reducing capabilities, OCP and battery 5 in one message.
    let combined = SourceAlert::new(Alert(0x8602_0005), ALL_EVENTS).unwrap();
    let alert = combined.alert();
    assert!(alert.ocp() && alert.wants_status());
    assert_eq!(
        alert.extended(),
        Some(ExtendedAlert::SourceReducingCapabilities)
    );
    assert!(alert.changed_batteries().eq(BatteryRef::new(5)));

    let bad_status = Status::new([0, 0, 0, 0x0e, 0x06, 0x01, 1]);
    for (raw, status) in [
        (0, ALL_EVENTS),
        (0x0200_0000, ALL_EVENTS), // battery change without a slot
        (0x4010_0000, ALL_EVENTS), // slot without battery change
        (0x4000_0005, ALL_EVENTS), // type without B31
        (0x4100_0000, ALL_EVENTS), // reserved B24
        (0x4000_0010, ALL_EVENTS), // reserved B4
        (0x4000_0000, bad_status),
    ] {
        assert!(SourceAlert::new(Alert(raw), status).is_none(), "{raw:#x}");
    }
}

#[test]
fn standalone_source_alerts() {
    for (alert, raw) in [
        (SourceAlert::POWER_STATE_CHANGE, 0x8000_0001),
        (SourceAlert::REDUCING_CAPABILITIES, 0x8000_0005),
        (SourceAlert::UPDATE_POWER_CAPABILITIES, 0x0000_8000),
        (SourceAlert::UPDATE_INFORMATIONAL_CAPABILITIES, 0x0000_4000),
        (SourceAlert::UPDATE_REVISION, 0x0000_2000),
        (SourceAlert::UPDATE_DISCOVERY, 0x0000_1000),
    ] {
        assert_eq!(alert.alert(), Alert(raw));
        assert_eq!(SourceAlert::new(Alert(raw), ALL_EVENTS), Some(alert));
    }
    // Fixed batteries 0 to 3 are B20…23, hot-swappable 4 to 7 are B16…19.
    for (slot, raw) in [
        (0, 0x0210_0000),
        (3, 0x0280_0000),
        (4, 0x0201_0000),
        (7, 0x0208_0000),
    ] {
        let slot = BatteryRef::new(slot).unwrap();
        let alert = SourceAlert::battery_change(slot);
        assert_eq!(alert.alert(), Alert(raw));
        assert!(alert.alert().changed_batteries().eq([slot]));
        assert!(!alert.alert().wants_status());
    }
}

#[test]
fn pps_status_rounds_to_nearest_and_never_reads_as_unsupported() {
    use Temperature::{Normal, NotSupported, OverTemperature, Warning};
    let build = |mv, ma, temperature, limit| {
        PpsStatus::new(
            Some(Millivolts(mv)),
            Some(Milliamps(ma)),
            temperature,
            limit,
        )
    };
    // 450.5 steps of 20 mV and 59.5 steps of 50 mA: halves round up.
    let status = build(9_010, 2_975, Warning, true);
    assert_eq!(status, PpsStatus([0xc3, 0x01, 0x3c, 0x0c]));
    assert_eq!(status.output_voltage(), Some(Millivolts(9_020)));
    assert_eq!(status.output_current(), Some(Milliamps(3_000)));
    assert_eq!(status.temperature(), Warning);
    assert!(status.current_limit());
    let status = build(9_009, 2_974, OverTemperature, false);
    assert_eq!(status, PpsStatus([0xc2, 0x01, 0x3b, 0x06]));
    assert_eq!(status.temperature(), OverTemperature);
    assert!(!status.current_limit());
    assert_eq!(build(0, 0, Normal, false), PpsStatus([0, 0, 0, 0x02]));

    // The step next to FFFFh and FFh, and far beyond them.
    for (mv, ma) in [(1_310_690, 12_725), (u32::MAX, u32::MAX)] {
        let status = build(mv, ma, NotSupported, false);
        assert_eq!(status, PpsStatus([0xfe, 0xff, 0xfe, 0]));
        assert_eq!(status.output_voltage(), Some(Millivolts(1_310_680)));
        assert_eq!(status.output_current(), Some(Milliamps(12_700)));
    }

    let none = PpsStatus::new(None, None, NotSupported, false);
    assert_eq!(none, PpsStatus::UNSUPPORTED);
    let voltage_only = PpsStatus::new(Some(V5), None, NotSupported, false);
    assert_eq!(voltage_only, PpsStatus([250, 0, 0xff, 0]));
    assert_eq!(voltage_only.output_current(), None);
}

#[test]
fn source_info_rounds_down_and_saturates() {
    const fn info(guaranteed: bool, dps: bool, pdps: [u32; 4]) -> SourceInfo {
        let [maximum, guaranteed_pdp, present, reported] = pdps;
        SourceInfo::new(
            guaranteed,
            dps,
            Milliwatts(maximum),
            Milliwatts(guaranteed_pdp),
            Milliwatts(present),
            Milliwatts(reported),
        )
    }
    // 67.5 W guaranteed behind a 3 A cable.
    const FIXED: SourceInfo = info(true, false, [67_500, 67_500, 60_000, 60_000]);
    assert_eq!((FIXED.sido1, FIXED.sido2), (0x8043_3c3c, Some(0x8001_0e87)));
    assert!(FIXED.guaranteed());
    assert_eq!(FIXED.dps(), Some(false));
    assert_eq!((FIXED.max_pdp_w(), FIXED.present_pdp_w()), (67, 60));
    assert_eq!(FIXED.max_pdp_mw(), Some(67_500));
    assert_eq!(FIXED.guaranteed_pdp_mw(), Some(67_500));

    // A DPS port is managed in both objects. Everything rounds down.
    let dps = info(true, true, [100_499, 7_999, 45_999, 7_900]);
    assert_eq!((dps.sido1, dps.sido2), (0x0064_2d07, Some(0x4001_900f)));
    assert!(!dps.guaranteed());
    assert_eq!(dps.dps(), Some(true));
    assert_eq!((dps.present_pdp_w(), dps.reported_pdp_w()), (45, 7));
    assert_eq!(dps.max_pdp_mw(), Some(100_000));
    assert_eq!(dps.guaranteed_pdp_mw(), Some(7_500));

    // SIDO1 holds the SIDO2 maximum without its half watt, also at the limit.
    let max = info(false, false, [u32::MAX; 4]);
    assert_eq!((max.sido1, max.sido2), (0x00ff_ffff, Some(0x0003_ffff)));
    let epr = info(false, false, [240_000, 100_000, 140_000, 100_000]);
    assert_eq!((epr.sido1, epr.sido2), (0x00f0_8c64, Some(0x0003_c0c8)));
}

#[test]
fn source_caps_extended_layout() {
    let caps = LocalSourceCaps {
        vid: 0x1234,
        pid: 0x5678,
        xid: 0x9abc_def0,
        fw_version: 0x11,
        hw_version: 0x22,
        voltage_regulation: 0b101,
        holdup_time_ms: 3,
        compliance: 0b101,
        touch_current: 0b011,
        // 150% for 20 ms at 5%; 250% for 1260 ms at 75% with droop; unused.
        peak_currents: [0x082f, 0xfff9, 0],
        touch_temp: 2,
        source_inputs: 0b111,
        battery_info: 0x21,
    };
    assert!(caps.valid_encoding());
    let block = caps.to_bytes(100, 140);
    assert_eq!(
        block,
        [
            0x34, 0x12, 0x78, 0x56, 0xf0, 0xde, 0xbc, 0x9a, 0x11, 0x22, 5, 3, 5, 3, 0x2f, 0x08,
            0xf9, 0xff, 0, 0, 2, 7, 0x21, 100, 140
        ]
    );
    let received = SourceCapsExtended::from_block(&block).unwrap();
    assert_eq!(received.as_bytes(), block);
    assert_eq!((received.vid(), received.pid()), (0x1234, 0x5678));
    assert_eq!(received.xid(), 0x9abc_def0);
    assert_eq!((received.fw_version(), received.hw_version()), (0x11, 0x22));
    assert_eq!(received.load_step_ma_per_us(), 500);
    assert_eq!((received.ioc_percent(), received.holdup_time_ms()), (90, 3));
    assert!(received.lps() && !received.ps1() && received.ps2());
    assert!(received.low_touch_current() && received.ground_pin());
    assert!(!received.protective_earth());
    let entry = |overload_percent, period_ms, duty_percent, droop| PeakEntry {
        overload_percent,
        period_ms,
        duty_percent,
        droop,
    };
    assert_eq!(
        received.peak_currents(),
        [
            entry(150, 20, 5, false),
            entry(250, 1260, 75, true),
            entry(0, 0, 0, false),
        ]
    );
    assert_eq!(received.touch_temp(), 2);
    assert_eq!(received.external_unconstrained(), Some(true));
    assert!(received.internal_battery());
    assert!(received.batteries().eq(caps.batteries()));
    assert!(received.batteries().map(BatteryRef::get).eq([0, 4, 5]));
    assert_eq!(received.spr_pdp_w(), Some(100));
    assert_eq!(received.epr_pdp_w(), Some(140));

    // Ratings above 100 W and 240 W would be invalid.
    assert_eq!(caps.to_bytes(101, 241)[23..], [100, 240]);
    assert_eq!(caps.to_bytes(65, 0)[23..], [65, 0]);
}

#[test]
fn source_caps_extended_refuses_invalid_and_reserved_codes() {
    let default = LocalSourceCaps::default();
    assert!(default.valid_encoding());
    let block = default.to_bytes(15, 0);
    assert_eq!(block[..4], [0xff, 0xff, 0, 0]); // no VID (§6.1.5)
    assert_eq!(block[4..], *[&[0; 19][..], &[15, 0]].concat());

    let valid = |change: &dyn Fn(&mut LocalSourceCaps)| {
        let mut caps = default;
        change(&mut caps);
        caps.valid_encoding()
    };
    assert!(!valid(&|c| c.pid = 1)); // PID without a VID
    assert!(valid(&|c| (c.vid, c.pid) = (0x1234, 1)));
    for code in 0..=u8::MAX {
        let ok = [
            matches!(code, 0 | 1 | 4 | 5),
            true,
            code < 8,
            code < 8,
            code < 3,
            matches!(code, 0 | 1 | 3 | 4 | 5 | 7),
            code & 0xf <= 4 && code >> 4 <= 4,
        ];
        let checked = [
            valid(&|c| c.voltage_regulation = code),
            valid(&|c| c.holdup_time_ms = code),
            valid(&|c| c.compliance = code),
            valid(&|c| c.touch_current = code),
            valid(&|c| c.touch_temp = code),
            valid(&|c| c.source_inputs = code),
            valid(&|c| c.battery_info = code),
        ];
        assert_eq!(checked, ok, "code {code:#x}");
    }
    for i in 0..3 {
        assert!(valid(&|c| c.peak_currents[i] = 0xfff9));
        assert!(!valid(&|c| c.peak_currents[i] = 26));
        assert!(!valid(&|c| c.peak_currents[i] = 0x0820)); // unused but not zero
    }
}

fn received(words: &[u32]) -> Objects {
    let header = Header::new(
        MessageType::Data(DataType::VendorDefined),
        0,
        PowerRole::Source,
        DataRole::Dfp,
        SpecRevision::Rev3,
    );
    let mut frame = [0; 30];
    let len = encode_data(header, words, &mut frame).unwrap();
    let Body::Data(objects) = Message::parse(&frame[..len]).unwrap().body else {
        panic!("not a data message")
    };
    objects
}

#[test]
fn source_identity_ack() {
    use ConnectorType::{Plug, Receptacle};
    use SvdmVersion::{V2_0, V2_1};
    let caps = LocalSourceCaps {
        vid: 0x1234,
        pid: 0x5678,
        xid: 0x9abc_def0,
        ..LocalSourceCaps::default()
    };
    let usb3 = |gen2, two_lanes, usb2| UsbData::Usb3 {
        gen2,
        two_lanes,
        usb2,
    };
    // ID Header: host B31, device B30, DFP type B25…23, connector B22…21.
    // DFP VDO v1.3: USB3 B25, USB2 B24, two lanes B11, speed B7…5, port B4…0.
    for (product, version, connector, port_number, header, id_header, dfp) in [
        (
            DfpProduct::PowerBrick,
            V2_1,
            Receptacle,
            3,
            0xff00_a841,
            0x01c0_1234,
            Some(0x6000_0003),
        ),
        (
            DfpProduct::Host(usb3(true, true, true)),
            V2_0,
            Plug,
            31,
            0xff00_a041,
            0x8160_1234,
            Some(0x6300_085f),
        ),
        (
            DfpProduct::Host(usb3(false, false, false)),
            V2_1,
            Receptacle,
            0,
            0xff00_a841,
            0x8140_1234,
            Some(0x6200_0020),
        ),
        (
            DfpProduct::Hub(UsbData::Usb2),
            V2_1,
            Receptacle,
            1,
            0xff00_a841,
            0x40c0_1234,
            Some(0x6100_0001),
        ),
        (
            DfpProduct::Undefined,
            V2_1,
            Receptacle,
            1,
            0xff00_a841,
            0x0040_1234,
            None,
        ),
    ] {
        let identity = PortIdentity {
            port_number,
            ..PortIdentity::dfp(product, connector, 0x0102)
        };
        assert!(identity.valid());
        let (words, len) = identity.ack(version, caps.vid, caps.pid, caps.xid);
        let mut expected = vec![header, id_header, 0x9abc_def0, 0x5678_0102];
        expected.extend(dfp);
        assert_eq!(words[..len], expected);

        let id = Identity::from_ack(received(&words[..len])).unwrap();
        assert_eq!((id.version(), id.xid()), (version, caps.xid));
        assert_eq!(id.header().vid(), caps.vid);
        assert_eq!(id.header().connector(), connector);
        assert_eq!(id.header().usb_host(), identity.usb_host());
        assert!(!id.header().alternate_modes());
        assert_eq!(id.header().ufp_product_type(), 0);
        assert_eq!(id.product().pid(), caps.pid);
        assert_eq!(id.product().bcd_device(), 0x0102);
        assert_eq!(id.ufp_vdo(), None);
        let vdo = id.dfp_vdo();
        assert_eq!(vdo.is_some(), dfp.is_some());
        if let Some(vdo) = vdo {
            assert_eq!((vdo.version(), vdo.port_number()), (3, port_number));
            assert_eq!(vdo.alternate_modes(), Some(0));
            let (usb, speed, lanes) = match product {
                DfpProduct::Host(UsbData::Usb3 { gen2: true, .. }) => (3, Some(2), Some(2)),
                DfpProduct::Host(_) => (2, Some(1), Some(1)),
                DfpProduct::Hub(_) => (1, Some(0), None),
                _ => (0, None, None),
            };
            assert_eq!(vdo.usb_capabilities(), usb);
            assert_eq!((vdo.highest_speed(), vdo.usb_lanes()), (speed, lanes));
        }
    }
}

#[test]
fn legacy_source_identity_has_no_dfp_type_and_bad_port_numbers_are_not_aliased() {
    let caps = LocalSourceCaps {
        vid: 0x1234,
        ..LocalSourceCaps::default()
    };
    let mut identity = PortIdentity {
        port_number: 33,
        ..PortIdentity::dfp(DfpProduct::PowerBrick, ConnectorType::Receptacle, 7)
    };
    // 33 would truncate to port 1.
    assert!(!identity.valid());
    assert_eq!(
        identity
            .ack(SvdmVersion::V2_1, caps.vid, caps.pid, caps.xid)
            .0[4],
        0x6000_0000
    );
    identity.port_number = 1;
    assert!(identity.valid());

    // PD 2.0 Table 6-23: B25…16 are zero. Host and device bits remain.
    for (product, id_header, usb) in [
        (DfpProduct::Undefined, 0x0000_1234, false),
        (DfpProduct::PowerBrick, 0x0000_1234, false),
        (DfpProduct::Hub(UsbData::Usb2), 0x4000_1234, true),
        (DfpProduct::Host(UsbData::Usb2), 0x8000_1234, true),
    ] {
        identity.dfp = Some(product);
        assert_eq!(identity.usb_communications(), usb);
        let (words, len) = identity.ack(SvdmVersion::V1_0, caps.vid, caps.pid, caps.xid);
        assert_eq!(words[..len], [0xff00_8041, id_header, 0, 7]);
        let id = Identity::from_ack(received(&words[..len])).unwrap();
        assert_eq!(id.version(), SvdmVersion::V1_0);
        assert_eq!(id.header().dfp_product_type(), dfp_product::NONE);
        assert_eq!(id.dfp_vdo(), None);
    }

    identity.connector = ConnectorType::Unknown;
    assert!(!identity.valid());
}

/// §6.4.12.3, Figure 6.5: UFP VDO, pad, DFP VDO.
#[test]
fn identity_of_a_port_with_both_data_roles() {
    let kinds = ModeKinds {
        reconfiguring: true,
        ..ModeKinds::NONE
    };
    let identity = PortIdentity {
        ufp: Some(UfpProduct::Peripheral(UsbData::Usb3 {
            gen2: true,
            two_lanes: true,
            usb2: true,
        })),
        ufp_modes: UfpModes {
            kinds,
            no_vbus: true,
            vconn: Some(VconnPower::W1_5),
        },
        dfp_modes: kinds,
        ..PortIdentity::dfp(
            DfpProduct::Host(UsbData::Usb2),
            ConnectorType::Receptacle,
            0x0102,
        )
    };
    assert!(identity.valid() && identity.alternate_modes() && !identity.usb4());
    let (words, len) = identity.ack(SvdmVersion::V2_1, 0x1234, 0x5678, 9);
    let expected = [
        0xff00_a841,
        0xd540_1234,
        9,
        0x5678_0102,
        0x6500_09d2,
        0,
        0x6100_0200,
    ];
    assert_eq!(words[..len], expected);
    let id = Identity::from_ack(received(&words)).unwrap();
    let ufp = id.ufp_vdo().unwrap();
    assert_eq!((ufp.alternate_modes(), ufp.highest_speed()), (2, 2));
    assert_eq!(ufp.vbus_required(), Some(false));
    assert_eq!(ufp.vconn_power(), Some(Milliwatts(1_500)));
    assert_eq!(id.dfp_vdo().unwrap().alternate_modes(), Some(2));

    // PD 2.0 has neither these VDOs nor the DFP product type.
    let (words, len) = identity.ack(SvdmVersion::V1_0, 0x1234, 0x5678, 9);
    assert_eq!(words[..len], [0xff00_8041, 0xd400_1234, 9, 0x5678_0102]);

    // Table 6.35: a PSD has no VDO, so the DFP VDO comes first.
    let bank = PortIdentity {
        ufp: Some(UfpProduct::PowerOnly),
        ..PortIdentity::dfp(DfpProduct::PowerBrick, ConnectorType::Receptacle, 0)
    };
    assert!(bank.valid() && !bank.usb_communications());
    let (words, len) = bank.ack(SvdmVersion::V2_1, 0x1234, 0, 0);
    assert_eq!(words[..len], [0xff00_a841, 0x19c0_1234, 0, 0, 0x6000_0000]);
    let id = Identity::from_ack(received(&words[..len])).unwrap();
    assert!(id.ufp_vdo().is_none() && id.dfp_vdo().is_some());

    // Modes need a VDO that describes them, and a mode controller needs modes.
    let controller = DfpProduct::AlternateModeController;
    for invalid in [
        PortIdentity {
            ufp: None,
            ..identity
        },
        PortIdentity {
            dfp: None,
            ..identity
        },
        PortIdentity {
            ufp_modes: identity.ufp_modes,
            ..bank
        },
        PortIdentity {
            dfp: Some(controller),
            ..bank
        },
        PortIdentity {
            ufp: None,
            dfp: None,
            ..bank
        },
        PortIdentity {
            ufp_modes: UfpModes {
                kinds: ModeKinds::NONE,
                ..identity.ufp_modes
            },
            ..identity
        },
    ] {
        assert!(!invalid.valid(), "{invalid:?}");
    }
    let controller = PortIdentity {
        dfp: Some(controller),
        dfp_modes: kinds,
        ..bank
    };
    assert!(controller.valid());
    assert_eq!(controller.ack(SvdmVersion::V2_1, 0, 0, 0).0[1], 0x1a40_0000);
}

/// Tables 6.40 and 6.43.
#[test]
fn usb4_and_billboard_identities() {
    for (speed, usb3, code) in [
        (Usb4Speed::Gen2, None, 0x0000_0002),
        (Usb4Speed::Gen3, Some(UsbLanes::One), 0x0400_0003),
        (Usb4Speed::Gen4, Some(UsbLanes::Two), 0x0400_0804),
    ] {
        let usb = UsbData::Usb4 { speed, usb3 };
        let identity = PortIdentity::ufp(UfpProduct::Hub(usb), ConnectorType::Plug, 0);
        assert!(identity.usb4() && identity.usb_device());
        let vdo = identity.ack(SvdmVersion::V2_1, 0, 0, 0).0[4];
        assert_eq!(vdo, 0x6900_0000 | code);
        let identity = PortIdentity::dfp(DfpProduct::Host(usb), ConnectorType::Plug, 0);
        assert!(identity.usb4() && identity.usb_host());
        let vdo = identity.ack(SvdmVersion::V2_1, 0, 0, 0).0[4];
        let expected = (code >> 26) << 25 | code & 0x800 | (code & 7) << 5;
        assert_eq!(vdo, 0x6500_0000 | expected);
    }
    let billboard = PortIdentity::ufp(UfpProduct::Billboard, ConnectorType::Plug, 0);
    assert!(billboard.usb_device() && !billboard.usb4());
    let words = billboard.ack(SvdmVersion::V2_1, 0, 0, 0).0;
    assert_eq!((words[1], words[4]), (0x5060_0000, 0x6200_0000));
}

#[test]
fn source_fixed_flags_and_peak_current() {
    type Flag = (
        fn(SourceFixed, bool) -> SourceFixed,
        fn(SourceFixed) -> bool,
        u32,
    );
    let first = SourceFixed::new(V5, A3);
    assert_eq!(first.0, 0x0001_912c); // 100 x 50 mV, 300 x 10 mA
    let flags: [Flag; 7] = [
        (
            SourceFixed::with_dual_role_power,
            SourceFixed::dual_role_power,
            29,
        ),
        (
            SourceFixed::with_usb_suspend_supported,
            SourceFixed::usb_suspend_supported,
            28,
        ),
        (
            SourceFixed::with_unconstrained_power,
            SourceFixed::unconstrained_power,
            27,
        ),
        (
            SourceFixed::with_usb_communications_capable,
            SourceFixed::usb_communications_capable,
            26,
        ),
        (
            SourceFixed::with_dual_role_data,
            SourceFixed::dual_role_data,
            25,
        ),
        (
            SourceFixed::with_unchunked_extended_messages,
            SourceFixed::unchunked_extended_messages,
            24,
        ),
        (SourceFixed::with_epr_capable, SourceFixed::epr_capable, 23),
    ];
    for (with, get, bit) in flags {
        let set = with(first, true);
        assert_eq!(set.0, 0x0001_912c | 1 << bit, "bit {bit}");
        assert!(get(set) && !get(first));
        assert_eq!(with(set, false), first);
        assert_eq!(flags.iter().filter(|(_, get, _)| get(set)).count(), 1);
        assert!(SourcePdo::Fixed(set).valid_encoding(true));
        assert!(!SourcePdo::Fixed(set).valid_encoding(false));
    }
    for (peak, raw) in [
        (PeakCurrent::Ioc, 0x0001_912c),
        (PeakCurrent::Overload1, 0x0011_912c),
        (PeakCurrent::Overload2, 0x0021_912c),
        (PeakCurrent::Overload3, 0x0031_912c),
    ] {
        let pdo = SourceFixed(0x0031_912c).with_peak_current(peak);
        assert_eq!((pdo.0, pdo.peak_current()), (raw, peak));
        assert!(SourcePdo::Fixed(pdo).valid_encoding(false));
    }
}

#[test]
fn source_apdo_builders() {
    let avs = SprAvs::new(A3, Milliamps(2_250));
    assert_eq!(avs.0, 0xe004_b0e1); // 300 and 225 x 10 mA
    assert_eq!(avs.with_peak_current(PeakCurrent::Overload2).0, 0xe804_b0e1);
    assert_eq!(
        (avs.max_current_15v(), avs.max_current_20v()),
        (A3, Milliamps(2_250))
    );
    assert_eq!(SprAvs::new(A3, Milliamps(0)).0, 0xe004_b000); // up to 15 V
    let five = Milliamps(5_000);
    assert!(SprAvs::new(five, five).is_valid());
    assert!(!SprAvs::new(Milliamps(5_010), five).is_valid());
    assert!(!SprAvs::new(five, Milliamps(5_010)).is_valid());

    let pps = Pps::new(V5, Millivolts(11_000), A3);
    assert_eq!(pps.0, 0xc0dc_323c); // 110 and 50 x 100 mV, 60 x 50 mA
    let limited = pps.with_power_limited(true);
    assert_eq!(limited.0, 0xc8dc_323c);
    assert!(limited.power_limited() && !pps.power_limited());
    assert_eq!(limited.with_power_limited(false), pps);

    let epr = EprAvs::new(Millivolts(15_000), Millivolts(28_000), Milliwatts(140_000));
    assert_eq!(epr.0, 0xd230_968c); // 280 and 150 x 100 mV, 140 W
    assert_eq!(epr.with_peak_current(PeakCurrent::Overload3).0, 0xde30_968c);
}

#[test]
fn source_pdo_encoding_rejects_exactly_the_reserved_bits() {
    let v9 = Millivolts(9_000);
    // Word, number of bits below its type and reserved mask (Tables 6.10 to
    // 6.13, 6.15, 6.16).
    for (word, bits, reserved) in [
        (SourceFixed::new(v9, A3).0, 30, 0x3fc0_0000),
        (Battery::new(V5, v9, Milliwatts(27_000)).0, 30, 0),
        (Variable::new(V5, v9, A3).0, 30, 0),
        (0xc0dc_323c, 28, 0x0601_0080),
        (0xe004_b0e1, 28, 0x03f0_0000),
        (0xd230_968c, 28, 0x0001_0000),
    ] {
        let pdo = SourcePdo::from_raw(word);
        assert!(pdo.valid_encoding(false), "{word:#x}");
        for bit in 0..bits {
            let changed = SourcePdo::from_raw(word ^ (1 << bit));
            let expected = reserved & (1 << bit) == 0;
            assert_eq!(changed.valid_encoding(false), expected, "{word:#x} {bit}");
        }
    }
    // Table 6.8: B22 is the only reserved bit of the first PDO.
    for bit in 0..30 {
        let first = SourcePdo::from_raw(0x0001_912c ^ (1 << bit));
        assert_eq!(first.valid_encoding(true), bit != 22, "bit {bit}");
    }
    assert!(!SourcePdo::from_raw(0xf000_0000).valid_encoding(false));
    // A word wrapped in the wrong variant.
    assert!(!SourcePdo::Fixed(SourceFixed(0xc0dc_323c)).valid_encoding(false));
    assert!(!SourcePdo::Pps(Pps(0xe004_b0e1)).valid_encoding(false));
}
