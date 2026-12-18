//! Local and remote information AMSs share a contract, but have different
//! slot, target, endianness and unsupported-response rules.

use super::*;
use pd_message::country::CountryCode;
use pd_message::vdm::{ConnectorType, UfpProduct, UsbData};

fn information_port(script: impl FnOnce(&Port, &mut dyn FnMut())) {
    let config = Config {
        spr: &[SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000)))],
        epr: &[],
        extended: SinkCapsExtended {
            vid: 0x1234,
            pid: 0x5678,
            battery_info: 0x11, // references 0 and 4
            spr_pdp_w: [1, 10, 10],
            ..Default::default()
        },
        no_usb_suspend: true,
    };
    let port = Port {
        fixed: BatterySnapshot::present(
            ManufacturerInfo::new(1, 2, b"B").unwrap(),
            Some(291),
            None,
            Some((0, ChargeState::Discharging)),
        ),
        countries: vec![
            CountryInfo::new(CountryCode::new(*b"CN").unwrap(), &[0, 0xff]).unwrap(),
            CountryInfo::new(CountryCode::new(*b"JP").unwrap(), &[1]).unwrap(),
        ],
        ..Port::default()
    };
    replay_on(port, config, script);
}

#[test]
fn unserviceable_local_information_fails_before_phy_access() {
    let _guard = CLOCK.lock().unwrap_or_else(|e| e.into_inner());
    let record = CountryInfo::new(CountryCode::new(*b"CN").unwrap(), &[1]).unwrap();
    let unknown = PortIdentity {
        connector: ConnectorType::Unknown,
        ..identity(UfpProduct::PowerOnly)
    };
    for (battery_info, countries, identity) in [
        (1, vec![], None),               // fixed battery missing
        (0x50, vec![], None),            // no fifth hot-swappable slot
        (0, vec![record, record], None), // ambiguous country lookup
        (0, vec![], Some(unknown)),
        (
            0,
            vec![],
            Some(identity(UfpProduct::Peripheral(UsbData::Usb2))),
        ), // data disabled in PDO
    ] {
        let port = Port {
            identity,
            countries,
            ..Port::default()
        };
        let config = Config {
            spr: &[SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000)))],
            epr: &[],
            extended: SinkCapsExtended {
                battery_info,
                spr_pdp_w: [1, 10, 10],
                ..Default::default()
            },
            no_usb_suspend: true,
        };
        let (mut phy, mut policy) = (&port, &port);
        let mut engine = std::pin::pin!(run(&mut phy, &mut policy, config));
        assert!(matches!(
            engine
                .as_mut()
                .poll(&mut Context::from_waker(Waker::noop())),
            Poll::Ready(Err(pd_sink::Error::InvalidConfig))
        ));
        assert!(port.vbus.borrow().is_empty());
    }
}

fn identity(product: UfpProduct) -> PortIdentity {
    PortIdentity::ufp(product, ConnectorType::Receptacle, 0x0210)
}

fn with_identity(product: UfpProduct, script: impl FnOnce(&Port, &mut dyn FnMut())) {
    let id = identity(product);
    let config = Config {
        spr: &[SinkPdo::Fixed(
            SinkFixed::new(Mv(5_000), Ma(2_000)).with_usb_communications_capable(id.usb_device()),
        )],
        epr: &[],
        extended: SinkCapsExtended {
            vid: 0x1234,
            pid: 0x5678,
            xid: 0xaabb_ccdd,
            spr_pdp_w: [1, 10, 10],
            ..Default::default()
        },
        no_usb_suspend: true,
    };
    replay_on(
        Port {
            identity: Some(id),
            ..Port::default()
        },
        config,
        script,
    );
}

#[test]
fn local_identity_uses_the_port_ids_and_the_requested_svdm_layout() {
    let usb = UsbData::Usb3 {
        gen2: true,
        two_lanes: true,
        usb2: true,
    };
    with_identity(UfpProduct::Peripheral(usb), |port, poll| {
        port.contract(poll);
        port.deny_start.set(true);
        port.blocked.set(true);
        port.feed(&[
            &[0xaf, 0x17, 0x21, 0xa8, 0, 0xff], // v2.1; B5 reserved
            &[0xaf, 0x19, 1, 0xa0, 0, 0xff],    // v2.0
            &[0xaf, 0x1b, 1, 0x80, 0, 0xff],    // v1.0: no UFP VDO
        ]);
        poll();
        let tx = port.take_tx();
        assert_eq!(tx.len(), 3);
        assert_eq!(
            tx[0],
            [
                0x8f, 0x52, 0x41, 0xa8, 0, 0xff, 0x34, 0x12, 0x40, 0x50, 0xdd, 0xcc, 0xbb, 0xaa,
                0x10, 2, 0x78, 0x56, 2, 8, 0, 0x65,
            ]
        );
        assert_eq!(tx[1][..4], [0x8f, 0x54, 0x41, 0xa0]);
        assert_eq!(tx[1][4..], tx[0][4..]);
        assert_eq!(
            tx[2],
            [
                0x8f, 0x46, 0x41, 0x80, 0, 0xff, 0x34, 0x12, 0, 0x50, 0xdd, 0xcc, 0xbb, 0xaa, 0x10,
                2, 0x78, 0x56,
            ]
        );
        port.deny_start.set(false);
        port.blocked.set(false);
        // The responder also learned the common version for local discovery.
        port.send(
            poll,
            Command::DiscoverIdentity,
            &[0x8f, 0x18, 1, 0x80, 0, 0xff],
        );
    });
    with_identity(UfpProduct::Hub(UsbData::Usb2), |port, poll| {
        port.contract(poll);
        port.feed(&[&[0xaf, 0x17, 1, 0xa8, 0, 0xff]]);
        poll();
        let tx = port.take_tx();
        assert_eq!(
            tx[0][..10],
            [0x8f, 0x52, 0x41, 0xa8, 0, 0xff, 0x34, 0x12, 0x40, 0x48]
        );
        assert_eq!(tx[0][18..], [0, 0, 0, 0x61]);
    });
}

#[test]
fn local_identity_never_advertises_data_for_a_power_only_sink() {
    with_identity(UfpProduct::PowerOnly, |port, poll| {
        port.contract(poll);
        port.feed(&[&[0xaf, 0x17, 1, 0xa8, 0, 0xff]]);
        poll();
        assert_eq!(
            port.take_tx(),
            [[
                0x8f, 0x42, 0x41, 0xa8, 0, 0xff, 0x34, 0x12, 0x40, 0x18, 0xdd, 0xcc, 0xbb, 0xaa,
                0x10, 2, 0x78, 0x56,
            ]]
        );
    });
    with_identity(UfpProduct::PowerOnly, |port, poll| {
        port.feed(&[&[0x61, 0x11, 0x2c, 0x91, 1, 0], &[0x63, 3], &[0x66, 5]]);
        poll();
        port.take_tx();
        port.feed(&[&[0x6f, 0x17, 1, 0x80, 0, 0xff]]);
        poll();
        // Neither PSD nor the connector field exists in PD 2.0.
        assert_eq!(
            port.take_tx(),
            [[
                0x4f, 0x42, 0x41, 0x80, 0, 0xff, 0x34, 0x12, 0, 0, 0xdd, 0xcc, 0xbb, 0xaa, 0x10, 2,
                0x78, 0x56,
            ]]
        );
    });
}

#[test]
fn invalid_discovery_cannot_downgrade_the_local_version_or_obtain_an_ack() {
    // A later 2.x version is not invalid: it gets an ACK of version 2.1 (§8.5.1).
    with_identity(UfpProduct::PowerOnly, |port, poll| {
        port.contract(poll);
        for (id, minor) in [(3, 0xb0), (4, 0xb8)] {
            port.feed(&[&[0xaf, 0x11 | id << 1, 1, minor, 0, 0xff]]);
            poll();
            assert_eq!(port.take_tx()[0][2..6], [0x41, 0xa8, 0, 0xff]);
        }
        port.send(
            poll,
            Command::DiscoverIdentity,
            &[0x8f, 0x16, 1, 0xa8, 0, 0xff],
        );
    });
    with_identity(UfpProduct::PowerOnly, |port, poll| {
        port.contract(poll);
        port.feed(&[
            &[0xaf, 0x17, 1, 0x80, 1, 0xff],             // wrong SID
            &[0xaf, 0x29, 1, 0x80, 0, 0xff, 1, 0, 0, 0], // trailing VDO
            &[0xaf, 0x1b, 2, 0xa8, 0, 0xff],             // no SVIDs
            &[0xaf, 0x1d, 6, 0xa9, 1, 0xff],             // Attention has no response
        ]);
        poll();
        assert_eq!(
            port.take_tx(),
            [
                [0x8f, 0x12, 0x81, 0x80, 1, 0xff],
                [0x8f, 0x14, 0x81, 0x80, 0, 0xff],
                [0x8f, 0x16, 0x82, 0xa8, 0, 0xff],
            ]
        );
        port.send(
            poll,
            Command::DiscoverIdentity,
            &[0x8f, 0x18, 1, 0xa8, 0, 0xff],
        );
    });
    replay(|port, poll| {
        port.contract(poll);
        port.feed(&[&[0xaf, 0x17, 1, 0xa8, 0, 0xff]]);
        poll();
        assert_eq!(port.take_tx(), [[0x8f, 0x12, 0x81, 0xa8, 0, 0xff]]);
    });
}

#[test]
fn partner_sink_information_is_not_a_new_offer_and_unknown_formats_do_not_extend_the_timer() {
    replay(|port, poll| {
        port.contract(poll);
        let source = port.source.take();
        let query = Command::GetSinkCapabilitiesExtended;
        port.send(poll, query, &[0x96, 2]);
        let mut reply = [
            0xaf, 0xf7, 24, 0x80, 0x34, 0x12, 0x78, 0x56, 1, 2, 3, 4, 5, 6, 1, 0xfe, 0xff, 0xff,
            0xff, 4, 0x15, 0xa1, 1, 101, 100, 0, 140, 241, 0, 0,
        ];
        port.feed(&[&reply]);
        poll();
        let [Event::SinkCapabilitiesExtended(caps)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(caps.as_bytes(), &reply[4..28]);
        assert_eq!(
            (caps.vid(), caps.pid(), caps.xid()),
            (0x1234, 0x5678, 0x04030201)
        );
        assert_eq!((caps.fw_version(), caps.hw_version()), (5, 6));
        assert_eq!(caps.load_step_ma_per_us(), 150);
        assert_eq!(caps.load_characteristics().overload_percent, 250);
        assert_eq!(
            (caps.compliance(), caps.touch_temp(), caps.sink_modes()),
            (7, 1, 0x21)
        );
        assert!(caps.batteries().map(BatteryRef::get).eq([4]));
        assert_eq!(caps.spr_pdp_w(), [Some(1), None, Some(100)]);
        assert_eq!(caps.epr_pdp_w(), [Some(0), Some(140), None]);

        port.send(poll, query, &[0x96, 4]);
        advance(39);
        reply[1] = 0xf9;
        reply[14] = 2; // Table 6.70: unknown SKEDB version, ignore the message
        port.feed(&[&reply]);
        poll();
        assert!(port.events.take().is_empty());
        advance(1);
        poll();
        assert_eq!(port.events.take(), [Event::QueryTimeout]);

        port.send(poll, query, &[0x96, 6]);
        reply[1] = 0xeb;
        reply[2] = 21; // earlier layout ends at SPR Maximum PDP
        reply[14] = 1;
        port.feed(&[&reply[..26]]);
        poll();
        let [Event::SinkCapabilitiesExtended(old)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(old.spr_pdp_w(), caps.spr_pdp_w());
        assert_eq!(old.epr_pdp_w(), [None; 3]);
        assert!(port.take_tx().is_empty());
        assert!(source.is_some() && port.source.get().is_none()); // no new select
    });
}

#[test]
fn local_battery_replies_distinguish_zero_charge_empty_and_invalid_slots() {
    information_port(|port, poll| {
        port.contract(poll);
        port.blocked.set(true);
        port.deny_start.set(true);
        port.feed(&[
            &[0xb6, 7], // Get_Sink_Cap_Extended
            &[0xa3, 0x99, 1, 0x80, 0, 0],
            &[0xa4, 0x9b, 1, 0x80, 0, 1], // nonzero padding
            &[0xa3, 0x9d, 1, 0x80, 4, 0],
            &[0xa4, 0x9f, 1, 0x80, 4, 0],
            &[0xa3, 0x91, 1, 0x80, 1, 0], // valid index, unadvertised
            &[0xa4, 0x93, 1, 0x80, 255, 0],
        ]);
        poll();
        let tx = port.take_tx();
        assert_eq!(tx.len(), 7);
        assert_eq!(tx[0][..4], [0x8f, 0xf2, 24, 0x80]);
        assert_eq!(tx[0][4 + 16], 0x11);
        assert_eq!(
            tx[1],
            [0x85, 0xb4, 9, 0x80, 1, 0, 2, 0, 0x23, 1, 0xff, 0xff, 0, 0]
        );
        assert_eq!(tx[2], [0x85, 0x16, 0, 6, 0, 0]); // present, discharging, 0 Wh
        assert_eq!(
            tx[3],
            [0x85, 0xb8, 9, 0x80, 0xff, 0xff, 0, 0, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(tx[4], [0x85, 0x1a, 0, 0, 0xff, 0xff]);
        assert_eq!(
            tx[5],
            [0x85, 0xbc, 9, 0x80, 0xff, 0xff, 0, 0, 0, 0, 0, 0, 1, 0]
        );
        assert_eq!(tx[6], [0x85, 0x1e, 0, 1, 0xff, 0xff]);
        assert!(port.events.take().is_empty());
    });
}

#[test]
fn local_manufacturer_info_does_not_confuse_port_battery_and_unknown_targets() {
    information_port(|port, poll| {
        port.contract(poll);
        port.feed(&[
            &[0xa6, 0x97, 2, 0x80, 0, 0xff], // reserved reference
            &[0xa6, 0x99, 2, 0x80, 1, 0],
            &[0xa6, 0x9b, 2, 0x80, 1, 8],
            &[0xa6, 0x9d, 2, 0x80, 2, 0],
            &[0xa6, 0x9f, 2, 0x80, 1, 4],
        ]);
        poll();
        let tx = port.take_tx();
        assert_eq!(tx.len(), 5);
        assert_eq!(
            tx[0],
            [0x87, 0xa2, 6, 0x80, 0x34, 0x12, 0x78, 0x56, b'P', 0]
        );
        assert_eq!(tx[1], [0x87, 0xa4, 6, 0x80, 1, 0, 2, 0, b'B', 0]);
        for (id, block) in tx[2..].iter().enumerate() {
            assert_eq!(block[..4], [0x87, 0xd6 + 2 * id as u8, 18, 0x80]);
            assert_eq!(&block[4..], b"\xff\xff\0\0Not Supported\0");
        }
    });
}

#[test]
fn button_edges_track_acknowledgments_not_attempts_or_unrelated_wake_events() {
    replay(|port, poll| {
        port.contract(poll);
        let press = SinkAlert::POWER_BUTTON_PRESS;
        let release = SinkAlert::POWER_BUTTON_RELEASE;
        let wake = SinkAlert::CONTROLLER_WAKE;
        // No Status provider: these events have no Get_Status fields.
        port.tx_error.set(Some(TxError::Discarded));
        port.send(
            poll,
            Command::SendAlert(press),
            &[0x86, 0x12, 2, 0, 0, 0x80],
        );
        assert_eq!(port.events.take(), [Event::Interrupted]);
        port.command.set(Some(Command::SendAlert(release)));
        advance(EARLY_ANSWER);
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.take_tx().is_empty());

        for (alert, id, code) in [(press, 0x14, 2), (wake, 0x16, 4), (release, 0x18, 3)] {
            port.send(
                poll,
                Command::SendAlert(alert),
                &[0x86, id, code, 0, 0, 0x80],
            );
            advance(40); // tSenderResponse
            poll();
            assert_eq!(
                port.events.take(),
                [Event::AlertSent(alert), Event::AlertFinished]
            );
            if alert == press {
                port.command.set(Some(Command::SendAlert(press)));
                poll();
                assert_eq!(port.events.take(), [Event::InvalidCommand]);
                assert!(port.take_tx().is_empty());
            }
        }
    });
}

#[test]
fn battery_alert_and_status_use_different_slot_bit_orders() {
    information_port(|port, poll| {
        port.contract(poll);
        let change = |index| SinkAlert::battery_change(BatteryRef::new(index).unwrap());
        port.command.set(Some(Command::SendAlert(change(5))));
        poll();
        assert_eq!(port.events.take(), [Event::InvalidCommand]);
        assert!(port.take_tx().is_empty());

        let battery = ManufacturerInfo::new(3, 4, b"").unwrap();
        port.swappable.set(Some(
            BatterySnapshot::present(battery, None, None, None).unwrap(),
        ));
        port.send(
            poll,
            Command::SendAlert(change(4)),
            &[0x86, 0x12, 0, 0, 1, 2],
        );
        // Battery-only events require no Get_Status provider.
        port.feed(&[&[0xa4, 0x97, 1, 0x80, 4, 0]]);
        poll();
        assert_eq!(port.take_tx(), [[0x85, 0x14, 0, 2, 0xff, 0xff]]);
        assert_eq!(
            port.events.take(),
            [Event::AlertSent(change(4)), Event::AlertFinished]
        );

        let status = Status::new([0, 8, 0x10, 0, 0, 0, 0]);
        port.status.set(Some(status));
        port.feed(&[&[0xb2, 9]]);
        poll();
        assert_eq!(port.events.take(), [Event::StatusSent(status)]);
        assert_eq!(port.take_tx()[0][6], 0x10);
        port.swappable.set(None);
        port.feed(&[&[0xb2, 11]]);
        poll();
        assert_eq!(port.take_tx(), [[0x90, 8]]); // stale power input must not be sent
        assert!(port.events.take().is_empty());
    });
}

#[test]
fn country_requests_and_responses_use_opposite_character_order_on_the_wire() {
    information_port(|port, poll| {
        port.contract(poll);
        port.feed(&[
            &[0xb5, 7],
            &[0xa7, 0x19, 0xff, 0xff, b'N', b'C'], // reserved low bits ignored
            &[0xa7, 0x1b, 0, 0, b'S', b'U'],
        ]);
        poll();
        let tx = port.take_tx();
        assert_eq!(tx.len(), 3);
        assert_eq!(tx[0], [0x8e, 0xa2, 6, 0x80, 2, 0, b'C', b'N', b'J', b'P']);
        assert_eq!(tx[1], [0x8d, 0xa4, 6, 0x80, b'C', b'N', 0, 0, 0, 0xff]);
        assert_eq!(tx[2][..4], [0x8d, 0xe6, 21, 0x80]);
        assert_eq!(&tx[2][4..], b"US\0\0Unsupported Code\0\0");
        assert!(port.events.take().is_empty());
    });
    replay(|port, poll| {
        port.contract(poll);
        port.send(poll, Command::GetCountryCodes, &[0x95, 2]);
        port.feed(&[&[0xae, 0xa7, 6, 0x80, 2, 0xff, b'C', b'N', b'J', b'P']]);
        poll();
        let [Event::CountryCodes(codes)] = port.events.take()[..] else {
            panic!()
        };
        assert!(codes.iter().map(CountryCode::bytes).eq([*b"CN", *b"JP"]));
        let cn = codes.iter().next().unwrap();
        port.send(
            poll,
            Command::GetCountryInfo(cn),
            &[0x87, 0x14, 0, 0, b'N', b'C'],
        );
        port.feed(&[&[0xad, 0xa9, 6, 0x80, b'C', b'N', 0xff, 0xff, 0, 0xff]]);
        poll();
        let [Event::CountryInfo(info)] = port.events.take()[..] else {
            panic!()
        };
        assert_eq!(info.code(), cn);
        assert_eq!(info.data(), [0, 0xff]);
        port.send(
            poll,
            Command::GetCountryInfo(cn),
            &[0x87, 0x16, 0, 0, b'N', b'C'],
        );
        port.feed(&[&[0xad, 0xab, 5, 0x80, b'J', b'P', 0, 0, 1, 0]]);
        poll();
        assert_eq!(port.events.take(), [Event::SoftReset]); // wrong country
    });
}
