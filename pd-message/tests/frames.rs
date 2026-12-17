//! Guards the frame length and Chunking rules (Tables 6.3, 6.57; Figure 6.1),
//! where an off-by-one silently corrupts or drops partner messages.

use pd_message::extended::{Assembler, ChunkError, ChunkProgress, ExtendedControl, ExtendedHeader};
use pd_message::header::{ControlType, DataType, ExtendedType};
use pd_message::message::{Objects, encode_chunk, encode_chunk_request, encode_data};
use pd_message::pdo::{FrsCurrent, SinkFixed, SourcePdo};
use pd_message::status::{
    Alert, BatteryCapabilities, BatteryCapacity, BatteryStatus, ChargeState, PeakCurrent,
    SourceCapsExtended, Status,
};
use pd_message::units::{Milliamps, Millivolts, Milliwatts};
use pd_message::vdm::{
    CableIdentity, CableKind, Identity, Modes, Sbu, SvdmVersion, SvidPage, UfpPower,
};
use pd_message::{
    Body, DataRole, Header, Message, MessageType, ParseError, PowerRole, SpecRevision,
};

fn sink_header(kind: MessageType, id: u8) -> Header {
    Header::new(kind, id, PowerRole::Sink, DataRole::Ufp, SpecRevision::Rev3)
}

#[test]
fn chunked_extended_control_frame() {
    // EPR_Get_Source_Cap as sent by a Sink: header, Chunked extended header with
    // Data Size 2, ECDB, no padding needed.
    let frame = [0x90, 0x92, 0x02, 0x80, 0x01, 0x00];
    let message = Message::parse(&frame).unwrap();
    assert_eq!(
        message.message_type(),
        MessageType::Extended(ExtendedType::ExtendedControl)
    );
    assert_eq!(message.header.message_id(), 1);
    let Body::Extended { header, payload } = message.body else {
        panic!("not extended")
    };
    assert!(header.chunked());
    assert_eq!(
        ExtendedControl::from_type(payload[0]),
        ExtendedControl::EprGetSourceCap
    );

    let mut out = [0; 8];
    let len = encode_chunk(
        message.header,
        0,
        &ExtendedControl::EprGetSourceCap.to_bytes(),
        &mut out,
    )
    .unwrap();
    assert_eq!(out[..len], frame);
}

#[test]
fn captured_battery_query_ignores_padding_but_encodes_zero() {
    // Frame 3 of the same capture as the PPS ramp in pd-sink/tests/captures:
    // the byte after battery reference 0 was nonzero.
    let raw = [0xa4, 0x91, 1, 0x80, 0, 1];
    let frame = Message::parse(&raw).unwrap();
    let Body::Extended { payload, .. } = frame.body else {
        panic!("expected battery query")
    };
    assert_eq!(payload, [0]);
    let mut out = [0xff; 6];
    let len = encode_chunk(frame.header, 0, payload, &mut out).unwrap();
    assert_eq!(out[..len], [0xa4, 0x91, 1, 0x80, 0, 0]);
}

#[test]
fn unchunked_frames_use_data_size_and_cannot_signal_a_chunk() {
    // Number of Data Objects and Extended Header bit 9 are reserved, not
    // length inputs. Additional fields are allowed *within* Data Size.
    let frame = [0xac, 0xf1, 5, 0x02, 0xfe, 0, 0x26, 0, 0xff];
    let Body::Extended { payload, .. } = Message::parse(&frame).unwrap().body else {
        panic!("expected unchunked data")
    };
    assert_eq!(payload, &frame[4..]);
    // Request Chunk or a nonzero Chunk Number.
    for flags in [0x04, 0x08] {
        assert_eq!(
            Message::parse(&[0xac, 0x81, 0, flags]),
            Err(ParseError::InvalidChunk)
        );
    }
    for size in [0, 3] {
        assert_eq!(
            Message::parse(&[0xac, 0x81, size, 0, 0, 9]),
            Err(ParseError::InvalidDataSize)
        );
    }
}

#[test]
fn a_phantom_final_chunk_is_not_empty_data_or_a_chunk_request() {
    // Chunk 1 cannot exist if the whole block fits in the first 26 bytes.
    for size in [0, 1, 26] {
        assert_eq!(
            Message::parse(&[0xac, 0x91, size, 0x88, 0, 0]),
            Err(ParseError::InvalidChunk)
        );
    }
    assert!(Message::parse(&[0xac, 0x91, 27, 0x88, 1, 0]).is_ok());
    assert!(Message::parse(&[0xac, 0x91, 0, 0x8c, 0, 0]).is_ok());
    assert_eq!(
        Message::parse(&[0xac, 0x91, 0, 0xd0, 0, 0]),
        Err(ParseError::ReservedChunk)
    );
}

#[test]
fn source_capabilities_round_trip() {
    let pdos = [0x0801_912c_u32, 0x0002_d12c, 0xc8dc_2178];
    let header = Header::new(
        MessageType::Data(DataType::SourceCapabilities),
        3,
        PowerRole::Source,
        DataRole::Dfp,
        SpecRevision::Rev3,
    );
    let mut out = [0; 30];
    let len = encode_data(header, &pdos, &mut out).unwrap();
    let message = Message::parse(&out[..len]).unwrap();
    assert_eq!(message.objects(), pdos);
    assert!(matches!(SourcePdo::from_raw(pdos[2]), SourcePdo::Pps(_)));
    assert_eq!(
        Message::parse(&out[..len - 1]),
        Err(ParseError::LengthMismatch)
    );
}

#[test]
fn control_frame_rejects_trailing_bytes() {
    let mut out = [0; 4];
    let len = pd_message::message::encode_control(
        sink_header(MessageType::Control(ControlType::Accept), 0),
        &mut out,
    )
    .unwrap();
    assert_eq!(Message::parse(&out[..len]).unwrap().body, Body::Control);
    assert_eq!(Message::parse(&out), Err(ParseError::LengthMismatch));
}

fn vdm(words: &[u32]) -> Objects {
    let header = sink_header(MessageType::Data(DataType::VendorDefined), 0);
    let mut frame = [0; 30];
    let len = encode_data(header, words, &mut frame).unwrap();
    let Body::Data(objects) = Message::parse(&frame[..len]).unwrap().body else {
        panic!("expected data objects")
    };
    objects
}

#[test]
fn a_sink_states_the_current_it_needs_in_a_fast_role_swap() {
    // Table 6.17, B24..23.
    let plain = SinkFixed(0x2601_912c);
    for (bits, current) in [
        (0, FrsCurrent::NotSupported),
        (1, FrsCurrent::Default),
        (2, FrsCurrent::Current1A5),
        (3, FrsCurrent::Current3A0),
    ] {
        let sink = plain.with_frs_current(current);
        assert_eq!(sink.0, 0x2601_912c | bits << 23);
        assert_eq!(sink.frs_current(), current);
        assert_eq!(sink.with_frs_current(FrsCurrent::NotSupported), plain);
    }
}

#[test]
fn sink_flags_cannot_come_from_a_later_or_non_fixed_pdo() {
    let default = 0x3601_912c;
    let p = SinkFixed::first(&[default]).unwrap();
    assert!(p.dual_role_power() && p.higher_capability() && p.dual_role_data());
    for first in [0, 0x0002_d0c8, 0x8001_912c, 0xc001_912c] {
        assert_eq!(SinkFixed::first(&[first, default]), None);
    }
}

#[test]
fn port_products_distinguish_legacy_power_from_padding_and_reserved_bits() {
    let parse = |words: &[u32]| Identity::from_ack(vdm(words)).unwrap();
    // Dual role: UFP peripheral + DFP host. A v1.0 UFP needs two words.
    let mut words = [
        0xff00_a041,
        0x5100_0000,
        0,
        0,
        0x0f00_0f8a,
        0x0209_0107,
        0x4700_0fe5,
    ];
    let short = parse(&words[..5]);
    assert_eq!((short.ufp_vdo(), short.dfp_vdo()), (None, None));
    let id = parse(&words);
    assert_eq!(id.objects(), words);
    let ufp = id.ufp_vdo().unwrap();
    assert_eq!(ufp.device_capability(), 0b1100); // invalid USB2 is ignored
    assert_eq!(
        (ufp.usb_lanes(), ufp.vbus_required(), ufp.vconn_required()),
        (None, None, None)
    );
    assert_eq!(
        id.ufp_power(),
        Some(UfpPower {
            usb4_min_w: 4,
            usb4_max_w: 9,
            usb3_min_w: 2,
            usb3_max_w: 7,
        })
    );
    let dfp = id.dfp_vdo().unwrap();
    assert_eq!((dfp.usb_capabilities(), dfp.port_number()), (7, 5));
    assert_eq!(
        (dfp.highest_speed(), dfp.usb_lanes(), dfp.alternate_modes()),
        (None, None, None)
    );

    // v1.1+ UFP followed by non-zero padding: only the UFP is usable.
    words[4] = 0x6e00_098a;
    let id = parse(&words);
    assert_eq!((id.ufp_power(), id.dfp_vdo()), (None, None));
    let ufp = id.ufp_vdo().unwrap();
    assert_eq!((ufp.usb_lanes(), ufp.alternate_modes()), (Some(2), 1));
    assert_eq!(
        (ufp.vbus_required(), ufp.vconn_power()),
        (Some(true), Some(Milliwatts(1_500)))
    );
    words[4] = 0x6100_0fc0; // no modes, no USB3
    let ufp = parse(&words).ufp_vdo().unwrap();
    assert_eq!(
        (ufp.usb_lanes(), ufp.vbus_required(), ufp.vconn_power()),
        (None, None, None)
    );

    words[4] = 0xe100_0000; // unknown UFP layout, valid DFP position
    words[5] = 0;
    let id = parse(&words);
    assert!(id.ufp_vdo().is_none() && id.dfp_vdo().is_some());
    words[0] = 0xff00_8041; // SVDM 1.0 has no DFP product type
    assert!(parse(&words).dfp_vdo().is_none());
    // A DFP-only power brick may advertise no USB capabilities at all.
    let dfp = parse(&[0xff00_a841, 3 << 23, 0, 0, 0x6000_0fe5])
        .dfp_vdo()
        .unwrap();
    assert_eq!((dfp.highest_speed(), dfp.usb_lanes()), (None, None));
}

#[test]
fn only_modern_active_cables_define_technology_and_asymmetric_usb4() {
    // The same VDO 2 bits can indicate an invalid legacy signaling code
    // or advertise asymmetric USB4. Reserved U3 power 7 defaults to 0.
    let parse = |header, vdo1| {
        CableIdentity::from_ack(
            vdm(&[header, 4 << 27, 0, 0, vdo1, 0x4655_7e8b]),
            SpecRevision::Rev3,
        )
        .unwrap()
    };
    let id = parse(0xff00_a841, 0x1268_5890);
    let details = id.details().unwrap();
    assert_eq!(
        (
            details.hardware_version,
            details.firmware_version,
            details.plug_code
        ),
        (1, 2, 2)
    );
    assert_eq!(
        (
            details.latency_code,
            details.termination_code,
            details.vbus_through
        ),
        (2, 3, Some(true))
    );
    let cable = id.active_cable().unwrap();
    assert_eq!(cable.sbu, Sbu::Active);
    assert_eq!(
        (cable.max_operating_temp_c, cable.shutdown_temp_c),
        (70, 85)
    );
    assert_eq!((cable.idle_power_code, cable.u3_via_u3s), (0, true));
    assert_eq!((cable.usb2_hub_hops, cable.usb3_lanes), (Some(2), Some(2)));
    let tech = cable.technology.unwrap();
    assert!(tech.optical && tech.retimer && tech.usb4 && tech.asymmetric_usb4);
    assert_eq!(cable.gen2_or_higher, Some(true));

    let older = parse(0xff00_a041, 0x1248_5990).active_cable().unwrap();
    assert_eq!(older.sbu, Sbu::Unsupported);
    assert_eq!((older.gen2_or_higher, older.technology), (None, None));
    let unknown = parse(0xff00_a841, 0x12e8_5890);
    assert_eq!((unknown.details(), unknown.active_cable()), (None, None));
    assert!(parse(0xff00_a041, 0x1208_5890).active_cable().is_none());
}

#[test]
fn unknown_or_truncated_cable_layouts_cannot_grant_power_or_sop_double_prime() {
    let active = 4 << 27;
    let passive = 3 << 27;
    let vpd = 6 << 27;
    let header = 0xff00_a841; // Discover Identity ACK, SVDM 2.1
    let flags = 0x0002_065a; // EPR, 50 V, 5 A, VBUS through, SOP″, speed 2
    let parse = |words: &[u32]| CableIdentity::from_ack(vdm(words), SpecRevision::Rev3);
    let modern = flags | (3 << 21);
    assert!(parse(&[header, active, 0, 0, modern]).is_none());
    let id = parse(&[header, active, 0, 0, modern, 0]).unwrap();
    assert_eq!(
        id.kind(),
        CableKind::Active {
            second_controller: Some(true)
        }
    );
    assert_eq!(id.max_current(), Some(Milliamps(5_000)));
    assert_eq!(id.max_vbus(), Some(Millivolts(50_000)));
    assert_eq!(id.epr_capable(), Some(true));
    assert_eq!(id.speed_code(), Some(2));
    // Table 6.33: the reserved major versions still denote 2.x on RX.
    for reserved in [0xff00_c841, 0xff00_e841] {
        let id = parse(&[reserved, active, 0, 0, modern, 0]).unwrap();
        assert_eq!(id.identity().version(), SvdmVersion::V2_1);
        assert_eq!(id.identity().objects()[0], reserved);
    }
    let no_wire = parse(&[header, active, 0, 0, modern & !0x10, 0]).unwrap();
    assert_eq!(no_wire.max_current(), None);
    let unknown = parse(&[header, active, 0, 0, flags | (7 << 21), 0]).unwrap();
    assert_eq!(
        unknown.kind(),
        CableKind::Active {
            second_controller: None
        }
    );
    assert_eq!(
        (
            unknown.epr_capable(),
            unknown.max_vbus(),
            unknown.max_current()
        ),
        (None, None, None)
    );
    assert_eq!(unknown.vdo_version(), Some(7));
    assert_eq!(
        unknown.identity().objects(),
        &[header, active, 0, 0, flags | (7 << 21), 0]
    );
    let legacy = parse(&[0xff00_8041, passive, 0, 0, flags]).unwrap();
    assert_eq!(legacy.vdo_version(), None);
    assert_eq!(legacy.max_vbus(), Some(Millivolts(20_000)));
    assert_eq!(legacy.epr_capable(), None); // B17 describes the connector
    let physical = legacy.details().unwrap();
    assert_eq!(physical.receptacle, Some(true));
    assert_eq!(physical.vbus_through, None);
    let passive = parse(&[header, passive, 0, 0, 0x68]).unwrap();
    assert_eq!(passive.kind(), CableKind::Passive);
    assert!(passive.current_assumed());
    assert_eq!(passive.max_current(), Some(Milliamps(3_000)));
    let vpd = parse(&[header, vpd, 0, 0, flags]).unwrap();
    assert_eq!(vpd.kind(), CableKind::Vpd);
    assert!(vpd.epr_capable().is_none());
    let pd2 = |words: &[u32]| CableIdentity::from_ack(vdm(words), SpecRevision::Rev2);
    assert!(pd2(&[header, active, 0, 0, modern, 0]).is_none());
    let pd2 = pd2(&[0xff00_8041, active, 0, 0, flags]).unwrap();
    assert_eq!(
        (pd2.max_vbus(), pd2.epr_capable(), pd2.vdo_version()),
        (None, None, None)
    );
    // PD 2.0 active B17 is reserved, and B10…7 describes lane directions.
    let physical = pd2.details().unwrap();
    assert_eq!(physical.receptacle, None);
    assert_eq!(physical.configurable_directions, Some(0b1100));
    let v10 = parse(&[0xff00_a041, active, 0, 0, flags]).unwrap();
    assert_eq!(v10.details().unwrap().configurable_directions, None);
    assert_eq!(v10.max_current(), Some(Milliamps(5_000)));
    assert_eq!((v10.epr_capable(), v10.vdo_version()), (None, Some(0)));
    assert!(parse(&[0xff00_a041, active, 0, 0, flags | (1 << 21)]).is_none());
    // SVDM 2.0 VDO 1.2 defines B3 but not B6…5 or B17.
    let older = parse(&[0xff00_a041, active, 0, 0, flags | (2 << 21), 0]).unwrap();
    assert_eq!(
        older.kind(),
        CableKind::Active {
            second_controller: Some(true)
        }
    );
    assert_eq!((older.max_current(), older.epr_capable()), (None, None));
    assert!(parse(&[0xff00_b041, active, 0, 0, modern, 0]).is_none()); // invalid minor
}

#[test]
fn svids_require_wire_order_unique_ids_and_a_final_terminator() {
    let ack = 0xff00_a842;
    let page = SvidPage::from_ack(vdm(&[ack, 0x1234_4321, 0xabcd_0000])).unwrap();
    assert!(page.ids().eq([0x1234, 0x4321, 0xabcd]));
    assert!(!page.more());
    for bad in [
        &[ack][..],
        &[ack, 1],
        &[ack, 0x1234_4321],
        &[ack, 0x1234_1234, 0],
        &[ack, 0x1234_0000, 0],
        &[0xff00_a882, 0x1234_0000],
    ] {
        assert!(SvidPage::from_ack(vdm(bad)).is_none());
    }
    assert!(Modes::from_ack(vdm(&[0x1234_a843])).is_none());
}

#[test]
fn legacy_and_invalid_fields_do_not_invent_pdp_or_battery_state() {
    let data = [42, 0, 0, 0, 2, 0x12, 0x11, 0xff];
    let short = Status::from_block(&data[..6]).unwrap();
    assert_eq!(short.power_limited(), Some(9));
    assert_eq!((short.power_state(), short.power_indicator()), (None, None));
    let future = Status::from_block(&data).unwrap();
    assert_eq!(future.as_bytes(), &data[..7]);
    assert_eq!(
        (future.power_state(), future.power_indicator()),
        (Some(1), Some(2))
    );
    let mut block = [0; 25];
    block[10..16].copy_from_slice(&[0xfe, 7, 0xfd, 0xfa, 0xff, 0xff]);
    block[20..].copy_from_slice(&[3, 0xfe, 0xf5, 101, 241]);
    assert!(SourceCapsExtended::from_block(&block[..23]).is_none());
    let caps = SourceCapsExtended::from_block(&block).unwrap();
    assert_eq!((caps.load_step_ma_per_us(), caps.ioc_percent()), (150, 90));
    assert!(caps.lps() && caps.ps2() && !caps.ps1());
    assert!(!caps.low_touch_current() && caps.ground_pin() && !caps.protective_earth());
    assert_eq!(
        caps.peak_currents()[0],
        PeakCurrent {
            overload_percent: 250,
            period_ms: 1260,
            duty_percent: 75,
            droop: true,
        }
    );
    assert_eq!(caps.touch_temp(), 0);
    assert!(caps.internal_battery() && caps.external_unconstrained().is_none());
    assert!(caps.batteries().next().is_none());
    assert_eq!((caps.spr_pdp_w(), caps.epr_pdp_w()), (None, None));
    let mut newer = block.to_vec();
    newer.push(0xff);
    assert_eq!(
        SourceCapsExtended::from_block(&newer).unwrap().as_bytes(),
        block
    );
    block[24] = 0;
    assert_eq!(
        SourceCapsExtended::from_block(&block).unwrap().epr_pdp_w(),
        Some(0)
    );
    assert_eq!(
        SourceCapsExtended::from_block(&block[..24])
            .unwrap()
            .epr_pdp_w(),
        None
    );
    assert_eq!(
        BatteryStatus(0x0000_0600).charge_state(),
        Some(ChargeState::Discharging)
    );
    // BCDB zero is absent, but BSDO zero above is an empty, present battery.
    let battery = BatteryCapabilities::from_block(&[1, 0, 2, 0, 0, 0, 0xff, 0xff, 0xfe]).unwrap();
    assert_eq!(battery.design_capacity, BatteryCapacity::Absent);
    assert_eq!(battery.last_full_capacity, BatteryCapacity::Unknown);
    assert!(!battery.invalid_reference);
    let reserved = Alert(0x80ff_000f);
    assert!(!reserved.wants_status());
    assert_eq!(reserved.changed_batteries().count(), 0);
    for invalid in [0xffff_0600, 0x0001_0e00, 0x0001_0400, 0x0001_0700] {
        assert_eq!(BatteryStatus(invalid).charge_state(), None);
    }
}

#[test]
fn chunked_29_byte_block_reassembles() {
    // Figure 6.1: a 29-byte Data Block splits into 26 + 3 bytes; the second
    // Chunk is padded to two Data Objects.
    let block: [u8; 29] = core::array::from_fn(|i| i as u8);
    let header = sink_header(
        MessageType::Extended(ExtendedType::EprSourceCapabilities),
        0,
    );
    let mut assembler = Assembler::new();

    let mut out = [0; 32];
    let len = encode_chunk(header, 0, &block, &mut out).unwrap();
    assert_eq!(Header::from_bytes([out[0], out[1]]).object_count(), 7);
    let Body::Extended {
        header: ext,
        payload,
    } = Message::parse(&out[..len]).unwrap().body
    else {
        panic!()
    };
    assert_eq!(
        assembler.push(header.type_bits(), ext, payload),
        Ok(ChunkProgress::NeedChunk { next: 1 })
    );

    let len = encode_chunk_request(header, 1, &mut out).unwrap();
    let Body::Extended {
        header: request,
        payload,
    } = Message::parse(&out[..len]).unwrap().body
    else {
        panic!()
    };
    assert!(request.request_chunk() && payload.is_empty() && request.chunk_number() == 1);

    let len = encode_chunk(header, 1, &block, &mut out).unwrap();
    assert_eq!(len, 10);
    assert_eq!(Header::from_bytes([out[0], out[1]]).object_count(), 2);
    let Body::Extended {
        header: ext,
        payload,
    } = Message::parse(&out[..len]).unwrap().body
    else {
        panic!()
    };
    assert_eq!(
        assembler.push(header.type_bits(), ext, payload),
        Ok(ChunkProgress::Complete)
    );
    assert_eq!(assembler.data(), block);

    // A further sequential chunk would start beyond the block. It must not
    // reach slice indexing with a reversed range or mutate the completed data.
    assert_eq!(
        assembler.push(header.type_bits(), ExtendedHeader::chunk(2, 29), &[]),
        Err(ChunkError::Unexpected)
    );
    assert_eq!(assembler.data(), block);
}
