//! Passive SOP excerpt. The capture started after the original negotiation.
//! Use a synthetic contract to align both MessageID counters. No GoodCRC
//! timestamps were recorded; only inter-frame millisecond deltas are replayed.
//! Source: PD000301.CSV, zero-based frames 0–4 and 47–71, grouped by header and
//! following data words, all little-endian. SHA-256 of the original CSV:
//! 7ef222c6a9ddf8472f0c21c907920dc52b78a4333ffc8923e481a0f1b7b18a4c.

use super::*;

#[test]
fn captured_vconn_swap_and_battery_status_with_nonzero_query_padding() {
    // The capture shows a present battery at reference 0 with unknown SoC.
    // Its identity and design capacity are not in this trace.
    let port = Port {
        fixed: BatterySnapshot::present(
            ManufacturerInfo::new(u16::MAX, 0, b"").unwrap(),
            None,
            None,
            None,
        ),
        ..Port::default()
    };
    let config = Config {
        spr: &[
            SinkPdo::Fixed(SinkFixed::new(Mv(5_000), Ma(2_000))),
            SinkPdo::Pps(Pps::new(Mv(5_000), Mv(11_000), Ma(2_000))),
        ],
        epr: &[],
        extended: SinkCapsExtended {
            battery_info: 1,
            spr_pdp_w: [1, 10, 22],
            ..Default::default()
        },
        no_usb_suspend: true,
    };
    replay_on(port, config, |port, poll| {
        // Synthetic setup through sink ID 4, source ID 6.
        port.feed(&[PPS_CAPS, ACCEPT, PS_RDY]);
        poll();
        port.take_tx();
        port.events.take();
        for id in 3..=6 {
            port.command.set(Some(Command::GetPpsStatus));
            poll();
            port.take_tx();
            port.feed(&[&[0xac, 0xa1 | (id << 1), 4, 0x80, 0xc2, 1, 40, 0, 0, 0]]);
            poll();
            assert!(matches!(port.events.take()[..], [Event::PpsStatus(_)]));
        }
        // Recorded VCONN_Swap, Accept and PS_RDY at 109, 116 and 120 ms.
        port.send(poll, Command::SwapVconn, &[0x8b, 0x0a]);
        advance(116 - 109);
        port.rx_delay_ms.set(120 - 116);
        port.feed(&[&[0xa3, 0x0f]]);
        poll();
        assert_eq!(port.take_tx(), [[0x86, 0x0c]]);
        assert_eq!(port.events.take(), [Event::VconnSource(true)]);

        // 360 ms: last byte is padding, not part of the battery reference.
        advance(360 - 120);
        port.rx_delay_ms.set(364 - 360);
        port.feed(&[&[0xa4, 0x91, 1, 0x80, 0, 1]]);
        poll();
        assert_eq!(port.take_tx(), [[0x85, 0x1e, 0, 2, 0xff, 0xff]]);
        assert!(port.events.take().is_empty());
    });
}

#[test]
fn captured_pps_ramp_and_telemetry_across_message_id_wrap() {
    // Synthetic: a 33 W sink with the captured USB and suspend flags.
    let config = Config {
        spr: &[
            SinkPdo::Fixed(
                SinkFixed::new(Mv(5_000), Ma(3_000)).with_usb_communications_capable(true),
            ),
            SinkPdo::Pps(Pps::new(Mv(5_000), Mv(11_000), Ma(3_000))),
        ],
        epr: &[],
        extended: SinkCapsExtended {
            spr_pdp_w: [1, 15, 33],
            ..Default::default()
        },
        no_usb_suspend: true,
    };

    // Each row: requested mV/mA, then (elapsed ms, wire bytes) for Request,
    // Accept, PS_RDY, Get_PPS_Status and PPS_Status. Both IDs wrap in this run.
    let trace = [
        (
            (8080, 1700),
            (7644, [0x82, 0x12, 0x22, 0x28, 0x03, 0x63]),
            (7654, [0xa3, 0x05]),
            (7674, [0xa6, 0x07]),
            (8079, [0x94, 0x04]),
            (
                8086,
                [0xac, 0xa9, 0x04, 0x80, 0x92, 0x01, 0x0f, 0x00, 0x00, 0x00],
            ),
        ),
        (
            (8080, 2200),
            (8263, [0x82, 0x16, 0x2c, 0x28, 0x03, 0x63]),
            (8272, [0xa3, 0x0b]),
            (8293, [0xa6, 0x0d]),
            (8699, [0x94, 0x08]),
            (
                8708,
                [0xac, 0xaf, 0x04, 0x80, 0x92, 0x01, 0x10, 0x00, 0x00, 0x00],
            ),
        ),
        (
            (8080, 2700),
            (8885, [0x82, 0x1a, 0x36, 0x28, 0x03, 0x63]),
            (8895, [0xa3, 0x01]),
            (8914, [0xa6, 0x03]),
            (9320, [0x94, 0x0c]),
            (
                9328,
                [0xac, 0xa5, 0x04, 0x80, 0x92, 0x01, 0x0c, 0x00, 0x00, 0x00],
            ),
        ),
        (
            (8080, 3000),
            (9505, [0x82, 0x1e, 0x3c, 0x28, 0x03, 0x63]),
            (9515, [0xa3, 0x07]),
            (9534, [0xa6, 0x09]),
            (9940, [0x94, 0x00]),
            (
                9948,
                [0xac, 0xab, 0x04, 0x80, 0x92, 0x01, 0x0d, 0x00, 0x00, 0x00],
            ),
        ),
        (
            (8160, 3000),
            (10125, [0x82, 0x12, 0x3c, 0x30, 0x03, 0x63]),
            (10135, [0xa3, 0x0d]),
            (10157, [0xa6, 0x0f]),
            (10561, [0x94, 0x04]),
            (
                10568,
                [0xac, 0xa1, 0x04, 0x80, 0x96, 0x01, 0x0f, 0x00, 0x00, 0x00],
            ),
        ),
    ];

    replay_with(config, |port, poll| {
        // The recorded RDO identifies position 6, not the original APDO.
        let mut caps = vec![0xa1, 0x6f]; // six objects, ID 7
        for mv in [5_000, 9_000, 12_000, 15_000, 20_000] {
            caps.extend(SourceFixed::new(Mv(mv), Ma(3_000)).0.to_le_bytes());
        }
        caps.extend(Pps::new(Mv(3_300), Mv(11_000), Ma(3_000)).0.to_le_bytes());
        port.feed(&[&caps, &[0xa3, 1], &[0xa6, 3]]);
        poll();
        assert_eq!(port.take_tx(), [[0x82, 0x10, 0x28, 0x84, 0x03, 0x63]]);
        let [_, Event::Contract(initial)] = port.events.take()[..] else {
            panic!("missing synthetic contract")
        };
        let pos = initial.rdo().position().unwrap();
        let source = port.source.get().unwrap();

        let (_, (mut last, _), ..) = trace[0];
        let mut at = |elapsed: u64| {
            advance(elapsed - last);
            last = elapsed;
        };
        for ((mv, ma), (t, tx), (a, accept), (r, ready), (q, query), (s, status)) in trace {
            let request = source
                .request(pos, Demand::Pps(Mv(mv), Ma(ma)), false)
                .unwrap();
            at(t);
            port.send(poll, Command::Request(request), &tx);
            assert!(port.events.take().is_empty());
            at(a);
            port.feed(&[&accept]);
            poll();
            assert_eq!(
                port.events.take(),
                [Event::Transition {
                    request,
                    standby: None
                }]
            );
            at(r);
            port.feed(&[&ready]);
            poll();
            assert_eq!(port.events.take(), [Event::Contract(request)]);

            at(q);
            port.send(poll, Command::GetPpsStatus, &query);
            at(s);
            port.feed(&[&status]);
            poll();
            let [Event::PpsStatus(measured)] = port.events.take()[..] else {
                panic!("missing PPS_Status at {s} ms")
            };
            // Measurement is not the programmed setpoint. Exclude headers and padding.
            assert_eq!(measured.0, status[4..8]);
            assert!(port.take_tx().is_empty());
        }
    });
}
