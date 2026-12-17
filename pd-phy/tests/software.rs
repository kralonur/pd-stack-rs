//! A false acknowledgment can advance a negotiation for the wrong endpoint.
use std::task::{Context, Poll, Waker};

use pd_message::Header;
use pd_phy::software::{good_crc, transmit};
use pd_phy::{Instant, Roles, Sop, TxError, TxMode};

// The mock single-attempt controller never suspends.
fn run<T>(exchange: impl Future<Output = T>) -> T {
    let Poll::Ready(result) = std::pin::pin!(exchange)
        .as_mut()
        .poll(&mut Context::from_waker(Waker::noop()))
    else {
        panic!("controller unexpectedly suspended");
    };
    result
}

#[test]
fn acknowledge_duplicates_on_their_own_link_but_never_an_ack() {
    for (sop, frame) in [
        (Sop::Sop, [0x61, 0x1f]), // Legacy Source_Capabilities, ID 7
        (Sop::SopPrime, [0x83, 0x0f]),
        (Sop::SopDoublePrime, [0x83, 0x0f]),
    ] {
        let header = Header::from_bytes(frame);
        for (roles, on_sop) in [
            (Roles::SINK, [0x41, 0x0e]),
            (Roles::SOURCE, [0x61, 0x0f]), // DFP is B5, Source is B8
        ] {
            let ack = good_crc(roles, sop, header).unwrap();
            // A cable plug sees no port roles: both bits stay zero.
            let expected = if sop == Sop::Sop {
                on_sop
            } else {
                [0x41, 0x0e]
            };
            assert_eq!(ack.to_bytes(), expected);
            assert_eq!(good_crc(roles, sop, header), Some(ack));
            assert_eq!(good_crc(roles, sop, Header::from_bytes([0xa1, 0x0f])), None);
        }
    }
    let not_a_plug = Header::from_bytes([0x83, 0]);
    assert_eq!(good_crc(Roles::SOURCE, Sop::SopPrime, not_a_plug), None);
}

#[test]
fn retries_match_endpoint_and_id_not_revision() {
    let frame = [0x98, 0x06]; // Get_Revision, ID 3.
    let mut count = 0;
    let at = Instant::from_ticks(17);
    let result = run(transmit(
        Sop::SopPrime,
        &frame,
        TxMode::StartAms,
        async |sop, bytes, mode| {
            assert_eq!(sop, Sop::SopPrime);
            assert_eq!(bytes, frame);
            assert_eq!(
                mode,
                if count == 0 {
                    TxMode::StartAms
                } else {
                    TxMode::Normal
                }
            );
            count += 1;
            let (from, ack) = match count {
                1 => (Sop::SopDoublePrime, [0x81, 7]), // right ID, wrong plug
                2 => (Sop::SopPrime, [0x81, 5]),       // wrong ID
                _ => (Sop::SopPrime, [0xc1, 7]),       // reserved revision; must ignore
            };
            Ok::<_, TxError<()>>((from, Header::from_bytes(ack), at))
        },
    ));
    assert_eq!(result, Ok(at));
    assert_eq!(count, 3);
}

#[test]
fn retries_are_bounded_and_never_replay_a_displaced_or_unsent_packet() {
    let mut large = [0; 31];
    large[..4].copy_from_slice(&[0x82, 0x80, 27, 0]); // unchunked, 27 bytes
    for (frame, expected) in [
        (&[0x47, 0][..], 4), // PD 2.0
        (&[0x87, 0], 3),     // PD 3.x
        (&large, 1),
    ] {
        let mut count = 0;
        let result = run(transmit(
            Sop::Sop,
            frame,
            TxMode::Normal,
            async |_, _, _| {
                count += 1;
                Err(TxError::<()>::NoGoodCrc)
            },
        ));
        assert_eq!(result, Err(TxError::NoGoodCrc));
        assert_eq!(count, expected);
    }

    for error in [
        TxError::Deferred,
        TxError::Discarded,
        TxError::HardReset,
        TxError::Phy(()),
    ] {
        let mut count = 0;
        let result = run(transmit(
            Sop::Sop,
            &[0x98, 0],
            TxMode::StartAms,
            async |_, _, _| {
                count += 1;
                Err(error)
            },
        ));
        assert_eq!(result, Err(error));
        assert_eq!(count, 1);
    }
}
