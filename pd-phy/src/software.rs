//! Helpers for controllers without hardware GoodCRC or retries. Use these
//! inside the driver, not in the cancellable part of `Phy::receive`. The
//! controller still owns CRC, precise EOP timing and incoming frame storage.

use pd_message::header::ControlType;
use pd_message::{Body, Header, MAX_EXTENDED_MSG_LEGACY_LEN, Message, MessageType, SpecRevision};

use crate::{Instant, Roles, Sop, TxError, TxMode};

const GOOD_CRC: MessageType = MessageType::Control(ControlType::GoodCrc);

/// Build this port's acknowledgment for a CRC-checked frame addressed to it.
/// Send on the same SOP* within tTransmit (195 µs, Table 7.10), even for
/// duplicates. Never acknowledge another GoodCRC. Only enable cable reception
/// while sourcing VCONN; there the port sets B8 and B5 to zero, whatever its
/// roles.
pub fn good_crc(roles: Roles, sop: Sop, received: Header) -> Option<Header> {
    if received.message_type() == GOOD_CRC || (sop != Sop::Sop && !received.cable_plug()) {
        return None;
    }
    let roles = match sop {
        Sop::Sop => roles,
        Sop::SopPrime | Sop::SopDoublePrime => Roles::SINK, // both bits zero
    };
    // Revision 2.0 is permitted for either revision (§6.1.3).
    Some(Header::new(
        GOOD_CRC,
        received.message_id(),
        roles.power,
        roles.data,
        SpecRevision::Rev2,
    ))
}

/// Implement [`crate::Phy::transmit`] using a single-attempt controller operation.
///
/// `once` submits one frame, returning the SOP*, header and EOP timestamp of
/// a CRC-checked GoodCRC within tReceive (nominal 1 ms from transmit EOP),
/// or [`TxError::NoGoodCrc`] on expiry. An incoming SOP message that displaces
/// a pending transmission must be acknowledged, retained for receive, and
/// reported as [`TxError::Discarded`]. Incoming SOP′/SOP″ traffic must not
/// displace a pending transmission (Table 7.3).
/// Do not enable hardware retries as well. Keep the driver responsive enough
/// to start a retry within tRetry (75 µs in PD 2.0, 195 µs in PD 3.x).
///
/// Retries reuse the original bytes and MessageID. Only the first attempt
/// can defer an AMS start. GoodCRC revision bits have no meaning (§6.1.3).
pub async fn transmit<E>(
    sop: Sop,
    frame: &[u8],
    mut mode: TxMode,
    mut once: impl AsyncFnMut(Sop, &[u8], TxMode) -> Result<(Sop, Header, Instant), TxError<E>>,
) -> Result<Instant, TxError<E>> {
    let message = Message::parse(frame).map_err(|_| TxError::InvalidFrame)?;
    if message.message_type() == GOOD_CRC {
        return Err(TxError::InvalidFrame);
    }
    // nRetryCount excludes the initial attempt (PD 2.0 Table 6-34;
    // PD 3.3 §7.32.2 and Table 7.12). Large unchunked messages never retry.
    let retries = match (message.header.revision(), message.body) {
        (None, _) => return Err(TxError::InvalidFrame),
        (_, Body::Extended { header, .. })
            if !header.chunked() && header.data_size() > MAX_EXTENDED_MSG_LEGACY_LEN =>
        {
            0
        }
        (Some(SpecRevision::Rev2), _) => 3,
        (Some(SpecRevision::Rev3), _) => 2,
    };
    for _ in 0..=retries {
        match once(sop, frame, mode).await {
            Ok((target, ack, at))
                if target == sop
                    && ack.message_type() == GOOD_CRC
                    && ack.message_id() == message.header.message_id() =>
            {
                return Ok(at);
            }
            Ok(_) | Err(TxError::NoGoodCrc) => {}
            // A submitted packet cannot become an unsent deferral on retry.
            Err(TxError::Deferred) if mode == TxMode::Normal => return Err(TxError::NoGoodCrc),
            Err(e) => return Err(e),
        }
        mode = TxMode::Normal;
    }
    Err(TxError::NoGoodCrc)
}
