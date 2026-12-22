//! Data blocks that PD only carries: USB Type-C Authentication (§§7.27,
//! 9.2.18), USB PD Firmware Update (§§7.28, 9.2.19) and extended vendor
//! messages (§6.5.20). Other specifications define their content.

use embassy_time::Instant;
use pd_message::extended::chunk_count;
use pd_message::header::{ControlType as C, ExtendedType as X};
use pd_message::{MAX_EXTENDED_MSG_LEN, SpecRevision};
use pd_phy::Phy;
use pd_phy::TxMode::{self, Normal};

use crate::exchange::{Block, Exchange, Host, Notice};
use crate::link::{CableTx, Fault, Frame, Packet, Receive};
use crate::respond::Response;
use crate::{CablePlug, ModeTarget, timers};

/// What a payload is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadKind {
    SecurityRequest,
    SecurityResponse,
    FirmwareUpdateRequest,
    FirmwareUpdateResponse,
    /// Vendor_Defined_Extended. The first two bytes are the SVID, low byte
    /// first (Table 6.73).
    Vendor,
}

impl PayloadKind {
    pub(crate) fn from_type(kind: X) -> Option<Self> {
        Some(match kind {
            X::SecurityRequest => Self::SecurityRequest,
            X::SecurityResponse => Self::SecurityResponse,
            X::FirmwareUpdateRequest => Self::FirmwareUpdateRequest,
            X::FirmwareUpdateResponse => Self::FirmwareUpdateResponse,
            X::VendorDefinedExtended => Self::Vendor,
            _ => return None,
        })
    }

    fn message_type(self) -> X {
        match self {
            Self::SecurityRequest => X::SecurityRequest,
            Self::SecurityResponse => X::SecurityResponse,
            Self::FirmwareUpdateRequest => X::FirmwareUpdateRequest,
            Self::FirmwareUpdateResponse => X::FirmwareUpdateResponse,
            Self::Vendor => X::VendorDefinedExtended,
        }
    }

    /// How the other side answers this one.
    fn reply(self) -> Option<Self> {
        match self {
            Self::SecurityRequest => Some(Self::SecurityResponse),
            Self::FirmwareUpdateRequest => Some(Self::FirmwareUpdateResponse),
            Self::Vendor => Some(Self::Vendor),
            Self::SecurityResponse | Self::FirmwareUpdateResponse => None,
        }
    }
}

/// What to do with a payload that has arrived.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadAnswer {
    /// Nothing to send now. An answer that takes time can follow as a command.
    Received,
    /// Send the response of the same kind at once: the engine reads it from the
    /// policy's `payload`.
    Reply,
    /// The port does not know this kind, or this vendor.
    NotSupported,
}

impl<P: Phy, H: Host> Exchange<'_, '_, P, H> {
    pub fn can_send_payload(&self, target: ModeTarget, kind: PayloadKind) -> bool {
        let block = self.host.payload(target, kind);
        (1..=MAX_EXTENDED_MSG_LEN).contains(&block.len())
            && (kind != PayloadKind::Vendor || matches!(block, [a, b, ..] if a | b != 0))
            && self.link.revision() == SpecRevision::Rev3
            && match target {
                ModeTarget::Partner => true,
                // A plug never asks, and the far one has no part in
                // authentication (Table 7.5).
                ModeTarget::Cable(plug) => {
                    self.reachable(target)
                        && self.link.trusts_plug()
                        && kind.reply().is_some()
                        && (kind != PayloadKind::SecurityRequest || plug == CablePlug::Near)
                        && (self.link.cable.as_ref())
                            .is_some_and(|c| c.revision == Some(SpecRevision::Rev3))
                }
            }
    }

    /// Send a payload that passed [`Self::can_send_payload`]. That is all: the
    /// answer arrives in Ready (Figures 9.53 and 9.56). A plug has to be in step.
    /// False if the other side did not take it to the end.
    pub async fn send_payload(
        &mut self,
        target: ModeTarget,
        kind: PayloadKind,
        mode: TxMode,
    ) -> Result<bool, Fault<P::Error>> {
        let sent = match target {
            ModeTarget::Partner => {
                let block = Block::Payload(kind);
                self.send_block(kind.message_type(), block, mode).await
            }
            ModeTarget::Cable(plug) => self.send_to_plug(plug, kind, mode).await,
        };
        match &sent {
            Ok(true) => self.host.notify(Notice::PayloadSent(target, kind)),
            // The engine deals with a command that it could not even start.
            Err(fault) if fault.unsent() => {}
            Ok(false) | Err(_) => self.host.notify(Notice::PayloadFailed(target, kind)),
        }
        sent
    }

    /// False if the plug shows no interest in the second chunk.
    async fn send_to_plug(
        &mut self,
        plug: CablePlug,
        kind: PayloadKind,
        mode: TxMode,
    ) -> Result<bool, Fault<P::Error>> {
        let target = ModeTarget::Cable(plug);
        let message = kind.message_type();
        let mut number = 0;
        loop {
            if number != 0 {
                let until = self.link.last_cable + timers::CHUNK;
                match self.response_frame(until, Receive::Cable(plug, 0)).await {
                    Ok(Frame::CableChunkRequest(k, n)) if (k, n) == (message, number) => {}
                    Ok(Frame::Cable(_, Packet::Control(C::NotSupported))) if number == 1 => {
                        self.host.notify(Notice::NotSupported);
                        return Ok(false);
                    }
                    Err(Fault::Timeout) if number == 1 => return Ok(false),
                    Err(Fault::Timeout) => return Err(Fault::CableProtocol),
                    Err(e) => return Err(e),
                    Ok(frame) if frame.from_plug() => return Err(Fault::CableProtocol),
                    Ok(frame) => return Err(Fault::Intervening(self.link.keep(frame))),
                }
            }
            let data = self.host.payload(target, kind);
            let last = usize::from(number) + 1 >= chunk_count(data.len());
            let chunk = CableTx::Chunk(message, number, data);
            let mode = if number == 0 { mode } else { Normal };
            self.link.send_cable(plug, chunk, mode).await?;
            if last {
                break;
            }
            number += 1;
        }
        self.link.await_answer(plug);
        Ok(true)
    }

    /// The partner's payload is complete.
    pub(crate) async fn incoming_payload(
        &mut self,
        kind: PayloadKind,
    ) -> Result<Response, Fault<P::Error>> {
        let partner = ModeTarget::Partner;
        let answer = (self.host).payload_received(partner, kind, self.link.block());
        match (answer, kind.reply()) {
            (PayloadAnswer::NotSupported, _) => Ok(Response::Unsupported),
            (PayloadAnswer::Reply, Some(reply)) if self.link.too_late() => {
                self.host.notify(Notice::PayloadFailed(partner, reply));
                Ok(Response::None)
            }
            (PayloadAnswer::Reply, Some(reply)) if self.can_send_payload(partner, reply) => {
                let sent = self.send_payload(partner, reply, Normal).await;
                // Nobody repeats a reply.
                if matches!(&sent, Err(fault) if fault.unsent()) {
                    self.host.notify(Notice::PayloadFailed(partner, reply));
                }
                sent.map(|_| Response::None)
            }
            // A promise without data.
            (PayloadAnswer::Reply, Some(_)) => Ok(Response::Unsupported),
            (PayloadAnswer::Reply, None) | (PayloadAnswer::Received, _) => Ok(Response::None),
        }
    }

    /// The same for one that cannot be answered any more.
    pub(crate) fn crossed_payload(&mut self, kind: PayloadKind, block: &[u8]) {
        let partner = ModeTarget::Partner;
        let answer = self.host.payload_received(partner, kind, block);
        if answer == PayloadAnswer::Reply
            && let Some(reply) = kind.reply()
        {
            self.host.notify(Notice::PayloadFailed(partner, reply));
        }
    }

    /// Something from the plug that still owes an answer, see
    /// [`Link::idle_frame`](crate::Link::idle_frame). If it makes no sense, the
    /// plug is reset before the next exchange with it. False after Not_Supported.
    pub async fn incoming_from_plug(&mut self, frame: Frame) -> Result<bool, Fault<P::Error>> {
        let Some(plug) = self.link.answered() else {
            return Ok(true);
        };
        match self.plug_answer(plug, frame).await {
            Err(Fault::CableProtocol) => {
                self.link.distrust(plug);
                Ok(true)
            }
            result => result,
        }
    }

    async fn plug_answer(
        &mut self,
        plug: CablePlug,
        mut frame: Frame,
    ) -> Result<bool, Fault<P::Error>> {
        while let Frame::CableMore(kind, next) = frame {
            if PayloadKind::from_type(kind).is_none() {
                return Err(Fault::CableProtocol);
            }
            let request = CableTx::ChunkRequest(kind, next);
            match self.link.send_cable(plug, request, Normal).await {
                // The partner was faster. The next `receive` returns its message.
                Err(Fault::Discarded) => {
                    let until = Instant::now() + timers::EARLY_ANSWER;
                    return match self.wait_frame(until, Receive::Sop).await {
                        Err(Fault::Timeout) => Ok(true),
                        frame => Err(Fault::Intervening(self.link.keep(frame?))),
                    };
                }
                sent => sent?,
            }
            let until = self.link.last_cable + timers::CHUNK;
            let expected = Receive::Cable(plug, next);
            frame = match self.response_frame(until, expected).await {
                Err(Fault::Timeout) => return Err(Fault::CableProtocol),
                frame => frame?,
            };
        }
        match frame {
            Frame::Cable(_, Packet::Control(C::NotSupported)) => {
                self.host.notify(Notice::NotSupported);
                Ok(false)
            }
            Frame::Cable(_, Packet::Extended(kind)) => {
                let kind = PayloadKind::from_type(kind).ok_or(Fault::CableProtocol)?;
                let target = ModeTarget::Cable(plug);
                // Nobody answers a plug.
                self.host.payload_received(target, kind, self.link.block());
                Ok(true)
            }
            frame if frame.from_plug() => Err(Fault::CableProtocol),
            frame => Err(Fault::Intervening(self.link.keep(frame))),
        }
    }
}
