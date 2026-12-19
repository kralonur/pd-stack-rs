//! The near cable plug (SOP′) of an electronically marked cable
//! (§§6.4.12.3, 7.32.2 and 8.6.1.2).

use embassy_time::{Duration, Instant};
use pd_message::SpecRevision;
use pd_message::extended::{Assembler, ChunkProgress};
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::message::{Body, encode_chunk, encode_chunk_request};
use pd_message::vdm::{Command, CommandType, SvdmVersion, VdmHeader};
use pd_message::{Header, Message, MessageType};

use crate::modes::PLUG_SVID;
use crate::payloads::{PATTERN, plug_reply};
use crate::wire::Frame;

/// What the plug says about its cable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Marker {
    pub revision: SpecRevision,
    pub ma: u32,
    pub epr: bool,
    /// With a re-timer, so that the plug takes Enter_USB (§6.4.7).
    pub active: bool,
}

impl Marker {
    pub const PASSIVE_3A: Self = Self::passive(3_000, false);
    pub const PASSIVE_5A: Self = Self::passive(5_000, false);
    pub const EPR_5A: Self = Self::passive(5_000, true);
    pub const ACTIVE_5A: Self = Self {
        active: true,
        ..Self::EPR_5A
    };
    pub const PD2_5A: Self = Self {
        revision: SpecRevision::Rev2,
        ..Self::PASSIVE_5A
    };

    const fn passive(ma: u32, epr: bool) -> Self {
        Self {
            revision: SpecRevision::Rev3,
            ma,
            epr,
            active: false,
        }
    }

    /// Discover Identity ACK: ID Header, Cert Stat, Product and Passive Cable
    /// VDO (Tables 6.34, 6.38, 6.39 and 6.45; PD 2.0 Table 6-28).
    fn identity(self, version: SvdmVersion) -> Vec<u32> {
        let ack =
            VdmHeader::structured(0xff00, version, CommandType::Ack, Command::DiscoverIdentity);
        let legacy = self.revision == SpecRevision::Rev2;
        if self.active {
            // Active Cable (100b), two VDOs (Tables 6.47 and 6.48): 5 A, 50 V,
            // EPR Capable, no SOP″.
            let id_header = 0b100 << 27 | 1 << 26 | 0b11 << 21 | 0xffff;
            return vec![ack.0, id_header, 0, 0x0001_0100, 0x006a_3e50, 0];
        }
        // Passive Cable (011b in B29…27) with Alternate Modes, VID FFFFh, connector: Type-C plug.
        let id_header = 0b011 << 27 | 1 << 26 | if legacy { 0 } else { 0b11 << 21 } | 0xffff;
        // HW 1, FW 1, Type-C to Type-C, about 1 m, USB 2.0 only.
        let mut cable = 1 << 28 | 1 << 24 | 0b10 << 18 | 0b0001 << 13;
        cable |= if self.ma > 3_000 { 0b10 } else { 0b01 } << 5;
        if legacy {
            cable |= 1 << 4; // VBUS through cable
        } else if self.epr {
            cable |= 1 << 17 | 0b11 << 9; // EPR Capable, 50 V
        }
        vec![ack.0, id_header, 0, 0x0001_0100, cable]
    }

    /// The lower one of both sides (§6.1.3.2, step 2).
    fn common_revision(self, request: &Message) -> SpecRevision {
        match request.header.revision() {
            Some(SpecRevision::Rev3) => self.revision,
            _ => SpecRevision::Rev2,
        }
    }

    /// Message type and objects of the reply. `None`: the message is ignored.
    fn reply(
        self,
        request: &Message,
        in_mode: &mut bool,
        usb: &mut Option<u32>,
    ) -> Option<(MessageType, Vec<u32>)> {
        match request.message_type() {
            MessageType::Control(C::SoftReset) => Some((MessageType::Control(C::Accept), vec![])),
            MessageType::Data(D::VendorDefined) => {
                let vdm = VdmHeader(request.objects()[0]);
                if !vdm.is_structured() {
                    // The vendor's answer to a vendor message.
                    let known = *in_mode && vdm.svid() == PLUG_SVID;
                    let kind = MessageType::Data(D::VendorDefined);
                    return known.then(|| (kind, request.objects().to_vec()));
                }
                if vdm.command_type() != CommandType::Req {
                    return None;
                }
                let version = match self.revision {
                    SpecRevision::Rev2 => SvdmVersion::V1_0,
                    SpecRevision::Rev3 => vdm.version(),
                };
                let ack = vdm.answer(version, CommandType::Ack).0;
                let ours = vdm.svid() == PLUG_SVID;
                let words = match vdm.command() {
                    _ if vdm.is_discover_identity() => self.identity(version),
                    Command::DiscoverSvids => vec![ack, u32::from(PLUG_SVID) << 16],
                    Command::DiscoverModes if ours => vec![ack, 1],
                    Command::EnterMode if ours && vdm.object_position() == 1 => {
                        *in_mode = true;
                        vec![ack]
                    }
                    Command::ExitMode if ours && *in_mode => {
                        *in_mode = false;
                        vec![ack]
                    }
                    Command::SvidSpecific(_) if ours && *in_mode => vec![ack],
                    _ => vec![vdm.nak(version).0],
                };
                Some((MessageType::Data(D::VendorDefined), words))
            }
            MessageType::Data(D::EnterUsb) if self.active => {
                *usb = Some(request.objects()[0]);
                Some((MessageType::Control(C::Accept), vec![]))
            }
            _ if self.revision == SpecRevision::Rev3 => {
                Some((MessageType::Control(C::NotSupported), vec![]))
            }
            _ => None,
        }
    }
}

/// A plug acknowledges when powered, answers once and never retries.
pub struct Plug {
    marker: Option<Marker>,
    powered: Option<Instant>,
    next_id: u8,
    /// Earliest start and bytes of the frame it wants to send.
    pub reply: Option<(Instant, Frame)>,
    pub in_mode: bool,
    /// The last Enter_USB Data Object.
    pub usb: Option<u32>,
    /// The payload that arrives, and what it has sent back.
    block: Assembler,
    answer: Option<X>,
}

impl Plug {
    pub fn new(marker: Option<Marker>) -> Self {
        Self {
            marker,
            powered: None,
            next_id: 0,
            reply: None,
            in_mode: false,
            usb: None,
            block: Assembler::new(),
            answer: None,
        }
    }

    /// VCONN came or went. A handoff between two sources is no interruption.
    pub fn power(&mut self, since: Option<Instant>) {
        if since.is_none() || self.powered.is_none() {
            self.powered = since;
            self.next_id = 0;
            self.reply = None;
            self.in_mode = false;
            self.usb = None;
        }
    }

    /// Hard Reset or Cable Reset: like a power cycle (§§7.1.3.1, 7.1.4).
    pub fn reset(&mut self, now: Instant) {
        if self.powered.is_some() {
            self.powered = None;
            self.power(Some(now));
        }
    }

    /// There is a plug, and VCONN has been on for most of tVCONNStable (50 ms).
    pub fn ready(&self, now: Instant) -> bool {
        self.marker.is_some()
            && self
                .powered
                .is_some_and(|since| now >= since + Duration::from_millis(45))
    }

    /// An active cable supports all payloads and returns what it has got, some
    /// of it slowly.
    fn payload(&mut self, kind: X, answer: X, request: &Message) -> Option<(Duration, Vec<u8>)> {
        let Body::Extended { header, payload } = request.body else {
            return None;
        };
        let head = |id: u8, kind: X| {
            Header(1 << 15 | u16::from(id) << 9 | 1 << 8 | 0b10 << 6 | u16::from(kind.bits()))
        };
        let quick = Duration::from_micros(200);
        let mut buf = [0; 32];
        let (delay, len) = if header.request_chunk() {
            let number = header.chunk_number();
            let data = self.block.data();
            // Only for what it is sending.
            if self.answer != Some(kind) || usize::from(number) * 26 >= data.len() {
                return None;
            }
            let len = encode_chunk(head(self.next_id, kind), number, data, &mut buf);
            (quick, len)
        } else {
            self.answer = None;
            match self.block.push(kind.bits(), header, payload).ok()? {
                ChunkProgress::NeedChunk { next } => {
                    let len = encode_chunk_request(head(self.next_id, kind), next, &mut buf);
                    (quick, len)
                }
                ChunkProgress::Complete => {
                    let data = self.block.data();
                    assert_eq!(data, &PATTERN[..data.len()], "{kind:?}");
                    self.answer = Some(answer);
                    let len = encode_chunk(head(self.next_id, answer), 0, data, &mut buf);
                    let delay = [0, 12, 70][data.len() % 3];
                    (quick + Duration::from_millis(delay), len)
                }
            }
        };
        self.next_id = (self.next_id + 1) % 8;
        Some((delay, buf[..len.expect("fits")].to_vec()))
    }

    /// A new message, already acknowledged.
    pub fn hear(&mut self, frame: &[u8], now: Instant) {
        self.reply = None;
        let (Some(marker), Ok(request)) = (self.marker, Message::parse(frame)) else {
            return;
        };
        if request.message_type() == MessageType::Control(C::SoftReset) {
            self.next_id = 0;
        }
        if let MessageType::Extended(kind) = request.message_type()
            && marker.active
            && let Some(answer) = plug_reply(kind).or(self.answer.filter(|a| *a == kind))
        {
            self.reply = self
                .payload(kind, answer, &request)
                .map(|(delay, frame)| (now + delay, frame.into()));
            return;
        }
        self.answer = None;
        let reply = marker.reply(&request, &mut self.in_mode, &mut self.usb);
        let Some((kind, objects)) = reply else {
            return;
        };
        // B8 is the Cable Plug bit here and B5 is reserved (Table 6.2).
        let (extended, bits) = match kind {
            MessageType::Control(c) => (0, c.bits()),
            MessageType::Data(d) => (0, d.bits()),
            MessageType::Extended(x) => (1 << 15, x.bits()),
        };
        let header = Header(
            extended
                | (objects.len() as u16) << 12
                | u16::from(self.next_id) << 9
                | 1 << 8
                | u16::from(marker.common_revision(&request).bits()) << 6
                | u16::from(bits),
        );
        self.next_id = (self.next_id + 1) % 8;
        let mut bytes = header.to_bytes().to_vec();
        bytes.extend(objects.iter().flat_map(|word| word.to_le_bytes()));
        self.reply = Some((now + Duration::from_micros(200), bytes.into()));
    }
}
