//! Frame parsing and encoding (sections 6.2 to 6.5).
//!
//! Frames are the bytes between SOP* and CRC: Message Header, then either
//! Data Objects or an Extended Message Header with its data, all
//! least-significant byte first (section 6.2).

use crate::extended::{
    EXTENDED_HEADER_LEN, ExtendedHeader, MAX_CHUNK_NUMBER, chunk_count, chunk_range,
};
use crate::header::{Header, MessageType};
use crate::{
    HEADER_LEN, MAX_DATA_OBJECTS, MAX_EXTENDED_MSG_LEGACY_LEN, MAX_EXTENDED_MSG_LEN, OBJECT_LEN,
};

/// Reasons a received frame cannot be a valid Message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum ParseError {
    /// Frame shorter than its headers.
    #[error("frame too short")]
    TooShort,
    /// Frame length disagrees with Number of Data Objects (Table 6.3).
    #[error("frame length does not match the header")]
    LengthMismatch,
    /// Reserved Chunk Number; the receiver ignores the entire message (Table 6.57).
    #[error("reserved chunk number")]
    ReservedChunk,
    /// Chunk fields on an unchunked message or a data chunk past the block.
    #[error("inconsistent chunk fields")]
    InvalidChunk,
    /// Data Size exceeds MaxExtendedMsgLen or disagrees with the frame (Table 6.57).
    #[error("invalid extended data size")]
    InvalidDataSize,
}

/// Reasons a Message cannot be encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum EncodeError {
    /// Output buffer too small.
    #[error("output buffer too small")]
    BufferTooSmall,
    /// More than seven Data Objects, or none for a Data Message.
    #[error("invalid number of data objects")]
    InvalidObjectCount,
    /// Payload above the chunk or MaxExtendedMsgLen limit.
    #[error("extended payload too large")]
    PayloadTooLarge,
    /// Chunk Number is reserved or past the end of the data block.
    #[error("invalid chunk number")]
    InvalidChunk,
}

/// Up to seven Data Objects copied out of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Objects {
    raw: [u32; MAX_DATA_OBJECTS],
    len: u8,
}

impl Objects {
    /// None for more than seven objects.
    pub fn new(objects: &[u32]) -> Option<Self> {
        let mut raw = [0; MAX_DATA_OBJECTS];
        raw.get_mut(..objects.len())?.copy_from_slice(objects);
        Some(Self {
            raw,
            len: objects.len() as u8,
        })
    }

    /// Data Objects in received order.
    pub fn as_slice(&self) -> &[u32] {
        &self.raw[..self.len as usize]
    }
}

/// Body of a received Message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Body<'a> {
    /// Control Message: header only.
    Control,
    /// Data Message with 1..=7 objects.
    Data(Objects),
    /// Extended Message. `payload` is trimmed to the bytes this frame carries:
    /// the chunk's share of the Data Block when Chunked, empty for a Chunk
    /// Request, otherwise the whole Data Block.
    Extended {
        /// Extended Message Header.
        header: ExtendedHeader,
        /// Data carried by this frame.
        payload: &'a [u8],
    },
}

/// A parsed Message borrowing the received frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message<'a> {
    /// Message Header.
    pub header: Header,
    /// Message body.
    pub body: Body<'a>,
}

impl<'a> Message<'a> {
    /// Parses a frame without CRC.
    pub fn parse(frame: &'a [u8]) -> Result<Self, ParseError> {
        let (head, rest) = frame
            .split_first_chunk::<HEADER_LEN>()
            .ok_or(ParseError::TooShort)?;
        let header = Header::from_bytes(*head);
        let count = header.object_count();
        if !header.extended() {
            if rest.len() != count * OBJECT_LEN {
                return Err(ParseError::LengthMismatch);
            }
            if count == 0 {
                return Ok(Self {
                    header,
                    body: Body::Control,
                });
            }
            let mut objects = Objects {
                len: count as u8,
                ..Objects::default()
            };
            for (dst, src) in objects.raw.iter_mut().zip(rest.as_chunks::<OBJECT_LEN>().0) {
                *dst = u32::from_le_bytes(*src);
            }
            return Ok(Self {
                header,
                body: Body::Data(objects),
            });
        }

        let (ext, data) = rest
            .split_first_chunk::<EXTENDED_HEADER_LEN>()
            .ok_or(ParseError::TooShort)?;
        let ext = ExtendedHeader::from_bytes(*ext);
        if ext.chunked() && ext.chunk_number() > MAX_CHUNK_NUMBER {
            return Err(ParseError::ReservedChunk);
        }
        let size = ext.data_size();
        if size > MAX_EXTENDED_MSG_LEN {
            return Err(ParseError::InvalidDataSize);
        }
        let payload = if ext.chunked() {
            // Number of Data Objects counts the padded chunk including the
            // Extended Message Header (Table 6.3).
            if rest.len() != count * OBJECT_LEN {
                return Err(ParseError::LengthMismatch);
            }
            let len = if ext.request_chunk() {
                if size != 0 {
                    return Err(ParseError::InvalidDataSize);
                }
                0
            } else {
                if ext.chunk_number() as usize >= chunk_count(size) {
                    return Err(ParseError::InvalidChunk);
                }
                chunk_range(ext.chunk_number(), size).len()
            };
            if (EXTENDED_HEADER_LEN + len).div_ceil(OBJECT_LEN) != count {
                return Err(ParseError::InvalidDataSize);
            }
            &data[..len]
        } else {
            // Unchunked frames have no padding. Ignore the reserved object
            // count, but require exactly the declared block (Tables 6.3, 6.57).
            if ext.request_chunk() || ext.chunk_number() != 0 {
                return Err(ParseError::InvalidChunk);
            }
            if data.len() != size {
                return Err(ParseError::InvalidDataSize);
            }
            data
        };
        Ok(Self {
            header,
            body: Body::Extended {
                header: ext,
                payload,
            },
        })
    }

    /// Message Type resolved from the header.
    pub const fn message_type(&self) -> MessageType {
        self.header.message_type()
    }

    /// Data Objects of a Data Message; empty otherwise.
    pub fn objects(&self) -> &[u32] {
        match &self.body {
            Body::Data(objects) => objects.as_slice(),
            _ => &[],
        }
    }
}

/// Encodes a Control Message; returns the frame length.
pub fn encode_control(header: Header, out: &mut [u8]) -> Result<usize, EncodeError> {
    let header = header.with_object_count(0);
    let dst = out
        .get_mut(..HEADER_LEN)
        .ok_or(EncodeError::BufferTooSmall)?;
    dst.copy_from_slice(&header.to_bytes());
    Ok(HEADER_LEN)
}

/// Encodes a Data Message with 1..=7 objects; returns the frame length.
pub fn encode_data(header: Header, objects: &[u32], out: &mut [u8]) -> Result<usize, EncodeError> {
    if objects.is_empty() || objects.len() > MAX_DATA_OBJECTS {
        return Err(EncodeError::InvalidObjectCount);
    }
    let len = HEADER_LEN + objects.len() * OBJECT_LEN;
    let dst = out.get_mut(..len).ok_or(EncodeError::BufferTooSmall)?;
    let (head, body) = dst.split_at_mut(HEADER_LEN);
    head.copy_from_slice(&header.with_object_count(objects.len()).to_bytes());
    for (chunk, object) in body.as_chunks_mut::<OBJECT_LEN>().0.iter_mut().zip(objects) {
        chunk.copy_from_slice(&object.to_le_bytes());
    }
    Ok(len)
}

/// Encodes one Chunk of an Extended Message, padded to the 4-byte boundary
/// (section 6.5.1.1). `block` is the whole Data Block; returns the frame length.
pub fn encode_chunk(
    header: Header,
    number: u8,
    block: &[u8],
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    if block.len() > MAX_EXTENDED_MSG_LEN {
        return Err(EncodeError::PayloadTooLarge);
    }
    if number as usize >= chunk_count(block.len()) {
        return Err(EncodeError::InvalidChunk);
    }
    let range = chunk_range(number, block.len());
    let part = block.get(range).ok_or(EncodeError::PayloadTooLarge)?;
    let ext = ExtendedHeader::chunk(number, block.len() as u16);
    encode_extended_frame(header, ext, part, true, out)
}

/// Encodes a Chunk Request for Chunk `number` (Figure 6.1); returns the frame length.
pub fn encode_chunk_request(
    header: Header,
    number: u8,
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    if number > MAX_CHUNK_NUMBER {
        return Err(EncodeError::InvalidChunk);
    }
    encode_extended_frame(
        header,
        ExtendedHeader::chunk_request(number),
        &[],
        true,
        out,
    )
}

/// Encodes an Unchunked Extended Message; returns the frame length.
pub fn encode_unchunked(
    header: Header,
    block: &[u8],
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    if block.len() > MAX_EXTENDED_MSG_LEN {
        return Err(EncodeError::PayloadTooLarge);
    }
    let ext = ExtendedHeader::unchunked(block.len() as u16);
    encode_extended_frame(header, ext, block, false, out)
}

fn encode_extended_frame(
    header: Header,
    ext: ExtendedHeader,
    data: &[u8],
    chunked: bool,
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    if chunked && data.len() > MAX_EXTENDED_MSG_LEGACY_LEN {
        return Err(EncodeError::PayloadTooLarge);
    }
    let body = EXTENDED_HEADER_LEN + data.len();
    // Chunked frames pad to whole Data Objects; unchunked frames leave the
    // Number of Data Objects field Reserved (zero).
    let (body, count) = if chunked {
        (body.next_multiple_of(OBJECT_LEN), body.div_ceil(OBJECT_LEN))
    } else {
        (body, 0)
    };
    let len = HEADER_LEN + body;
    let dst = out.get_mut(..len).ok_or(EncodeError::BufferTooSmall)?;
    dst.fill(0);
    dst[..HEADER_LEN].copy_from_slice(&header.with_object_count(count).to_bytes());
    dst[HEADER_LEN..HEADER_LEN + EXTENDED_HEADER_LEN].copy_from_slice(&ext.to_bytes());
    dst[HEADER_LEN + EXTENDED_HEADER_LEN..][..data.len()].copy_from_slice(data);
    Ok(len)
}
