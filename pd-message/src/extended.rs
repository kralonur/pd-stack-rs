//! Extended Message Header (section 6.5.1, Table 6.57), Chunking (section 6.5.1.1)
//! and the Extended_Control Message (section 6.5.17, Tables 6.71 and 6.72).

use crate::bits::{flag, get, set, set_flag};
use crate::{MAX_EXTENDED_MSG_CHUNK_LEN, MAX_EXTENDED_MSG_LEN};

/// Size of the Extended Message Header in bytes (Table 6.57).
pub const EXTENDED_HEADER_LEN: usize = 2;
/// Highest valid Chunk Number; 10..15 are Invalid (Table 6.57, bits 14..11).
pub const MAX_CHUNK_NUMBER: u8 = 9;

/// 16-bit Extended Message Header (Table 6.57).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ExtendedHeader(pub u16);

impl ExtendedHeader {
    /// Header of a Chunked data Chunk.
    pub const fn chunk(number: u8, data_size: u16) -> Self {
        let raw = set_flag(0, 15, true);
        let raw = set(raw, 14, 11, number as u32);
        Self(set(raw, 8, 0, data_size as u32) as u16)
    }

    /// Header of a Chunk Request for Chunk `number`; Data Size Shall be 0.
    pub const fn chunk_request(number: u8) -> Self {
        let raw = set_flag(0, 15, true);
        let raw = set(raw, 14, 11, number as u32);
        Self(set_flag(raw, 10, true) as u16)
    }

    /// Header of an Unchunked Extended Message.
    pub const fn unchunked(data_size: u16) -> Self {
        Self(set(0, 8, 0, data_size as u32) as u16)
    }

    /// Reads the header from two bytes, least-significant first.
    pub const fn from_bytes(bytes: [u8; 2]) -> Self {
        Self(u16::from_le_bytes(bytes))
    }

    /// Bytes in transmission order.
    pub const fn to_bytes(self) -> [u8; 2] {
        self.0.to_le_bytes()
    }

    /// Chunked (bit 15).
    pub const fn chunked(self) -> bool {
        flag(self.0 as u32, 15)
    }

    /// Chunk Number (bits 14..11).
    pub const fn chunk_number(self) -> u8 {
        get(self.0 as u32, 14, 11) as u8
    }

    /// Request Chunk (bit 10).
    pub const fn request_chunk(self) -> bool {
        flag(self.0 as u32, 10)
    }

    /// Data Size (bits 8..0): total bytes of the whole Data Block.
    pub const fn data_size(self) -> usize {
        get(self.0 as u32, 8, 0) as usize
    }
}

/// Number of Chunks needed for a Data Block of `data_size` bytes (section 6.5.1.1).
pub const fn chunk_count(data_size: usize) -> usize {
    if data_size == 0 {
        1
    } else {
        data_size.div_ceil(MAX_EXTENDED_MSG_CHUNK_LEN)
    }
}

/// Byte range of Chunk `number` in a Data Block of `data_size` bytes.
pub const fn chunk_range(number: u8, data_size: usize) -> core::ops::Range<usize> {
    let start = number as usize * MAX_EXTENDED_MSG_CHUNK_LEN;
    let end = start + MAX_EXTENDED_MSG_CHUNK_LEN;
    let end = if end < data_size { end } else { data_size };
    start..end
}

/// Errors while reassembling a Chunked Extended Message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum ChunkError {
    /// Chunk Number above 9 (Table 6.57): the receiver Shall ignore the Message.
    #[error("chunk number out of range")]
    InvalidNumber,
    /// Data Size above MaxExtendedMsgLen (Table 6.57).
    #[error("data size exceeds MaxExtendedMsgLen")]
    TooLarge,
    /// Chunk arrived out of order, for another Message Type, or with a changed Data Size.
    #[error("unexpected chunk")]
    Unexpected,
}

/// Outcome of feeding one Chunk to an [`Assembler`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChunkProgress {
    /// More Chunks are needed; send a Chunk Request for `next`.
    NeedChunk {
        /// Chunk Number to request.
        next: u8,
    },
    /// The Data Block is complete; read it with [`Assembler::data`].
    Complete,
}

/// Reassembles one Extended Message (section 9.1, Figure 9.4).
/// An unchunked block completes immediately in the same storage.
///
/// Holds the 260-byte Data Block; a Sink needs one per active Chunked AMS.
#[derive(Debug, Clone)]
pub struct Assembler {
    data: [u8; MAX_EXTENDED_MSG_LEN],
    message_type: u8,
    size: usize,
    received: usize,
    next: u8,
}

impl Default for Assembler {
    fn default() -> Self {
        Self::new()
    }
}

impl Assembler {
    /// An empty assembler.
    pub const fn new() -> Self {
        Self {
            data: [0; MAX_EXTENDED_MSG_LEN],
            message_type: 0,
            size: 0,
            received: 0,
            next: 0,
        }
    }

    /// Feeds the extended header and chunk payload (bytes after the extended
    /// header, possibly padded for a chunked message). Chunk 0 or a
    /// complete unchunked message always restarts reassembly.
    pub fn push(
        &mut self,
        message_type: u8,
        header: ExtendedHeader,
        payload: &[u8],
    ) -> Result<ChunkProgress, ChunkError> {
        let number = header.chunk_number();
        if number > MAX_CHUNK_NUMBER {
            return Err(ChunkError::InvalidNumber);
        }
        let size = header.data_size();
        if size > MAX_EXTENDED_MSG_LEN {
            return Err(ChunkError::TooLarge);
        }
        if header.request_chunk() || number as usize >= chunk_count(size) {
            return Err(ChunkError::Unexpected);
        }
        if !header.chunked() {
            if number != 0 || size != payload.len() {
                return Err(ChunkError::Unexpected);
            }
            self.data[..size].copy_from_slice(payload);
            self.message_type = message_type;
            self.received = size;
            self.next = 0;
            return Ok(ChunkProgress::Complete);
        }
        if number == 0 {
            self.message_type = message_type;
            self.size = size;
            self.received = 0;
            self.next = 0;
        } else if number != self.next || message_type != self.message_type || size != self.size {
            return Err(ChunkError::Unexpected);
        }
        let range = chunk_range(number, size);
        let chunk = payload.get(..range.len()).ok_or(ChunkError::Unexpected)?;
        self.data[range.clone()].copy_from_slice(chunk);
        self.received = range.end;
        self.next = number + 1;
        if self.received >= self.size {
            Ok(ChunkProgress::Complete)
        } else {
            Ok(ChunkProgress::NeedChunk { next: self.next })
        }
    }

    /// Message Type of the Data Block being assembled.
    pub const fn message_type(&self) -> u8 {
        self.message_type
    }

    /// The assembled Data Block; complete only after [`ChunkProgress::Complete`].
    pub fn data(&self) -> &[u8] {
        &self.data[..self.received]
    }
}

/// Extended Control Message Types (Table 6.72).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ExtendedControl {
    /// Type 1.
    EprGetSourceCap,
    /// Type 2.
    EprGetSinkCap,
    /// Type 3.
    EprKeepAlive,
    /// Type 4.
    EprKeepAliveAck,
    /// Type 0 or 5..255: Invalid, receiver Shall respond with Not_Supported.
    Invalid(u8),
}

/// Extended Control Data Block length in bytes (Table 6.71).
pub const EXTENDED_CONTROL_LEN: usize = 2;

impl ExtendedControl {
    /// Decodes the Type byte of the ECDB.
    pub const fn from_type(kind: u8) -> Self {
        match kind {
            1 => Self::EprGetSourceCap,
            2 => Self::EprGetSinkCap,
            3 => Self::EprKeepAlive,
            4 => Self::EprKeepAliveAck,
            other => Self::Invalid(other),
        }
    }

    /// ECDB bytes: Type then Data, which is 0 for all defined types (Table 6.72).
    pub const fn to_bytes(self) -> [u8; EXTENDED_CONTROL_LEN] {
        let kind = match self {
            Self::EprGetSourceCap => 1,
            Self::EprGetSinkCap => 2,
            Self::EprKeepAlive => 3,
            Self::EprKeepAliveAck => 4,
            Self::Invalid(kind) => kind,
        };
        [kind, 0]
    }
}
