//! USB Power Delivery message encoding and decoding (USB PD R3.3 V1.0, chapter 6).
//!
//! The crate is `no_std`, allocation free and does no I/O. Parsing borrows the
//! received frame; typed views over 32-bit objects are thin `u32` newtypes so
//! every reserved or future bit survives a decode/encode round trip.
#![no_std]

mod bits;
pub mod country;
pub mod enter_usb;
pub mod epr_mode;
pub mod extended;
pub mod header;
pub mod message;
pub mod pdo;
pub mod rdo;
pub mod status;
pub mod units;
pub mod vdm;

pub use header::{DataRole, Header, MessageType, PowerRole, SpecRevision};
pub use message::{Body, Message, ParseError};

/// Size of the Message Header in bytes (section 6.2.1, Table 6.2).
pub const HEADER_LEN: usize = 2;
/// Size of one Data Object in bytes (section 6.2.2).
pub const OBJECT_LEN: usize = 4;
/// Maximum Data Objects in one Message: the 3-bit Number of Data Objects field (section 6.2.2).
pub const MAX_DATA_OBJECTS: usize = 7;
/// MaxExtendedMsgLen: largest Extended Message data block, in bytes (section 6.6, Table 6.74).
pub const MAX_EXTENDED_MSG_LEN: usize = 260;
/// MaxExtendedMsgChunkLen: data bytes per Chunk, in bytes (section 6.6, Table 6.74).
pub const MAX_EXTENDED_MSG_CHUNK_LEN: usize = 26;
/// MaxExtendedMsgLegacyLen: largest Extended Message sent without Chunking, in bytes
/// (section 6.6, Table 6.74).
pub const MAX_EXTENDED_MSG_LEGACY_LEN: usize = 26;
/// Largest unchunked frame without CRC: header, extended header and data block.
pub const MAX_FRAME_LEN: usize = HEADER_LEN + extended::EXTENDED_HEADER_LEN + MAX_EXTENDED_MSG_LEN;
