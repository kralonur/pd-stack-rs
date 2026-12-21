//! USB PD protocol layer and message exchanges shared by both policy engines
//! (R3.3 V1.0, §§9.1 and 9.2). Applications use `pd-sink`, `pd-source` or
//! `pd-drp`, which re-export the public types they need. The rest of this crate
//! is an implementation detail of those and may change between releases.
#![no_std]
// Both engines drive these futures directly; none crosses a thread.
#![allow(async_fn_in_trait)]

mod discovery;
mod dual;
mod exchange;
mod link;
mod modes;
mod payload;
mod query;
mod respond;
pub mod timers;
mod usb;

pub use discovery::{epr_pdos, vconn_fault};
pub use dual::{Connection, Handover, Start, SwapDecision};
pub use exchange::{Answer, Exchange, Host, Notice, Promise, Urgent};
pub use link::{
    Cable, CableTx, Contract, Discovery, Fault, Frame, Kept, Link, Packet, Phase, Receive,
};
pub use modes::{
    AltMode, MAX_ACTIVE_MODES, ModeCommand, ModeDecision, ModeEntry, ModeError, ModeEvent,
    ModeTarget, SvidCommand, VdmAnswer, VendorAnswer, VendorMessage,
};
pub use payload::{PayloadAnswer, PayloadKind};
pub use query::{
    CablePlug, CableSyncError, DiscoveredSvid, DiscoveryTarget, EprBlock, MAX_PDOS, Mode, Query,
    Reply, Svids,
};
pub use respond::Response;
pub use usb::{DataReset, UsbAnswer, UsbDecision};
