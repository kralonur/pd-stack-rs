//! Everything around the SPR contract: cable plug, VCONN_Swap, EPR Mode,
//! information requests in both directions, VDMs, alerts and chunking.
//! Expected values come from USB PD R3.3 V1.0 (sections in the comments) and,
//! where noted, from PD 2.0 V1.3.

mod alternate;
mod common;
mod loops;
mod payload;
mod usb;

use std::cell::Cell;

use common::{Op, Port, Session, config, header, source_frame, source_header};
use pd_message::country::{CountryCode, CountryCodes, CountryInfo};
use pd_message::epr_mode::EnterFailure;
use pd_message::pdo::{EprAvs, SourceFixed, SourcePdo};
use pd_message::status::{
    Alert, BatteryCapabilities, BatteryRef, BatterySnapshot, BatteryStatus, ChargeState,
    LocalSourceCaps, ManufacturerInfo, PartnerSinkCaps, PpsStatus, Revision, SourceAlert,
    SourceCapsExtended, SourceInfo, Status,
};
use pd_message::units::{Milliamps as Ma, Millivolts as Mv, Milliwatts as Mw};
use pd_message::vdm::{ConnectorType, DfpProduct, PortIdentity, UsbData};
use pd_phy::{Rp, Sop, TxError};
use pd_source::{
    CableConnection, CablePlug, CableSyncError, Command, Config, DataRole, Decision,
    DiscoveredSvid, DiscoveryTarget, Error, Event, Mode, Offer, Query, Rating, Reply,
};

/// Message class and type bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Msg {
    Control(u8),
    Data(u8),
    Extended(u8),
}
use Msg::{Control, Data, Extended};

// Control messages (Table 6.4).
const GOTO_MIN: u8 = 2;
const ACCEPT: u8 = 3;
const REJECT: u8 = 4;
const PS_RDY: u8 = 6;
const GET_SOURCE_CAP: u8 = 7;
const GET_SINK_CAP: u8 = 8;
const DR_SWAP: u8 = 9;
const PR_SWAP: u8 = 10;
const VCONN_SWAP: u8 = 11;
const WAIT: u8 = 12;
const SOFT_RESET: u8 = 13;
const DATA_RESET: u8 = 14;
const NOT_SUPPORTED: u8 = 16;
const GET_SOURCE_CAP_EXTENDED: u8 = 17;
const GET_STATUS: u8 = 18;
const FR_SWAP: u8 = 19;
const GET_PPS_STATUS: u8 = 20;
const GET_COUNTRY_CODES: u8 = 21;
const GET_SINK_CAP_EXTENDED: u8 = 22;
const GET_SOURCE_INFO: u8 = 23;
const GET_REVISION: u8 = 24;

// Data messages (Table 6.5).
const SOURCE_CAPABILITIES: u8 = 1;
const REQUEST: u8 = 2;
const SINK_CAPABILITIES: u8 = 4;
const BATTERY_STATUS: u8 = 5;
const ALERT: u8 = 6;
const GET_COUNTRY_INFO: u8 = 7;
const ENTER_USB: u8 = 8;
const EPR_REQUEST: u8 = 9;
const EPR_MODE: u8 = 10;
const SOURCE_INFO: u8 = 11;
const REVISION: u8 = 12;
const VDM: u8 = 15;

// Extended messages (Table 6.56).
const SOURCE_CAPS_EXTENDED: u8 = 1;
const STATUS: u8 = 2;
const GET_BATTERY_CAP: u8 = 3;
const GET_BATTERY_STATUS: u8 = 4;
const BATTERY_CAPABILITIES: u8 = 5;
const GET_MANUFACTURER_INFO: u8 = 6;
const MANUFACTURER_INFO: u8 = 7;
const SECURITY_REQUEST: u8 = 8;
const FIRMWARE_UPDATE_REQUEST: u8 = 10;
const PPS_STATUS: u8 = 12;
const COUNTRY_INFO: u8 = 13;
const COUNTRY_CODES: u8 = 14;
const SINK_CAPS_EXTENDED: u8 = 15;
const EXTENDED_CONTROL: u8 = 16;
const EPR_SOURCE_CAPABILITIES: u8 = 17;
const EPR_SINK_CAPABILITIES: u8 = 18;
const VENDOR_DEFINED_EXTENDED: u8 = 30;

// Extended_Control types (Table 6.72).
const EPR_GET_SOURCE_CAP: u8 = 1;
const EPR_GET_SINK_CAP: u8 = 2;
const EPR_KEEP_ALIVE: u8 = 3;
const EPR_KEEP_ALIVE_ACK: u8 = 4;

// EPR_Mode objects (Table 6.28).
const ENTER: u32 = 0x018c_0000; // EPR Sink Operational PDP 140 W
const ENTER_ACKNOWLEDGED: u32 = 0x0200_0000;
const ENTER_SUCCEEDED: u32 = 0x0300_0000;
const ENTER_FAILED: u32 = 0x0400_0000;
const EXIT: u32 = 0x0500_0000;

/// Discover Identity on the PD SID with SVDM 2.1 (Table 6.33).
const IDENTITY_REQ: u32 = 0xff00_a801;
const IDENTITY_ACK: u32 = 0xff00_a841;
const IDENTITY_NAK: u32 = 0xff00_a881;
const IDENTITY_BUSY: u32 = 0xff00_a8c1;

// RDO flags (Table 6.19).
const EPR_SINK: u32 = 1 << 22;
const UNCHUNKED_SINK: u32 = 1 << 23;

const PDO_9V: u32 = 0x0002_d12c;
const PDO_20V: u32 = 0x0006_41f4;
const PDO_28V: u32 = 0x0008_c1f4;
/// 15 to 28 V, 140 W (Table 6.15).
const PDO_AVS: u32 = 0xd230_968c;

/// EPR_Source_Capabilities of a 140 W port: positions 1 to 7 are zero-filled,
/// EPR objects start at position 8 (Section 6.5.18).
const EPR_OFFER: [u32; 9] = [
    0x0081_912c, // 5 V 3 A, EPR Capable
    PDO_9V,
    0x0004_b12c,
    PDO_20V,
    0,
    0,
    0,
    PDO_28V,
    PDO_AVS,
];

/// Fixed Supply RDO (Table 6.19).
const fn fixed(position: u32, ma: u32) -> u32 {
    position << 28 | (ma / 10) << 10 | (ma / 10)
}

/// AVS RDO (Table 6.22).
const fn avs(position: u32, mv: u32, ma: u32) -> u32 {
    position << 28 | (mv / 25) << 9 | (ma / 50)
}

/// What an e-marked plug reports: ID Header type bits and the product VDOs.
#[derive(Clone, Copy)]
struct Cable {
    header: u32,
    vdos: &'static [u32],
}

// ID Header, Table 6.34: B29..27 product type, B22..21 USB-C plug, VID.
const PASSIVE: u32 = 0x1860_1234;
const ACTIVE: u32 = 0x2060_1234;
const VPD: u32 = 0x3060_1234;
const MODAL: u32 = 1 << 26;

// Tables 6.45 and 6.47: B17 EPR, B10..9 voltage, B6..5 current.
const CABLE_3A: Cable = Cable {
    header: PASSIVE,
    vdos: &[0x0008_2020],
};
const CABLE_5A: Cable = Cable {
    header: PASSIVE,
    vdos: &[0x0008_2040],
};
const CABLE_EPR: Cable = Cable {
    header: PASSIVE,
    vdos: &[0x000a_2640],
};
/// 5 A, 50 V, EPR, with an SOP'' controller (B3).
const CABLE_ACTIVE: Cable = Cable {
    header: ACTIVE | MODAL,
    vdos: &[0x006a_3e58, 0],
};

impl Cable {
    fn ack(self) -> Vec<u32> {
        let mut objects = vec![IDENTITY_ACK, self.header, 0, 0x5678_0001];
        objects.extend(self.vdos);
        objects
    }
}

/// A sink and a cable that answer at once and by the book.
#[derive(Clone, Copy)]
struct Peers {
    /// Answer to Source_Capabilities.
    spr: u32,
    /// RDO and PDO copy: the answer to EPR_Source_Capabilities.
    epr: [u32; 2],
    /// Control message that answers VCONN_Swap.
    swap: u8,
    cable: Option<Cable>,
}

/// Takes 5 V at 3 A.
const SINK: Peers = Peers {
    spr: fixed(1, 3_000),
    epr: [0; 2],
    swap: ACCEPT,
    cable: None,
};

/// Takes 28 V at 5 A in EPR Mode.
const EPR: Peers = Peers {
    spr: fixed(1, 3_000) | EPR_SINK,
    epr: [fixed(8, 5_000) | EPR_SINK, PDO_28V],
    ..SINK
};

/// Stays on 20 V at 5 A in EPR Mode.
const EPR_AT_20V: Peers = Peers {
    epr: [fixed(4, 5_000) | EPR_SINK, PDO_20V],
    ..EPR
};

impl Peers {
    const fn with(self, cable: Cable) -> Self {
        Self {
            cable: Some(cable),
            ..self
        }
    }

    fn react(&self, port: &Port, op: &Op) {
        match op {
            Op::Tx(Sop::Sop, frame) if !port.sink_absent.get() => match msg(frame) {
                Data(SOURCE_CAPABILITIES) => port.data(REQUEST, &[self.spr]),
                Extended(EPR_SOURCE_CAPABILITIES) => {
                    let (number, size) = chunk_header(frame);
                    if frame[3] & 0x80 != 0 && size > 26 * (usize::from(number) + 1) {
                        port.chunk_request(EPR_SOURCE_CAPABILITIES, number + 1);
                    } else {
                        port.data(EPR_REQUEST, &self.epr);
                    }
                }
                Control(GET_SINK_CAP_EXTENDED) => port.control(NOT_SUPPORTED),
                Control(VCONN_SWAP) => port.control(self.swap),
                Control(SOFT_RESET) => {
                    port.sink_id.set(0);
                    port.control(ACCEPT);
                }
                _ => {}
            },
            Op::Tx(Sop::SopPrime, frame) if !port.plug_absent.get() => match msg(frame) {
                Control(SOFT_RESET) => {
                    port.plug_id.set(0);
                    port.plug(ACCEPT, &[]);
                }
                Data(VDM) if asks_identity(op) => {
                    if let Some(cable) = self.cable {
                        port.plug(VDM, &cable.ack());
                    }
                }
                _ => {}
            },
            _ => {}
        }
    }
}

type Log = Vec<(u64, Op)>;

fn msg(frame: &[u8]) -> Msg {
    let kind = frame[0] & 0x1f;
    match (frame[1] & 0x80 != 0, frame[1] & 0x70) {
        (true, _) => Extended(kind),
        (false, 0) => Control(kind),
        (false, _) => Data(kind),
    }
}

/// Chunk Number and Data Size (Table 6.57).
fn chunk_header(frame: &[u8]) -> (u8, usize) {
    let word = u16::from_le_bytes([frame[2], frame[3]]);
    ((word >> 11 & 0xf) as u8, usize::from(word & 0x1ff))
}

fn words(frame: &[u8]) -> Vec<u32> {
    let (objects, _) = frame[2..].as_chunks::<4>();
    objects.iter().map(|o| u32::from_le_bytes(*o)).collect()
}

/// The frame without its MessageID, which other tests check.
fn plain(frame: &[u8]) -> Vec<u8> {
    let mut frame = frame.to_vec();
    frame[1] &= !0x0e;
    frame
}

/// Matches a transmission to the sink.
fn to_sink(what: Msg) -> impl Fn(&Op) -> bool {
    move |op| matches!(op, Op::Tx(Sop::Sop, frame) if msg(frame) == what)
}

/// Matches a transmission to the near plug.
fn to_plug(what: Msg) -> impl Fn(&Op) -> bool {
    move |op| matches!(op, Op::Tx(Sop::SopPrime, frame) if msg(frame) == what)
}

/// Matches an EPR_Mode message with exactly this object.
fn epr_mode(object: u32) -> impl Fn(&Op) -> bool {
    move |op| {
        matches!(op, Op::Tx(Sop::Sop, frame)
            if msg(frame) == Data(EPR_MODE) && words(frame) == [object])
    }
}

/// Discover Identity REQ on SOP', any SVDM version.
fn asks_identity(op: &Op) -> bool {
    matches!(op, Op::Tx(Sop::SopPrime, frame)
        if msg(frame) == Data(VDM) && words(frame)[0] & 0xffff_80df == 0xff00_8001)
}

fn on_cable(op: &Op) -> bool {
    matches!(op, Op::Tx(Sop::SopPrime | Sop::SopDoublePrime, _))
}

fn contracted(op: &Op) -> bool {
    matches!(op, Op::Event(Event::Contract(_)))
}

fn times(log: &[(u64, Op)], matching: impl Fn(&Op) -> bool) -> Vec<u64> {
    log.iter()
        .filter(|(_, op)| matching(op))
        .map(|(at, _)| *at)
        .collect()
}

/// Time of the first match.
#[track_caller]
fn at(log: &[(u64, Op)], what: &str, matching: impl Fn(&Op) -> bool) -> u64 {
    match log.iter().find(|(_, op)| matching(op)) {
        Some((at, _)) => *at,
        None => panic!("expected {what} in {log:#?}"),
    }
}

#[track_caller]
fn never(log: &[(u64, Op)], what: &str, matching: impl Fn(&Op) -> bool) {
    if let Some(entry) = log.iter().find(|(_, op)| matching(op)) {
        panic!("{what} is not allowed here: {entry:?} in {log:#?}");
    }
}

/// Neither port nor cable was reset.
#[track_caller]
fn no_reset(log: &[(u64, Op)]) {
    never(log, "a reset", |op| {
        matches!(
            op,
            Op::HardReset | Op::CableReset | Op::Event(Event::HardReset | Event::SoftReset)
        ) || matches!(op, Op::Tx(_, frame) if msg(frame) == Control(SOFT_RESET))
    });
}

type Step<'a> = (&'a str, &'a dyn Fn(&Op) -> bool);

/// What the partner does, and its name for the assertion message.
type Case<'a> = (&'a str, &'a dyn Fn(&Port));

/// All steps occur, each after the one before.
#[track_caller]
fn in_order(log: &[(u64, Op)], steps: &[Step]) {
    let mut rest = log.iter();
    for (what, matching) in steps {
        assert!(
            rest.any(|(_, op)| matching(op)),
            "expected {what} in this order: {:?}, in {log:#?}",
            steps.iter().map(|(what, _)| *what).collect::<Vec<_>>()
        );
    }
}

/// The first match was preceded by SinkTxNg for at least tSinkTx (16 ms).
#[track_caller]
fn announced(log: &[(u64, Op)], what: &str, matching: impl Fn(&Op) -> bool) {
    let sent = at(log, what, &matching);
    let before = log.iter().take_while(|(_, op)| !matching(op));
    let rp = before.filter(|(_, op)| matches!(op, Op::Rp(_))).last();
    assert!(
        matches!(rp, Some((set, Op::Rp(Rp::SinkTxNg))) if sent - set >= 16),
        "{what} at {sent} ms needs SinkTxNg for 16 ms first, last Rp was {rp:?}"
    );
}

fn events(log: &[(u64, Op)]) -> Vec<Event> {
    log.iter()
        .filter_map(|(_, op)| match op {
            Op::Event(event) => Some(*event),
            _ => None,
        })
        .collect()
}

fn frames(log: &[(u64, Op)], sop: Sop) -> Vec<Vec<u8>> {
    log.iter()
        .filter_map(|(_, op)| match op {
            Op::Tx(to, frame) if *to == sop => Some(frame.clone()),
            _ => None,
        })
        .collect()
}

/// Largest current of the fixed supplies in Source_Capabilities, in mA.
fn offered_ma(frame: &[u8]) -> u32 {
    let fixed = words(frame).into_iter().filter(|pdo| pdo >> 30 == 0);
    fixed.map(|pdo| (pdo & 0x3ff) * 10).max().unwrap()
}

fn offers(log: &[(u64, Op)]) -> Vec<Vec<u8>> {
    let mut frames = frames(log, Sop::Sop);
    frames.retain(|frame| msg(frame) == Data(SOURCE_CAPABILITIES));
    frames
}

/// The objects of the EPR_Source_Capabilities chunks in `log`.
fn epr_offer(log: &[(u64, Op)]) -> Vec<u32> {
    let (mut block, mut size) = (vec![0; 2], 0);
    for frame in frames(log, Sop::Sop) {
        if msg(&frame) == Extended(EPR_SOURCE_CAPABILITIES) {
            size = chunk_header(&frame).1;
            block.extend(&frame[4..frame.len().min(4 + 26)]);
        }
    }
    block.truncate(2 + size);
    words(&block)
}

/// Let `peers` react to everything until `done` or for `ms`.
fn play(s: &mut Session, peers: Peers, ms: u64, done: impl Fn(&Op) -> bool) -> (Log, bool) {
    let mut log = Log::new();
    for step in 0..=ms {
        if step != 0 {
            s.advance(1);
        }
        // Replies take no time, so a whole exchange can fit in one step.
        for round in 0.. {
            s.poll();
            let new = s.take_log();
            if new.is_empty() {
                break;
            }
            assert!(round < 32, "endless exchange without delay: {new:?}");
            let finished = new.iter().any(|(_, op)| done(op));
            if !finished {
                new.iter().for_each(|(_, op)| peers.react(s, op));
            }
            log.extend(new);
            if finished {
                return (log, true);
            }
        }
    }
    (log, false)
}

fn serve(s: &mut Session, peers: Peers, ms: u64) -> Log {
    play(s, peers, ms, |_| false).0
}

/// Like [`serve`], but stops at `done`, which must come within `ms`. The
/// entries of that moment get no reaction.
#[track_caller]
fn serve_until(
    s: &mut Session,
    peers: Peers,
    ms: u64,
    what: &str,
    done: impl Fn(&Op) -> bool,
) -> Log {
    let (log, found) = play(s, peers, ms, done);
    assert!(found, "expected {what} within {ms} ms: {log:#?}");
    log
}

/// Attach and wait until the contract and all that follows it are done.
#[track_caller]
fn settled(port: Port, config: Config, peers: Peers) -> Session {
    let mut s = Session::new(port, config);
    let log = serve(&mut s, peers, 900);
    at(&log, "a first contract", contracted);
    no_reset(&log);
    s
}

/// A PD 3.x contract at 15 W on a cable without electronics.
fn contract() -> Session {
    settled(Port::default(), config(), SINK)
}

fn pd2_contract() -> Session {
    let port = Port::default();
    port.revision.set(0b01);
    settled(port, config(), SINK)
}

fn marked() -> Config {
    Config {
        cable: CableConnection::Marked,
        ..config()
    }
}

/// A contract at 15 W with a plug that was discovered.
fn cabled(cable: Cable) -> Session {
    settled(Port::default(), marked(), SINK.with(cable))
}

fn pdo(mv: u32, ma: u32) -> SourcePdo {
    SourcePdo::Fixed(SourceFixed::new(Mv(mv), Ma(ma)))
}

fn spr_100w() -> [SourcePdo; 4] {
    [
        pdo(5_000, 3_000),
        pdo(9_000, 3_000),
        pdo(15_000, 3_000),
        pdo(20_000, 5_000),
    ]
}

fn port_with(offer: Offer) -> Port {
    let port = Port::default();
    port.offer.set(offer);
    port
}

/// 20 V at 5 A needs a 5 A cable.
fn port_100w() -> Port {
    port_with(Offer::new(&spr_100w(), &[]).unwrap())
}

fn config_100w(cable: CableConnection) -> Config {
    Config {
        maximum_pdp: Mw(100_000),
        guaranteed_pdp: Mw(100_000),
        cable,
        ..config()
    }
}

/// 140 W without SPR AVS, so that nothing is deferred.
fn port_140w() -> Port {
    let avs = SourcePdo::EprAvs(EprAvs::new(Mv(15_000), Mv(28_000), Mw(140_000)));
    port_with(Offer::new(&spr_100w(), &[pdo(28_000, 5_000), avs]).unwrap())
}

fn config_140w(cable: CableConnection) -> Config {
    Config {
        maximum_pdp: Mw(140_000),
        guaranteed_pdp: Mw(140_000),
        epr: true,
        cable,
        ..config()
    }
}

const CAPTIVE: CableConnection = CableConnection::Captive {
    max_current: Ma(5_000),
    epr: true,
};

/// An SPR contract between a 140 W port with a captive cable and an EPR sink.
fn before_epr() -> Session {
    settled(port_140w(), config_140w(CAPTIVE), EPR)
}

/// Enter EPR Mode and return at the moment of its first contract.
#[track_caller]
fn enter(s: &mut Session, peers: Peers) -> Log {
    s.data(EPR_MODE, &[ENTER]);
    let log = serve_until(s, peers, 800, "a contract in EPR Mode", contracted);
    assert!(
        events(&log).contains(&Event::EnteredEpr),
        "expected EnteredEpr in {log:#?}"
    );
    no_reset(&log);
    log
}

/// EPR Mode with a contract for `peers.epr`.
fn in_epr(peers: Peers) -> Session {
    let mut s = before_epr();
    enter(&mut s, peers);
    s
}

/// The only frame sent in reply to what the sink just queued: within
/// tReceiverResponse (15 ms) and without announcing an AMS of its own.
#[track_caller]
fn answer(s: &mut Session) -> Vec<u8> {
    s.take_log();
    s.advance(15);
    let log = s.take_log();
    never(&log, "SinkTxNg before an answer", |op| {
        *op == Op::Rp(Rp::SinkTxNg)
    });
    let tx = frames(&log, Sop::Sop);
    assert_eq!(tx.len(), 1, "expected one answer within 15 ms: {log:#?}");
    plain(&tx[0])
}

/// Nothing is sent for `ms`.
#[track_caller]
fn silent(s: &mut Session, ms: u64, why: &str) {
    s.take_log();
    s.advance(ms);
    let log = s.take_log();
    never(&log, why, |op| {
        matches!(op, Op::Tx(..) | Op::HardReset | Op::CableReset)
    });
}

/// The contract is still in force and the sink is still answered.
#[track_caller]
fn still_ready(s: &mut Session) {
    s.control(GET_REVISION);
    let mut revision = source_frame(REVISION, s.revision.get(), 0, &[0x3310_0000]);
    if s.data_role.get() == DataRole::Ufp {
        revision[0] &= !(1 << 5);
    }
    assert_eq!(answer(s), revision, "Get_Revision must still work");
}

/// One chunk from the source with MessageID 0, padded to whole objects.
fn source_chunk(kind: u8, number: u16, size: usize, data: &[u8]) -> Vec<u8> {
    let mut body = (0x8000 | number << 11 | size as u16).to_le_bytes().to_vec();
    body.extend(data);
    body.resize(body.len().next_multiple_of(4), 0);
    let mut frame = source_header(kind, 0b10, 0, body.len() / 4, true);
    frame.extend(body);
    frame
}

/// A whole extended message from the source that fits in one chunk.
fn source_block(kind: u8, data: &[u8]) -> Vec<u8> {
    source_chunk(kind, 0, data.len(), data)
}

/// A whole extended message from the sink that fits in one chunk.
fn sink_block(port: &Port, kind: u8, data: &[u8]) {
    port.chunk(kind, 0, data.len(), data);
}

fn extended_control(port: &Port, kind: u8) {
    sink_block(port, EXTENDED_CONTROL, &[kind, 0]);
}

/// A whole extended message from a plug. SOP'' has its own MessageIDs.
fn plug_block(port: &Port, sop: Sop, id: u8, kind: u8, data: &[u8]) {
    let mut body = (0x8000 | data.len() as u16).to_le_bytes().to_vec();
    body.extend(data);
    body.resize(body.len().next_multiple_of(4), 0);
    let mut frame = header(kind, 0b10, id, body.len() / 4, true);
    frame[1] |= 1; // Cable Plug bit
    frame.extend(body);
    port.raw(sop, &frame);
}

fn near_block(port: &Port, kind: u8, data: &[u8]) {
    let id = port.plug_id.replace((port.plug_id.get() + 1) % 8);
    plug_block(port, Sop::SopPrime, id, kind, data);
}

/// A frame from the source to a plug: B8 and B5 of the header stay zero.
fn cable_frame(kind: u8, objects: &[u32]) -> Vec<u8> {
    let mut frame = header(kind, 0b10, 0, objects.len(), false);
    frame.extend(objects.iter().flat_map(|o| o.to_le_bytes()));
    frame
}

/// Issue a query and return the log up to the end of the millisecond in which
/// it was sent. That can include what followed it.
#[track_caller]
fn issue(s: &mut Session, query: Query) -> Log {
    s.take_log();
    s.command(Command::Query(query));
    s.until(60, |op| matches!(op, Op::Tx(..)));
    let log = s.take_log();
    if s.revision.get() == 0b10 {
        announced(&log, "the query", |op| matches!(op, Op::Tx(..)));
    }
    log
}

/// Issue a query and return when it was sent, and its frame.
#[track_caller]
fn ask(s: &mut Session, query: Query) -> (u64, Vec<u8>) {
    let log = issue(s, query);
    let sent = log.iter().find_map(|(at, op)| match op {
        Op::Tx(_, frame) => Some((*at, plain(frame))),
        _ => None,
    });
    sent.unwrap()
}

/// The reply that ends a query, after the partner's answer was queued.
#[track_caller]
fn reply(s: &mut Session) -> Reply {
    s.advance(15);
    let log = s.take_log();
    no_reset(&log);
    match events(&log)[..] {
        [Event::Reply(reply)] => reply,
        ref other => panic!("expected one Reply, got {other:?}"),
    }
}

/// A command that must not put anything on the wire.
#[track_caller]
fn refused(s: &mut Session, command: Command) {
    s.take_log();
    s.command(command);
    s.advance(60);
    let log = s.take_log();
    never(&log, "a message for a refused command", |op| {
        matches!(op, Op::Tx(..) | Op::HardReset | Op::CableReset)
    });
    assert_eq!(events(&log), refusal(command), "for {command:?}");
}

/// The end of a command that makes no sense now.
fn refusal(command: Command) -> Vec<Event> {
    use pd_source::{ModeCommand, ModeError, ModeEvent};
    let end = match command {
        Command::SendPayload(to, kind) => Some(Event::PayloadFailed(to, kind)),
        Command::Mode(ModeCommand::Enter(entry)) => {
            let failed = ModeEvent::Failed(entry.mode(), ModeError::Interrupted);
            Some(Event::Mode(failed))
        }
        _ => None,
    };
    [Event::InvalidCommand].into_iter().chain(end).collect()
}

// Cable discovery on SOP'.

/// Attach with a sink that never acknowledges, so no contract is made.
fn without_sink(port: Port, cable: Option<Cable>, ms: u64) -> (Session, Log) {
    port.sink_absent.set(true);
    port.plug_absent.set(cable.is_none());
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let log = serve(&mut s, Peers { cable, ..SINK }, ms);
    (s, log)
}

// 8.6.1.2.1 note (tVCONNStable), 6.1.3.2 step 1, Tables 6.2 and 6.33
#[test]
fn first_identity_request_waits_50_ms_after_vconn_and_is_exact() {
    let (_s, log) = without_sink(port_100w(), None, 300);
    let on = at(&log, "VCONN on", |op| *op == Op::Vconn(true));
    let asked = at(&log, "Discover Identity on SOP'", on_cable);
    assert!(
        asked - on >= 50,
        "plug asked {} ms after VCONN on",
        asked - on
    );
    assert_eq!(
        frames(&log, Sop::SopPrime)[0],
        [0x8f, 0x10, 0x01, 0xa8, 0x00, 0xff],
        "expected a PD 3.x header with B8 = B5 = 0 and SVDM 2.1"
    );
}

// 8.6.1.2.1, 7.31.12.4, Table 7.12: nDiscoverIdentityCount
#[test]
fn unanswered_identity_requests_before_a_contract_stop_at_20() {
    let (_s, log) = without_sink(port_100w(), None, 5_000);
    let asked = times(&log, on_cable);
    assert!(
        (2..=20).contains(&asked.len()),
        "expected retries, at most 20 in total, got {}",
        asked.len()
    );
    for pair in asked.windows(2) {
        assert!(
            pair[1] - pair[0] >= 40,
            "expected at least tDiscoverIdentity (40 ms) between {pair:?}"
        );
    }
    never(&log, "anything but Discover Identity on SOP'", |op| {
        on_cable(op) && !asks_identity(op)
    });
    never(&log, "Cable Reset for a missing GoodCRC", |op| {
        *op == Op::CableReset
    });
}

// 7.31.12.4: every tDiscoverIdentity in a contract, 20 in total, then silence
#[test]
fn identity_requests_go_on_in_the_contract_until_20_were_unanswered() {
    let port = Port::default();
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    let log = serve(&mut s, SINK, 3_000);
    no_reset(&log);
    let contract = at(&log, "a contract", contracted);
    let asked = times(&log, on_cable);
    assert_eq!(asked.len(), 20, "expected exactly 20 requests: {asked:?}");
    let mut later = asked.clone();
    later.retain(|at| *at > contract + 50);
    assert!(later.len() > 2, "expected requests in the contract");
    for pair in later.windows(2) {
        assert!(
            (40..=50).contains(&(pair[1] - pair[0])),
            "expected one request every 40 to 50 ms, got {pair:?}"
        );
    }
}

// 7.31.12.4: no further SOP'/SOP'' messages until Detach or Hard Reset
#[test]
fn a_plug_that_never_answered_is_not_addressed_again_before_a_hard_reset() {
    let port = Port::default();
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    serve(&mut s, SINK, 2_500);
    s.plug_absent.set(false);
    refused(&mut s, Command::Query(Query::CableIdentity));

    s.hard_reset();
    let log = serve(&mut s, SINK.with(CABLE_3A), 3_000);
    let on = at(&log, "VCONN on after the Hard Reset", |op| {
        *op == Op::Vconn(true)
    });
    let asked = at(&log, "a new Discover Identity", asks_identity);
    assert!(
        asked - on >= 50,
        "plug asked {} ms after VCONN on",
        asked - on
    );
}

// 8.6.1.2.1, 9.2.26.2.5 note 2: SourceCapabilityTimer keeps running
#[test]
fn cable_discovery_never_delays_source_capabilities() {
    // No plug at all, then one that acknowledges but never replies.
    for plug_absent in [true, false] {
        let port = port_100w();
        port.sink_absent.set(true);
        port.plug_absent.set(plug_absent);
        let mut s = Session::new(port, config_100w(CableConnection::Marked));
        let log = serve(&mut s, SINK, 3_000);
        let good = at(&log, "VBUS in range", |op| *op == Op::Settled);
        let sent = times(&log, to_sink(Data(SOURCE_CAPABILITIES)));
        assert!(
            sent[0] - good <= 250,
            "first Source_Capabilities {} ms after VBUS, limit is 250 ms",
            sent[0] - good
        );
        for pair in sent.windows(2) {
            assert!(
                (100..=200).contains(&(pair[1] - pair[0])),
                "expected tTypeCSendSourceCap (100 to 200 ms), got {pair:?}, \
                 plug_absent: {plug_absent}"
            );
        }
    }
}

// 8.6.1.2.1: a missing SOP' GoodCRC is no fault; 9.2.26.2.3 needs a known plug
#[test]
fn missing_plug_causes_no_soft_reset_and_no_sync_event() {
    let port = Port::default();
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    let log = serve(&mut s, SINK, 2_500);
    no_reset(&log);
    never(&log, "CableSyncFailed", |op| {
        matches!(op, Op::Event(Event::CableSyncFailed(..)))
    });
}

// 8.6, Table 8.1: NAK means not to retry; without a rating the limit is 3 A
#[test]
fn nak_ends_cable_discovery_at_3_a() {
    let port = port_100w();
    port.sink_absent.set(true);
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let mut log = serve_until(&mut s, SINK, 400, "Discover Identity", asks_identity);
    s.plug(VDM, &[IDENTITY_NAK]);
    log.extend(serve(&mut s, SINK, 1_500));
    assert_eq!(times(&log, on_cable).len(), 1, "expected no retry: {log:?}");
    for offer in offers(&log) {
        assert!(offered_ma(&offer) <= 3_000, "offered {offer:?} after a NAK");
    }
}

// 7.31.11.4 (tVDMBusy), 6.1.3.2: BUSY is an answer from a PD capable plug
#[test]
fn busy_plug_is_asked_again_after_50_ms() {
    let port = port_100w();
    port.sink_absent.set(true);
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let log = serve_until(&mut s, SINK, 400, "Discover Identity", asks_identity);
    let first = at(&log, "Discover Identity", asks_identity);
    s.plug(VDM, &[IDENTITY_BUSY]);
    let log = serve(&mut s, SINK.with(CABLE_5A), 1_000);
    let again = at(&log, "a second Discover Identity", asks_identity);
    assert!(
        again - first >= 50,
        "retried {} ms after BUSY, tVDMBusy is 50 ms",
        again - first
    );
    let last = offers(&log).pop().unwrap();
    assert_eq!(offered_ma(&last), 5_000, "expected 5 A after the ACK");
}

// 8.6.1.2.2, Tables 6.45, 6.47 and 6.54
#[test]
fn offer_exceeds_3_a_only_after_a_5_a_cable_answered() {
    let raw = |header, vdos| Cable { header, vdos };
    let cases = [
        ("passive 3 A", CABLE_3A, 3_000),
        ("passive 5 A", CABLE_5A, 5_000),
        ("passive 5 A EPR", CABLE_EPR, 5_000),
        ("current 00b", raw(PASSIVE, &[0x0008_2000]), 3_000),
        ("current 11b", raw(PASSIVE, &[0x0008_2060]), 3_000),
        ("active 5 A", CABLE_ACTIVE, 5_000),
        ("active 3 A", raw(ACTIVE, &[0x0068_3830, 0]), 3_000),
        ("VPD", raw(VPD, &[0]), 3_000),
    ];
    for (name, cable, limit) in cases {
        let (_s, log) = without_sink(port_100w(), Some(cable), 800);
        let asked = at(&log, "Discover Identity", asks_identity);
        let sent = times(&log, to_sink(Data(SOURCE_CAPABILITIES)));
        for (offer, sent) in offers(&log).iter().zip(sent) {
            let limit = if sent < asked { 3_000 } else { limit };
            if sent != asked {
                assert_eq!(offered_ma(offer), limit, "{name}, offer at {sent} ms");
            }
        }
    }
}

// 6.1.3.2 and 8.6.1.2.1: an optional fallback that this source provides
#[test]
fn plug_that_ignores_revision_3_is_asked_in_revision_2() {
    let port = port_100w();
    port.sink_absent.set(true);
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let old = |op: &Op| asks_identity(op) && matches!(op, Op::Tx(_, f) if f[0] >> 6 == 0b01);
    let log = serve_until(&mut s, SINK, 3_000, "a PD 2.0 request", old);
    assert!(
        times(&log, on_cable).len() <= 20,
        "both revisions share one count"
    );
    let request = frames(&log, Sop::SopPrime).pop().unwrap();
    assert_eq!(
        plain(&request),
        [0x4f, 0x10, 0x01, 0x80, 0x00, 0xff],
        "expected revision 2 and SVDM 1.0"
    );
    // Passive cable, 5 A, SVDM 1.0 layout (Table 6.46).
    let mut ack = header(VDM, 0b01, 0, 5, false);
    ack[1] |= 1;
    let objects = [0xff00_8041u32, 0x1800_1234, 0, 0, 0x0008_2050];
    ack.extend(objects.iter().flat_map(|o| o.to_le_bytes()));
    s.raw(Sop::SopPrime, &ack);
    let log = serve(&mut s, SINK, 500);
    let last = offers(&log).pop().unwrap();
    assert_eq!(
        offered_ma(&last),
        5_000,
        "expected the PD 2.0 rating to count"
    );
}

// 8.6.1.2.2: discovery can finish after the first contract
#[test]
fn a_5_a_cable_found_in_the_contract_leads_to_a_new_offer() {
    let port = port_100w();
    port.plug_absent.set(true);
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let peers = SINK.with(CABLE_5A);
    let log = serve_until(&mut s, peers, 500, "a contract", contracted);
    for offer in offers(&log) {
        assert_eq!(offered_ma(&offer), 3_000, "cable is still unknown");
    }
    s.plug_absent.set(false);
    let log = serve(&mut s, peers, 2_200);
    no_reset(&log);
    let found = at(&log, "Discover Identity", asks_identity);
    let caps = to_sink(Data(SOURCE_CAPABILITIES));
    let sent = at(&log, "a new offer", &caps);
    assert!(sent - found <= 2_000, "new offer after {} ms", sent - found);
    announced(&log, "the new offer", &caps);
    assert_eq!(offered_ma(&offers(&log)[0]), 5_000);
    at(&log, "a new contract", contracted);
}

// USB-C via 4.1.6: VCONN is for a cable with Ra; 8.6.1.2.2 for the limits
#[test]
fn unmarked_and_captive_cables_get_no_vconn_and_no_messages() {
    let captive = |ma| CableConnection::Captive {
        max_current: Ma(ma),
        epr: false,
    };
    for (cable, limit) in [
        (CableConnection::Unmarked, 3_000),
        (captive(3_000), 3_000),
        (captive(5_000), 5_000),
    ] {
        let mut s = Session::new(port_100w(), config_100w(cable));
        let log = serve(&mut s, SINK, 1_500);
        at(&log, "a contract", contracted);
        never(&log, "VCONN or a cable message", |op| {
            on_cable(op) || *op == Op::Vconn(true)
        });
        assert_eq!(offered_ma(&offers(&log)[0]), limit, "for {cable:?}");
        refused(&mut s, Command::Query(Query::CableIdentity));
    }
}

// 5.2.2, 7.31.13.1: Rp covers SOP' traffic in a contract as well
#[test]
fn cable_messages_in_a_contract_are_announced_with_sink_tx_ng() {
    let port = Port::default();
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    let mut log = serve_until(&mut s, SINK, 500, "a contract", contracted);
    log.extend(serve(&mut s, SINK, 2_500));
    let mut in_contract = false;
    let mut rp = None;
    let mut seen = 0;
    for (at, op) in &log {
        match op {
            Op::Rp(new) => rp = Some((*at, *new)),
            op if contracted(op) => in_contract = true,
            op if in_contract && on_cable(op) => {
                assert!(
                    matches!(rp, Some((set, Rp::SinkTxNg)) if at - set >= 16),
                    "SOP' message at {at} ms, last Rp was {rp:?}"
                );
                seen += 1;
            }
            _ => {}
        }
    }
    assert!(seen > 0, "expected SOP' messages in the contract");
    assert!(
        matches!(rp, Some((_, Rp::SinkTxOk))),
        "expected SinkTxOk after the last AMS, got {rp:?}"
    );
}

// Table 6.1: a PD 2.0 sink makes the cable traffic PD 2.0; 5.2.2: no Rp use
#[test]
fn cable_traffic_in_a_pd2_contract_uses_revision_2_without_rp() {
    let port = Port::default();
    port.revision.set(0b01);
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    serve_until(&mut s, SINK, 500, "a contract", contracted);
    let log = serve(&mut s, SINK, 300);
    let requests = frames(&log, Sop::SopPrime);
    assert!(!requests.is_empty(), "expected discovery to go on");
    for request in requests {
        assert_eq!(request[0] >> 6, 0b01, "revision in {request:?}");
    }
    never(&log, "SinkTxNg in PD 2.0", |op| *op == Op::Rp(Rp::SinkTxNg));
}

// Table 6.1: that goes for the Soft_Reset after a VCONN_Swap as well
#[test]
fn soft_reset_of_a_plug_in_a_pd2_contract_uses_revision_2() {
    let port = Port::default();
    port.revision.set(0b01);
    let mut s = settled(port, marked(), SINK.with(CABLE_3A));
    give_vconn(&mut s);
    s.advance(200);
    s.command(Command::SwapVconn);
    s.until(60, to_sink(Control(VCONN_SWAP)));
    s.control(ACCEPT);
    s.until(30, to_sink(Control(PS_RDY)));
    s.command(Command::Query(Query::CableIdentity));
    s.until(100, to_plug(Control(SOFT_RESET)));
    let sent = frames(&s.take_log(), Sop::SopPrime);
    assert_eq!(sent[0][0] >> 6, 0b01, "revision in {:?}", sent[0]);
}

// 9.2.26.2.3: no GoodCRC from a known plug, then none to Soft_Reset either
#[test]
fn lost_plug_gets_soft_reset_then_cable_reset_and_the_sink_none() {
    let mut s = cabled(CABLE_3A);
    s.plug_absent.set(true);
    let mut log = issue(&mut s, Query::CableManufacturerInfo);
    s.advance(100);
    log.extend(s.take_log());
    assert_eq!(
        frames(&log, Sop::SopPrime)[1..],
        [[0x8d, 0x00]],
        "expected one Soft_Reset on SOP' with MessageID 0 after the query"
    );
    in_order(
        &log,
        &[
            ("Soft_Reset", &to_plug(Control(SOFT_RESET))),
            ("CableSyncFailed", &|op| {
                *op == Op::Event(Event::CableSyncFailed(
                    CablePlug::Near,
                    CableSyncError::NoGoodCrc,
                ))
            }),
            ("Cable Reset", &|op| *op == Op::CableReset),
        ],
    );
    never(&log, "any traffic or reset on SOP", |op| {
        matches!(op, Op::Tx(Sop::Sop, _) | Op::HardReset)
    });
    still_ready(&mut s);
}

// 9.2.26.2.3.1: SenderResponseTimer (27 to 50 ms) for the Accept
#[test]
fn plug_that_does_not_accept_a_soft_reset_gets_a_cable_reset() {
    let mut s = cabled(CABLE_3A);
    ask(&mut s, Query::CableManufacturerInfo);
    s.plug(PS_RDY, &[]); // a protocol error on SOP'
    let soft = s.until(15, to_plug(Control(SOFT_RESET)));
    let reset = s.until(60, |op| *op == Op::CableReset);
    assert!(
        (27..=50).contains(&(reset - soft)),
        "Cable Reset {} ms after Soft_Reset",
        reset - soft
    );
    let log = s.take_log();
    at(&log, "CableSyncFailed", |op| {
        *op == Op::Event(Event::CableSyncFailed(
            CablePlug::Near,
            CableSyncError::NoAccept,
        ))
    });
    never(&log, "any traffic or reset on SOP", |op| {
        matches!(op, Op::Tx(Sop::Sop, _) | Op::HardReset)
    });
    still_ready(&mut s);
}

// 9.2.26.2.3.1: Accept ends the recovery; Table 7.1: reset on the same SOP*
#[test]
fn protocol_error_on_sop_prime_is_repaired_by_soft_reset_on_sop_prime() {
    let mut s = cabled(CABLE_3A);
    ask(&mut s, Query::CableManufacturerInfo);
    s.plug(PS_RDY, &[]);
    s.until(15, to_plug(Control(SOFT_RESET)));
    s.plug_id.set(0);
    s.plug(ACCEPT, &[]);
    s.advance(100);
    let log = s.take_log();
    never(&log, "Cable Reset, sync failure or SOP traffic", |op| {
        matches!(
            op,
            Op::CableReset
                | Op::HardReset
                | Op::Event(Event::CableSyncFailed(..))
                | Op::Tx(Sop::Sop, _)
        )
    });
    // MessageIDs restarted: Soft_Reset had 0, the next message has 1.
    s.command(Command::Query(Query::CableIdentity));
    s.until(60, on_cable);
    assert_eq!(
        frames(&s.take_log(), Sop::SopPrime),
        [[0x8f, 0x12, 0x01, 0xa8, 0x00, 0xff]]
    );
}

// Table 7.5: the plug may leave a query without a reply; that is no fault
#[test]
fn silent_plug_only_times_out_the_query() {
    let mut s = cabled(CABLE_3A);
    let (sent, _) = ask(&mut s, Query::CableManufacturerInfo);
    let ended = s.until(60, |op| *op == Op::Event(Event::QueryTimeout));
    assert!(
        (27..=50).contains(&(ended - sent)),
        "QueryTimeout after {} ms, tSenderResponse is 27 to 50 ms",
        ended - sent
    );
    s.advance(100);
    no_reset(&s.take_log());
}

// 7.1.4: a DFP Shall only generate Cable Reset within an Explicit Contract
#[test]
fn no_cable_reset_before_the_first_contract() {
    let port = Port::default();
    port.sink_absent.set(true);
    let mut s = Session::new(port, marked());
    serve_until(&mut s, SINK, 400, "Discover Identity", asks_identity);
    s.plug(PS_RDY, &[]); // a protocol error on SOP'
    let log = serve(&mut s, SINK, 1_000);
    never(&log, "a reset of cable or sink", |op| {
        matches!(op, Op::CableReset | Op::HardReset)
    });
    assert!(!offers(&log).is_empty(), "expected further offers");
}

// 6.4.12.3.10, 7.22, 7.25, Table 6.61, Table 7.5
#[test]
fn cable_queries_address_the_right_plug() {
    let mut s = cabled(CABLE_ACTIVE);

    let (_, frame) = ask(&mut s, Query::CableIdentity);
    assert_eq!(frame, cable_frame(VDM, &[IDENTITY_REQ]));
    s.plug(VDM, &CABLE_ACTIVE.ack());
    let Reply::CableIdentity(identity) = reply(&mut s) else {
        panic!("expected CableIdentity")
    };
    assert_eq!(identity.max_current(), Some(Ma(5_000)));
    assert_eq!(identity.epr_capable(), Some(true));

    let (_, frame) = ask(&mut s, Query::CableManufacturerInfo);
    assert_eq!(frame, [0x86, 0x90, 2, 0x80, 0, 0]);
    near_block(&s, MANUFACTURER_INFO, &[1, 0, 4, 0, b'A', 0]);
    let Reply::CableManufacturerInfo(info) = reply(&mut s) else {
        panic!("expected CableManufacturerInfo")
    };
    assert_eq!((info.vid, info.pid, info.name()), (1, 4, &b"A"[..]));

    let (_, frame) = ask(&mut s, Query::CableRevision);
    assert_eq!(frame, cable_frame(GET_REVISION, &[]));
    s.plug(REVISION, &[0x3310_0000]);
    assert_eq!(reply(&mut s), Reply::CableRevision(Revision::R3_3_V1_0));

    let (_, frame) = ask(&mut s, Query::CableStatus(CablePlug::Near));
    assert_eq!(frame, cable_frame(GET_STATUS, &[]));
    near_block(&s, STATUS, &[40, 0]);
    let Reply::CableStatus(CablePlug::Near, status) = reply(&mut s) else {
        panic!("expected the status of the near plug")
    };
    assert_eq!(status.internal_temp_c, Some(40));
}

// 6.5.3.2 (Table 6.61), 6.1.3.2: the far plug answers on SOP''
#[test]
fn far_plug_status_is_read_on_sop_double_prime() {
    let mut s = cabled(CABLE_ACTIVE);
    s.command(Command::Query(Query::CableStatus(CablePlug::Far)));
    let id = Cell::new(0);
    let mut log = Log::new();
    for _ in 0..200 {
        s.advance(1);
        for (time, op) in s.take_log() {
            if let Op::Tx(Sop::SopDoublePrime, frame) = &op {
                match msg(frame) {
                    // Soft_Reset synchronizes the counters of this plug.
                    Control(SOFT_RESET) => {
                        s.raw(Sop::SopDoublePrime, &[0x80 | ACCEPT, 0x01]);
                        id.set(1);
                    }
                    Control(GET_STATUS) => {
                        plug_block(&s, Sop::SopDoublePrime, id.get(), STATUS, &[50, 0]);
                    }
                    other => panic!("unexpected {other:?} on SOP''"),
                }
            }
            log.push((time, op));
        }
    }
    never(&log, "SOP' or SOP traffic", |op| {
        matches!(op, Op::Tx(Sop::SopPrime | Sop::Sop, _))
    });
    assert!(
        matches!(events(&log)[..],
            [Event::Reply(Reply::CableStatus(CablePlug::Far, status))]
                if status.internal_temp_c == Some(50)),
        "expected the status of the far plug, got {log:#?}"
    );
}

// VCONN_Swap.

/// The sink takes over VCONN. Returns when the source stopped supplying it.
#[track_caller]
fn give_vconn(s: &mut Session) -> u64 {
    s.take_log();
    s.control(VCONN_SWAP);
    s.until(15, to_sink(Control(ACCEPT)));
    s.control(PS_RDY);
    s.until(25, |op| *op == Op::Vconn(false))
}

/// The sink takes VCONN and does not give it back.
#[track_caller]
fn keep_vconn(s: &mut Session, answer: u8) {
    give_vconn(s);
    s.until(150, to_sink(Control(VCONN_SWAP)));
    s.control(answer);
    s.advance(20);
    s.take_log();
}

/// Start the source's own VCONN_Swap and return when it was sent.
#[track_caller]
fn own_swap(s: &mut Session) -> u64 {
    s.take_log();
    s.command(Command::SwapVconn);
    let swap = to_sink(Control(VCONN_SWAP));
    let sent = s.until(60, &swap);
    announced(&s.take_log(), "VCONN_Swap", &swap);
    sent
}

// 7.13, 9.2.21.5, 9.2.21.6: make before break, off within tVconnSourceOff
#[test]
fn vconn_source_accepts_a_swap_and_stays_on_until_ps_rdy() {
    for revision in [0b10, 0b01] {
        let port = Port::default();
        port.revision.set(revision);
        let mut s = settled(port, marked(), SINK.with(CABLE_3A));
        s.control(VCONN_SWAP);
        assert_eq!(
            answer(&mut s),
            source_frame(ACCEPT, revision, 0, &[]),
            "the VCONN Source Shall Not reject, and Wait needs a sink of R3.2 V1.1"
        );
        s.advance(70);
        never(&s.take_log(), "VCONN off before PS_RDY", |op| {
            matches!(op, Op::Vconn(_))
        });
        s.control(PS_RDY);
        s.advance(25);
        let log = s.take_log();
        at(&log, "VCONN off within 25 ms", |op| *op == Op::Vconn(false));
        assert_eq!(events(&log), [Event::VconnSource(false)]);
        assert!(frames(&log, Sop::Sop).is_empty(), "PS_RDY has no reply");
    }
}

// 7.13: the VCONN Source is the initial Source even if VCONN is off
#[test]
fn swap_without_a_marked_cable_is_not_rejected() {
    let mut s = contract();
    s.control(VCONN_SWAP);
    let reply = answer(&mut s);
    assert!(
        matches!(msg(&reply), Control(ACCEPT | NOT_SUPPORTED)),
        "the VCONN Source Shall Not send Reject, got {reply:?}"
    );
}

// 9.2.21.5, tVconnSourceTimeout 100 to 200 ms
#[test]
fn swap_without_ps_rdy_ends_in_a_hard_reset() {
    let mut s = cabled(CABLE_3A);
    s.control(VCONN_SWAP);
    let accepted = s.until(15, to_sink(Control(ACCEPT)));
    let reset = s.until(300, |op| *op == Op::HardReset);
    assert!(
        (100..=215).contains(&(reset - accepted)),
        "Hard Reset {} ms after Accept",
        reset - accepted
    );
}

// 7.13, 9.2.21.7, 9.2.21.8: PS_RDY within tVconnSourceOn, after VCONN is on
#[test]
fn sink_can_hand_vconn_back() {
    let mut s = cabled(CABLE_3A);
    give_vconn(&mut s);
    s.advance(120);
    s.take_log();
    s.control(VCONN_SWAP);
    s.advance(85);
    let log = s.take_log();
    let accepted = at(&log, "Accept", to_sink(Control(ACCEPT)));
    let ready = at(&log, "PS_RDY", to_sink(Control(PS_RDY)));
    assert!(
        ready - accepted <= 50,
        "PS_RDY {} ms after Accept",
        ready - accepted
    );
    in_order(
        &log,
        &[
            ("Accept", &to_sink(Control(ACCEPT))),
            ("VCONN on", &|op| *op == Op::Vconn(true)),
            ("PS_RDY", &to_sink(Control(PS_RDY))),
            ("VconnSource(true)", &|op| {
                *op == Op::Event(Event::VconnSource(true))
            }),
        ],
    );
}

// 7.1.1, 8.6.1.2.1 note, 6.1.3.2: the new VCONN Source resets the plug first
#[test]
fn plug_is_soft_reset_before_other_messages_after_taking_vconn_back() {
    let mut s = cabled(CABLE_3A);
    give_vconn(&mut s);
    s.advance(150);
    s.take_log();
    let peers = SINK.with(CABLE_3A);
    s.command(Command::SwapVconn);
    let log = serve(&mut s, peers, 200);
    at(&log, "VconnSource(true)", |op| {
        *op == Op::Event(Event::VconnSource(true))
    });
    let mut log = log;
    s.command(Command::Query(Query::CableIdentity));
    log.extend(serve(&mut s, peers, 200));
    let sent = frames(&log, Sop::SopPrime);
    assert_eq!(
        sent[0],
        [0x8d, 0x00],
        "expected Soft_Reset with the highest revision and MessageID 0"
    );
    at(&log, "Discover Identity after the reset", asks_identity);
    assert!(
        matches!(
            events(&log).last(),
            Some(Event::Reply(Reply::CableIdentity(_)))
        ),
        "expected a CableIdentity reply in {log:#?}"
    );
}

// 7.13: only the VCONN Source may talk to the plug
#[test]
fn plug_is_not_addressed_while_the_sink_supplies_vconn() {
    let mut s = cabled(CABLE_3A);
    give_vconn(&mut s);
    refused(&mut s, Command::Query(Query::CableIdentity));
}

// 8.6.1.2.1: discovery only goes on while the port is VCONN Source
#[test]
fn losing_vconn_stops_cable_discovery() {
    let port = Port::default();
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    serve_until(&mut s, SINK, 500, "a contract", contracted);
    serve_until(&mut s, SINK, 100, "Discover Identity", asks_identity);
    give_vconn(&mut s);
    silent(&mut s, 500, "a message to the plug without VCONN");
}

// 8.6.1.2.1: and it starts again with VCONN, without another request
#[test]
fn taking_vconn_starts_cable_discovery() {
    let port = Port::default();
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    serve_until(&mut s, SINK, 500, "a contract", contracted);
    serve_until(&mut s, SINK, 100, "Discover Identity", asks_identity);
    give_vconn(&mut s);
    s.advance(150);
    s.plug_absent.set(false);
    own_swap(&mut s);
    s.control(NOT_SUPPORTED);
    s.until(200, to_plug(Control(SOFT_RESET)));
    s.plug(ACCEPT, &[]);
    s.until(100, asks_identity);
}

// 6.12.2: a plug that does not know structured VDMs has no identity
#[test]
fn a_plug_that_refuses_the_question_is_not_asked_again() {
    let mut s = Session::new(Port::default(), marked());
    serve_until(&mut s, SINK, 600, "Discover Identity", asks_identity);
    s.plug(NOT_SUPPORTED, &[]);
    let log = serve(&mut s, SINK, 900);
    never(&log, "Discover Identity", asks_identity);
    no_reset(&log);
}

// Tables 7.4 and 7.6: a sink-only partner may reject what it cannot tell
#[test]
fn epr_capabilities_can_be_rejected() {
    let mut s = before_epr();
    // A port that never sinks has no use for the other list.
    refused(&mut s, Command::Query(Query::EprSourceCapabilities));
    ask(&mut s, Query::EprSinkCapabilities);
    s.control(REJECT);
    s.advance(20);
    let log = s.take_log();
    assert_eq!(events(&log), [Event::Rejected]);
    no_reset(&log);
}

// 9.2.21.1: own swap while VCONN Source
#[test]
fn own_swap_gives_vconn_away_after_the_sinks_ps_rdy() {
    let mut s = cabled(CABLE_3A);
    own_swap(&mut s);
    s.control(ACCEPT);
    s.advance(60);
    never(&s.take_log(), "VCONN off before PS_RDY", |op| {
        matches!(op, Op::Vconn(_))
    });
    s.control(PS_RDY);
    s.advance(25);
    let log = s.take_log();
    at(&log, "VCONN off within 25 ms", |op| *op == Op::Vconn(false));
    assert_eq!(events(&log), [Event::VconnSource(false)]);
    no_reset(&log);
}

// 9.2.21.5: tVconnSourceTimeout also applies to the initiator
#[test]
fn own_swap_without_the_sinks_ps_rdy_ends_in_a_hard_reset() {
    let mut s = cabled(CABLE_3A);
    own_swap(&mut s);
    s.control(ACCEPT);
    s.poll();
    let accepted = embassy_time::Instant::now().as_millis();
    let reset = s.until(300, |op| *op == Op::HardReset);
    assert!(
        (100..=215).contains(&(reset - accepted)),
        "Hard Reset {} ms after Accept",
        reset - accepted
    );
}

// 9.2.21.1, 7.13: every refusal leaves VCONN and the contract as they are
#[test]
fn refused_own_swap_changes_nothing() {
    for (answer, event) in [
        (REJECT, Event::Rejected),
        (WAIT, Event::Wait),
        (NOT_SUPPORTED, Event::NotSupported),
    ] {
        let mut s = cabled(CABLE_3A);
        own_swap(&mut s);
        s.control(answer);
        s.advance(250);
        let log = s.take_log();
        no_reset(&log);
        never(&log, "a VCONN change", |op| matches!(op, Op::Vconn(_)));
        assert_eq!(events(&log), [event]);
        still_ready(&mut s);
    }
}

// 9.2.21.1: SenderResponseTimer returns to Ready without a reset
#[test]
fn unanswered_own_swap_returns_to_ready() {
    let mut s = cabled(CABLE_3A);
    own_swap(&mut s);
    s.advance(250);
    let log = s.take_log();
    no_reset(&log);
    never(&log, "a VCONN change", |op| matches!(op, Op::Vconn(_)));
    still_ready(&mut s);
}

// 7.13: Not_Supported to a port that is not VCONN Source makes it the source
#[test]
fn not_supported_makes_the_requester_vconn_source() {
    let mut s = cabled(CABLE_3A);
    give_vconn(&mut s);
    s.advance(150);
    own_swap(&mut s);
    s.control(NOT_SUPPORTED);
    s.advance(60);
    let log = s.take_log();
    no_reset(&log);
    in_order(
        &log,
        &[
            ("VCONN on", &|op| *op == Op::Vconn(true)),
            ("VconnSource", &|op| {
                *op == Op::Event(Event::VconnSource(true))
            }),
        ],
    );
    never(&log, "PS_RDY, as nothing was accepted", |op| {
        to_sink(Control(PS_RDY))(op)
    });
    // Now it is the source, so the same answer changes nothing.
    s.advance(100);
    own_swap(&mut s);
    s.control(NOT_SUPPORTED);
    s.advance(60);
    let log = s.take_log();
    never(&log, "a VCONN change", |op| matches!(op, Op::Vconn(_)));
    assert!(events(&log).contains(&Event::NotSupported));
}

// 7.31.4.3 (tVconnSwapDelayDFP)
#[test]
fn own_swap_waits_100_ms_after_losing_vconn() {
    let mut s = cabled(CABLE_3A);
    let lost = give_vconn(&mut s);
    s.command(Command::SwapVconn);
    s.advance(300);
    for sent in times(&s.take_log(), to_sink(Control(VCONN_SWAP))) {
        assert!(
            sent - lost >= 100,
            "VCONN_Swap {} ms after losing VCONN",
            sent - lost
        );
    }
}

// 7.31.4.4 (tVconnSwapDelayUFP)
#[test]
fn a_ufp_waits_500_ms_after_losing_vconn() {
    let mut s = cabled(CABLE_ACTIVE);
    become_ufp(&mut s);
    give_vconn(&mut s);
    s.advance(430);
    refused(&mut s, Command::SwapVconn);
    s.advance(15);
    own_swap(&mut s);
    drop(s);
    // An EPR source wants VCONN back to discover the plug.
    let mut s = ufp_before_epr_with_unknown_cable();
    let lost = give_vconn(&mut s);
    let sent = s.until(700, to_sink(Control(VCONN_SWAP)));
    assert!(
        (500..=550).contains(&(sent - lost)),
        "VCONN_Swap {} ms after losing VCONN",
        sent - lost
    );
}

/// The sink wants to enter EPR Mode before a UFP may ask for VCONN again. The
/// 500 ms do not fit into tEnterEPR.
#[test]
fn epr_entry_does_not_shorten_the_wait_for_vconn() {
    let mut s = ufp_before_epr_with_unknown_cable();
    give_vconn(&mut s);
    s.advance(20);
    let log = fails_to_enter(&mut s, EPR, 2, EnterFailure::VconnSourceFailed);
    never(&log, "VCONN_Swap", to_sink(Control(VCONN_SWAP)));
    no_reset(&log);
    drop(s);
    // The wait would end in time for the swap, but not for the plug's answer, at
    // least if the sink and the driver use the time they have.
    for gone in [110, 250] {
        let mut s = ufp_before_epr_with_unknown_cable();
        give_vconn(&mut s);
        s.plug_absent.set(false);
        s.advance(gone);
        let peers = EPR.with(CABLE_EPR);
        let log = fails_to_enter(&mut s, peers, 2, EnterFailure::VconnSourceFailed);
        never(&log, "VCONN_Swap", to_sink(Control(VCONN_SWAP)));
    }
    // It would just fit, but then everybody takes too long. The plug was never
    // asked, so it is not to blame.
    let mut s = ufp_before_epr_with_unknown_cable();
    give_vconn(&mut s);
    s.plug_absent.set(false);
    s.vconn_ms.set(49);
    s.advance(260);
    s.take_log();
    s.data(EPR_MODE, &[ENTER]);
    s.until(260, to_sink(Control(VCONN_SWAP)));
    s.advance(26);
    s.control(ACCEPT);
    let reason = EnterFailure::VconnSourceFailed;
    s.until(200, |op| *op == Op::Event(Event::EnterFailed(reason)));
    never(&s.take_log(), "Discover Identity", asks_identity);
}

// 7.4.5: the VCONN_Swap of an EPR entry is the same AMS as the one before
#[test]
fn epr_entry_does_not_repeat_a_refused_vconn_swap_at_once() {
    let mut s = before_epr_with_unknown_cable();
    keep_vconn(&mut s, REJECT);
    s.advance(300);
    own_swap(&mut s);
    s.control(WAIT);
    s.poll();
    let refused = embassy_time::Instant::now().as_millis();
    s.data(EPR_MODE, &[ENTER]);
    let sent = s.until(300, to_sink(Control(VCONN_SWAP)));
    assert!(sent - refused >= 100, "{} ms", sent - refused);
}

// 9.2.5.1.1: a message without GoodCRC is a protocol error, not a Hard Reset
#[test]
fn a_lost_ps_rdy_after_a_vconn_swap_is_a_soft_reset() {
    for displaced in [false, true] {
        let mut s = cabled(CABLE_3A);
        give_vconn(&mut s);
        s.advance(120);
        s.take_log();
        let error = if displaced {
            TxError::Discarded
        } else {
            TxError::NoGoodCrc
        };
        s.fail.borrow_mut().push((Sop::Sop, PS_RDY, error));
        s.control(VCONN_SWAP);
        if displaced {
            // The sink has given up, and its Soft_Reset came first.
            s.sink_id.set(0);
            s.control(SOFT_RESET);
        }
        s.advance(30);
        let log = s.take_log();
        never(&log, "a Hard Reset", |op| *op == Op::HardReset);
        let sent: Vec<_> = frames(&log, Sop::Sop).iter().map(|f| msg(f)).collect();
        let last = if displaced { ACCEPT } else { SOFT_RESET };
        assert_eq!(sent[..3], [ACCEPT, PS_RDY, last].map(Control));
        // VCONN stays: the sink may have switched its own off.
        never(&log, "VCONN off", |op| *op == Op::Vconn(false));
        assert!(events(&log).contains(&Event::VconnSource(true)));
    }
}

// 7.31.18.4: an EPR source has two seconds to discover the plug, whatever gets
// lost on the way
#[test]
fn a_lost_ps_rdy_does_not_stop_the_search_for_the_plug() {
    for own in [true, false] {
        let mut s = before_epr_with_unknown_cable();
        if own {
            give_vconn(&mut s);
            s.until(150, to_sink(Control(VCONN_SWAP)));
        } else {
            keep_vconn(&mut s, REJECT);
            s.advance(100);
        }
        s.plug_absent.set(false);
        let lost = (Sop::Sop, PS_RDY, TxError::NoGoodCrc);
        s.fail.borrow_mut().push(lost);
        s.take_log();
        s.control(if own { ACCEPT } else { VCONN_SWAP });
        let log = serve(&mut s, EPR.with(CABLE_EPR), 1_000);
        at(&log, "Soft_Reset", to_sink(Control(SOFT_RESET)));
        at(&log, "Discover Identity", asks_identity);
        enter(&mut s, EPR.with(CABLE_EPR));
    }
}

// 7.31.18.4: one swap that fails is no reason to give up the plug
#[test]
fn an_epr_source_asks_for_vconn_again_after_a_failed_swap() {
    for case in [
        "silence",
        "protocol error",
        "no GoodCRC",
        "displaced",
        "rejected",
        "never",
    ] {
        let mut s = before_epr_with_unknown_cable();
        s.plug_absent.set(false);
        let peers = EPR.with(CABLE_EPR);
        let error = match case {
            "no GoodCRC" => Some(TxError::NoGoodCrc),
            "displaced" => Some(TxError::Discarded),
            _ => None,
        };
        let lost = error.map(|error| (Sop::Sop, VCONN_SWAP, error));
        s.fail.borrow_mut().extend(lost);
        give_vconn(&mut s);
        s.until(150, to_sink(Control(VCONN_SWAP)));
        match case {
            "protocol error" => s.control(GET_REVISION),
            "rejected" => s.control(REJECT),
            _ => {}
        }
        if case == "never" {
            // It does not go on for ever.
            s.advance(5_000);
            let swaps = times(&s.take_log(), to_sink(Control(VCONN_SWAP)));
            assert_eq!(swaps.len(), 4);
            assert!(swaps.windows(2).all(|w| w[1] - w[0] >= 100));
            continue;
        }
        // From now on the sink does everything right.
        match case {
            "silence" | "displaced" => {
                s.advance(35);
                s.take_log();
            }
            "no GoodCRC" => {
                s.until(10, to_sink(Control(SOFT_RESET)));
                s.take_log();
                s.sink_id.set(0);
                s.control(ACCEPT);
            }
            _ => {}
        }
        let log = serve(&mut s, peers, 1_500);
        let asked = !times(&log, asks_identity).is_empty();
        assert_eq!(asked, case != "rejected", "{case}");
    }
}

/// An Accept without GoodCRC leaves VCONN where it is, so there is nothing to take
/// back. A swap would give it away.
#[test]
fn a_source_that_kept_vconn_does_not_ask_for_it() {
    let mut s = before_epr_with_unknown_cable();
    let lost = (Sop::Sop, ACCEPT, TxError::NoGoodCrc);
    s.fail.borrow_mut().push(lost);
    s.take_log();
    s.control(VCONN_SWAP);
    let log = serve(&mut s, EPR.with(CABLE_EPR), 1_500);
    at(&log, "Soft_Reset", to_sink(Control(SOFT_RESET)));
    never(&log, "VCONN_Swap", to_sink(Control(VCONN_SWAP)));
}

/// The first offer only waits for a plug that has VCONN.
#[test]
fn the_first_offer_does_not_wait_for_vconn_that_has_failed() {
    let port = Port::default();
    port.vconn_error.set(Some(TxError::Discarded));
    let mut s = Session::new(port, marked());
    let offer = s.until(300, to_sink(Data(SOURCE_CAPABILITIES)));
    let on = at(&s.take_log(), "VBUS", |op| *op == Op::VbusOn);
    assert!(offer - on <= 60, "{} ms", offer - on);
}

/// The sink takes VCONN before this port could bring it up.
#[test]
fn an_epr_source_takes_back_vconn_that_had_failed() {
    let port = port_140w();
    port.vconn_error.set(Some(TxError::Discarded));
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    serve_until(&mut s, EPR.with(CABLE_EPR), 500, "a contract", contracted);
    give_vconn(&mut s);
    let log = serve(&mut s, EPR.with(CABLE_EPR), 1_000);
    let swap = at(&log, "VCONN_Swap", to_sink(Control(VCONN_SWAP)));
    assert!(at(&log, "Discover Identity", asks_identity) > swap);
}

/// If VCONN fails in a swap, only a Hard Reset helps, and that cuts the power of the
/// sink. Once is enough.
#[test]
fn vconn_that_fails_in_a_swap_causes_one_hard_reset() {
    // It fails, or it takes too long.
    for slow in [false, true] {
        let mut s = before_epr_with_unknown_cable();
        give_vconn(&mut s);
        s.until(150, to_sink(Control(VCONN_SWAP)));
        if slow {
            s.vconn_ms.set(51);
        } else {
            s.vconn_error.set(Some(TxError::Discarded));
        }
        s.take_log();
        s.control(ACCEPT);
        s.advance(60);
        at(&s.take_log(), "Hard Reset", |op| *op == Op::HardReset);
        s.vconn_ms.set(0);
        let peers = EPR.with(CABLE_EPR);
        serve_until(&mut s, peers, 2_500, "a new contract", contracted);
        // VCONN comes back with VBUS, but the sink takes it once more.
        give_vconn(&mut s);
        let log = serve(&mut s, peers, 3_000);
        never(&log, "VCONN_Swap", to_sink(Control(VCONN_SWAP)));
        let log = fails_to_enter(&mut s, peers, 2, EnterFailure::VconnSourceFailed);
        never(&log, "VCONN_Swap", to_sink(Control(VCONN_SWAP)));
        // It does not take VCONN back either, except by command.
        s.control(VCONN_SWAP);
        s.until(15, to_sink(Control(REJECT)));
        own_swap(&mut s);
        s.control(ACCEPT);
        s.until(50, to_sink(Control(PS_RDY)));
        s.advance(200);
        // Now it has worked.
        give_vconn(&mut s);
        s.control(VCONN_SWAP);
        s.until(15, to_sink(Control(ACCEPT)));
    }
}

/// The source hears nothing while the driver works, and only in PD 3.x can it make
/// the sink wait.
#[test]
fn vconn_that_failed_stays_off_in_a_pd2_contract() {
    let port = Port::default();
    port.revision.set(0b01);
    port.vconn_error.set(Some(TxError::Discarded));
    let mut s = settled(port, marked(), SINK.with(CABLE_3A));
    s.take_log();
    let log = serve(&mut s, SINK, 5_000);
    never(&log, "VCONN", |op| matches!(op, Op::Vconn(_)));
}

// 7.1.3, 7.30.1.2: the port with Rp owes the cable VCONN
#[test]
fn vconn_that_failed_is_tried_again() {
    let failed = || {
        let port = port_140w();
        port.vconn_error.set(Some(TxError::Discarded));
        let mut s = Session::new(port, config_140w(CableConnection::Marked));
        serve_until(&mut s, EPR.with(CABLE_EPR), 500, "a contract", contracted);
        s.take_log();
        s
    };
    let mut s = failed();
    let log = serve(&mut s, EPR.with(CABLE_EPR), 1_200);
    let on = at(&log, "VCONN on", |op| *op == Op::Vconn(true));
    let asked = at(&log, "Discover Identity", asks_identity);
    assert!(asked - on >= 50, "tVCONNStable");
    assert!(events(&log).contains(&Event::VconnSource(true)));
    enter(&mut s, EPR.with(CABLE_EPR));
    drop(s);
    // The sink is in a hurry.
    enter(&mut failed(), EPR.with(CABLE_EPR));
    // It fails again, so nobody has asked the cable.
    let mut s = failed();
    s.vconn_error.set(Some(TxError::Discarded));
    let reason = EnterFailure::VconnSourceFailed;
    let log = fails_to_enter(&mut s, EPR.with(CABLE_EPR), 2, reason);
    never(&log, "Discover Identity", asks_identity);
}

/// VCONN did not come up at the start. Only VCONN_Swap or a power role swap
/// moves the role to the sink (§7.1.3), so the source answers as its owner.
#[test]
fn a_source_without_vconn_still_is_the_vconn_source() {
    let port = port_100w();
    port.vconn_error.set(Some(TxError::Discarded));
    let mut s = settled(
        port,
        config_100w(CableConnection::Marked),
        SINK.with(CABLE_5A),
    );
    s.take_log();
    s.control(VCONN_SWAP);
    s.until(15, to_sink(Control(ACCEPT)));
    s.advance(60);
    let log = s.take_log();
    never(&log, "VCONN on", |op| *op == Op::Vconn(true));
    never(&log, "PS_RDY", to_sink(Control(PS_RDY)));
    s.control(PS_RDY);
    s.advance(5);
    assert_eq!(events(&s.take_log()), [Event::VconnSource(false)]);
    still_ready(&mut s);
}

// 7.4.5, 7.31.4.2 (tAMSRepeat)
#[test]
fn refused_swap_is_not_repeated_within_100_ms() {
    for answer in [REJECT, WAIT, NOT_SUPPORTED] {
        let mut s = cabled(CABLE_3A);
        own_swap(&mut s);
        s.control(answer);
        s.poll();
        let answered = embassy_time::Instant::now().as_millis();
        s.command(Command::SwapVconn);
        s.advance(300);
        for sent in times(&s.take_log(), to_sink(Control(VCONN_SWAP))) {
            assert!(
                sent - answered >= 100,
                "VCONN_Swap repeated {} ms after {answer}",
                sent - answered
            );
        }
    }
}

// EPR Mode.

/// Objects of all EPR_Mode messages from the source.
fn epr_modes(log: &[(u64, Op)]) -> Vec<u32> {
    let mut frames = frames(log, Sop::Sop);
    frames.retain(|frame| msg(frame) == Data(EPR_MODE));
    frames.iter().flat_map(|frame| words(frame)).collect()
}

/// Enter EPR Mode where it must fail with `reason`, and stay in SPR.
#[track_caller]
fn fails_to_enter(s: &mut Session, peers: Peers, code: u32, reason: EnterFailure) -> Log {
    s.take_log();
    s.data(EPR_MODE, &[ENTER]);
    let failed = |op: &Op| *op == Op::Event(Event::EnterFailed(reason));
    // The sink gives up after tEnterEPR (450 to 550 ms) with a Soft_Reset.
    let mut log = serve_until(s, peers, 450, &format!("EnterFailed({reason:?})"), failed);
    log.extend(serve(s, peers, 100));
    assert_eq!(
        epr_modes(&log).last(),
        Some(&(ENTER_FAILED | code << 16)),
        "expected Enter Failed with reason {code:02x}h"
    );
    no_reset(&log);
    never(&log, "EPR_Source_Capabilities after a failure", |op| {
        to_sink(Extended(EPR_SOURCE_CAPABILITIES))(op)
    });
    still_ready(s);
    log
}

/// An EPR sink in its first contract while the plug has not answered yet.
/// Returns between two Discover Identity attempts.
fn before_epr_with_unknown_cable() -> Session {
    before_epr_with_silent_plug(true)
}

/// The same with a UFP as source. The plug has acknowledged the first question, so
/// the source knows that there is one.
fn ufp_before_epr_with_unknown_cable() -> Session {
    let mut s = before_epr_with_silent_plug(false);
    become_ufp(&mut s);
    s
}

fn before_epr_with_silent_plug(always: bool) -> Session {
    let port = port_140w();
    port.plug_absent.set(always);
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    if !always {
        s.until(400, asks_identity);
        s.plug_absent.set(true);
    }
    serve_until(&mut s, EPR, 500, "a contract", contracted);
    serve_until(&mut s, EPR, 100, "Discover Identity", asks_identity);
    s
}

// 7.30.1.2 steps 5, 10 to 12, 7.30.2, Table 6.28, tFirstSourceCap
#[test]
fn entry_is_acknowledged_then_succeeds_then_epr_capabilities_follow() {
    let mut s = before_epr();
    let log = enter(&mut s, EPR);
    let ack = at(&log, "Enter Acknowledged", epr_mode(ENTER_ACKNOWLEDGED));
    let success = at(&log, "Enter Succeeded", epr_mode(ENTER_SUCCEEDED));
    let caps = at(
        &log,
        "EPR_Source_Capabilities",
        to_sink(Extended(EPR_SOURCE_CAPABILITIES)),
    );
    assert_eq!(epr_modes(&log), [ENTER_ACKNOWLEDGED, ENTER_SUCCEEDED]);
    in_order(
        &log,
        &[
            ("Enter Acknowledged", &epr_mode(ENTER_ACKNOWLEDGED)),
            ("Enter Succeeded", &epr_mode(ENTER_SUCCEEDED)),
            (
                "EPR_Source_Capabilities",
                &to_sink(Extended(EPR_SOURCE_CAPABILITIES)),
            ),
        ],
    );
    let start = log[0].0;
    assert!(ack - start <= 15, "acknowledged after {} ms", ack - start);
    assert!(success - start < 450, "tEnterEPR of the sink is 450 ms");
    assert!(
        caps - success <= 250,
        "EPR_Source_Capabilities {} ms after success",
        caps - success
    );
    assert!(
        offers(&log).is_empty(),
        "no Source_Capabilities in EPR Mode"
    );
}

// 7.30.1.2 step 3
#[test]
fn entry_fails_with_03_if_the_rdo_was_not_epr_capable() {
    let peers = Peers {
        spr: fixed(1, 3_000),
        ..EPR
    };
    let mut s = settled(port_140w(), config_140w(CAPTIVE), peers);
    let log = fails_to_enter(&mut s, peers, 3, EnterFailure::RdoNotEprCapable);
    assert_eq!(epr_modes(&log).len(), 1, "expected no Enter Acknowledged");
}

// 7.30.1.2 step 4: the sink may try again later
#[test]
fn entry_fails_with_04_while_policy_is_not_ready_and_then_works() {
    let mut s = before_epr();
    s.epr_ready.set(false);
    let log = fails_to_enter(&mut s, EPR, 4, EnterFailure::SourceUnable);
    // A sink answers a failure that is not preceded by an acknowledgment with
    // a Soft_Reset, and never learns the reason (7.30.1.1 step 4c).
    assert_eq!(
        epr_modes(&log),
        [ENTER_ACKNOWLEDGED, ENTER_FAILED | 4 << 16]
    );
    s.epr_ready.set(true);
    enter(&mut s, EPR);
}

// 7.30.1.2 step 2; Table 7.4 also allows Not_Supported from a non-EPR port
#[test]
fn port_without_epr_refuses_entry() {
    let peers = Peers {
        spr: EPR.spr,
        ..SINK
    };
    let mut s = settled(Port::default(), config(), peers);
    s.data(EPR_MODE, &[ENTER]);
    let reply = answer(&mut s);
    let failed = source_frame(EPR_MODE, 0b10, 0, &[ENTER_FAILED | 5 << 16]);
    let not_supported = source_frame(NOT_SUPPORTED, 0b10, 0, &[]);
    assert!(
        reply == failed || reply == not_supported,
        "expected Enter Failed 05h or Not_Supported, got {reply:?}"
    );
    still_ready(&mut s);
}

// 7.30.1.2 step 10: EPR Capable, 50 V and 5 A are all required
#[test]
fn entry_fails_with_01_on_a_known_cable_that_is_not_epr_capable() {
    let raw = |vdos| Cable {
        header: PASSIVE,
        vdos,
    };
    for (name, cable) in [
        ("3 A cable", CABLE_3A),
        ("5 A cable without EPR", CABLE_5A),
        ("EPR bit but 20 V", raw(&[0x000a_2040])),
        ("EPR bit but 3 A", raw(&[0x000a_2620])),
        ("50 V and 5 A without EPR bit", raw(&[0x0008_2640])),
    ] {
        let peers = EPR.with(cable);
        let config = config_140w(CableConnection::Marked);
        let mut s = settled(port_140w(), config, peers);
        let log = fails_to_enter(&mut s, peers, 1, EnterFailure::CableNotEprCapable);
        assert_eq!(
            epr_modes(&log),
            [ENTER_ACKNOWLEDGED, ENTER_FAILED | 1 << 16],
            "{name}: Enter Acknowledged comes before the cable is judged"
        );
    }
}

// 7.30.1.2 steps 2 and 10: a cable without electronics cannot carry 28 V
#[test]
fn unmarked_cable_never_enters_epr() {
    let config = config_140w(CableConnection::Unmarked);
    let mut s = Session::new(port_140w(), config);
    let log = serve(&mut s, EPR, 900);
    let capable = words(&offers(&log)[0])[0] & 1 << 23 != 0;
    s.data(EPR_MODE, &[ENTER]);
    let log = serve(&mut s, EPR, 450);
    // 05h is the answer to a cleared EPR Capable bit in the PDO.
    let reason = if capable { 1 } else { 5 };
    assert_eq!(
        epr_modes(&log).last(),
        Some(&(ENTER_FAILED | reason << 16)),
        "with EPR Capable = {capable} in the offer"
    );
    no_reset(&log);
}

// 7.30.1.2 step 6a
#[test]
fn known_epr_cable_is_not_asked_again_during_entry() {
    let peers = EPR.with(CABLE_EPR);
    let config = config_140w(CableConnection::Marked);
    let mut s = settled(port_140w(), config, peers);
    let log = enter(&mut s, peers);
    never(&log, "a message to a known cable", on_cable);
}

// 7.30.1.2 steps 6b, 9 and 10
#[test]
fn unknown_cable_is_discovered_during_entry() {
    let mut s = before_epr_with_unknown_cable();
    s.plug_absent.set(false);
    s.data(EPR_MODE, &[ENTER]);
    let peers = EPR.with(CABLE_EPR);
    let log = serve_until(
        &mut s,
        peers,
        450,
        "Enter Succeeded",
        epr_mode(ENTER_SUCCEEDED),
    );
    in_order(
        &log,
        &[
            ("Enter Acknowledged", &epr_mode(ENTER_ACKNOWLEDGED)),
            ("Discover Identity", &asks_identity),
            ("Enter Succeeded", &epr_mode(ENTER_SUCCEEDED)),
        ],
    );
    no_reset(&log);
}

// 7.30.1.2 step 10b, tEnterEPR: the failure must reach the sink in time
#[test]
fn plug_that_stays_silent_during_entry_fails_with_01_in_time() {
    let mut s = before_epr_with_unknown_cable();
    let log = fails_to_enter(&mut s, EPR, 1, EnterFailure::CableNotEprCapable);
    at(&log, "Enter Acknowledged", epr_mode(ENTER_ACKNOWLEDGED));
}

// 7.31.12.4 wins over 7.30.1.2 step 9: no SOP' after 20 unanswered requests
#[test]
fn entry_does_not_ask_a_plug_that_was_given_up() {
    let port = port_140w();
    port.plug_absent.set(true);
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    serve(&mut s, EPR, 2_500);
    let log = fails_to_enter(&mut s, EPR, 1, EnterFailure::CableNotEprCapable);
    never(&log, "a message to the plug", on_cable);
}

// 7.30.1.2 steps 7 to 9, 8.6.1.2.1 note
#[test]
fn entry_takes_vconn_back_to_discover_the_cable() {
    let mut s = before_epr_with_unknown_cable();
    keep_vconn(&mut s, REJECT);
    s.plug_absent.set(false);
    s.data(EPR_MODE, &[ENTER]);
    let peers = EPR.with(CABLE_EPR);
    let log = serve_until(
        &mut s,
        peers,
        450,
        "Enter Succeeded",
        epr_mode(ENTER_SUCCEEDED),
    );
    in_order(
        &log,
        &[
            ("Enter Acknowledged", &epr_mode(ENTER_ACKNOWLEDGED)),
            ("VCONN_Swap", &to_sink(Control(VCONN_SWAP))),
            ("VCONN on", &|op| *op == Op::Vconn(true)),
            ("PS_RDY", &to_sink(Control(PS_RDY))),
            ("Soft_Reset on SOP'", &to_plug(Control(SOFT_RESET))),
            ("Discover Identity", &asks_identity),
            ("Enter Succeeded", &epr_mode(ENTER_SUCCEEDED)),
        ],
    );
    // 7.2: the sink started this AMS, so there is nothing to announce.
    never(&log, "a change of Rp", |op| matches!(op, Op::Rp(_)));
}

// 7.30.1.2 step 8b
#[test]
fn entry_fails_with_02_if_the_sink_keeps_vconn() {
    for swap in [REJECT, WAIT] {
        let mut s = before_epr_with_unknown_cable();
        keep_vconn(&mut s, REJECT);
        let peers = Peers { swap, ..EPR };
        let log = fails_to_enter(&mut s, peers, 2, EnterFailure::VconnSourceFailed);
        assert_eq!(
            epr_modes(&log),
            [ENTER_ACKNOWLEDGED, ENTER_FAILED | 2 << 16],
            "after answer {swap} to VCONN_Swap"
        );
        never(&log, "a message to the plug", on_cable);
    }
}

// Table 6.28: the receiver should ignore invalid actions
#[test]
fn invalid_epr_mode_actions_are_ignored() {
    let mut s = before_epr();
    for action in [0x00, 0x06, 0xff] {
        s.data(EPR_MODE, &[action << 24]);
        silent(&mut s, 60, "an answer to an invalid EPR_Mode action");
    }
    still_ready(&mut s);
}

/// Send EPR_Mode Enter and return when the first capabilities chunk was sent.
fn first_chunk(s: &mut Session) -> u64 {
    s.data(EPR_MODE, &[ENTER]);
    s.until(700, to_sink(Extended(EPR_SOURCE_CAPABILITIES)))
}

// 6.5.18, 6.5.1.1, Figure 6.8: 36 bytes, zero-filled positions 5 to 7
#[test]
fn epr_capabilities_go_out_in_chunks_of_26_bytes() {
    let mut s = before_epr();
    first_chunk(&mut s);
    let block: Vec<u8> = EPR_OFFER.iter().flat_map(|o| o.to_le_bytes()).collect();
    assert_eq!(
        plain(&frames(&s.take_log(), Sop::Sop).pop().unwrap()),
        source_chunk(EPR_SOURCE_CAPABILITIES, 0, 36, &block[..26])
    );
    // 6.5.1.1: chunk 1 only goes out on request, within 15 ms.
    s.chunk_request(EPR_SOURCE_CAPABILITIES, 1);
    assert_eq!(
        answer(&mut s),
        source_chunk(EPR_SOURCE_CAPABILITIES, 1, 36, &block[26..])
    );
}

// Table 6.58: both bits set, so one frame with the Chunked bit clear
#[test]
fn epr_capabilities_are_unchunked_if_both_ports_can() {
    let port = port_140w();
    port.unchunked.set(true);
    let peers = Peers {
        spr: EPR.spr | UNCHUNKED_SINK,
        epr: [EPR.epr[0] | UNCHUNKED_SINK, PDO_28V],
        ..EPR
    };
    let mut s = settled(port, config_140w(CAPTIVE), peers);
    let log = enter(&mut s, peers);
    let mut sent = frames(&log, Sop::Sop);
    sent.retain(|frame| msg(frame) == Extended(EPR_SOURCE_CAPABILITIES));
    let mut offer = EPR_OFFER;
    offer[0] |= 1 << 24; // Unchunked Extended Messages Supported
    let mut expected = vec![36, 0];
    expected.extend(offer.iter().flat_map(|o| o.to_le_bytes()));
    assert_eq!(sent.len(), 1, "expected one frame: {sent:?}");
    // Number of Data Objects is reserved here (6.5.1.1).
    assert_eq!(sent[0][2..], expected);
}

// Table 6.58: one bit is not enough
#[test]
fn epr_capabilities_stay_chunked_if_only_one_port_can_do_without() {
    for (source, sink) in [(true, 0), (false, UNCHUNKED_SINK)] {
        let port = port_140w();
        port.unchunked.set(source);
        let peers = Peers {
            spr: EPR.spr | sink,
            ..EPR
        };
        let mut s = settled(port, config_140w(CAPTIVE), peers);
        first_chunk(&mut s);
        let frame = frames(&s.take_log(), Sop::Sop).pop().unwrap();
        assert_eq!(
            frame[2..4],
            [36, 0x80],
            "source bit {source}, sink bit {sink:#x}"
        );
    }
}

// 9.1.2.1.3 (timeout on chunk 0 means sent), 9.2.3.3 (no Request)
#[test]
fn missing_chunk_request_in_epr_mode_ends_in_a_hard_reset() {
    let mut s = before_epr();
    let sent = first_chunk(&mut s);
    let reset = s.until(150, |op| *op == Op::HardReset);
    // tSenderResponse, possibly started only after tChunkSenderRequest.
    assert!(
        (27..=95).contains(&(reset - sent)),
        "Hard Reset {} ms after chunk 0",
        reset - sent
    );
    let log = s.take_log();
    let chunks = times(&log, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    assert_eq!(chunks.len(), 1, "expected no chunk without a request");
}

// 9.1.2.1.3: a wrong Chunk Number is an error; Table 7.1: Soft_Reset in an AMS
#[test]
fn request_for_the_wrong_chunk_is_a_protocol_error() {
    let mut s = before_epr();
    first_chunk(&mut s);
    s.take_log();
    s.chunk_request(EPR_SOURCE_CAPABILITIES, 2);
    s.advance(30);
    let log = s.take_log();
    never(&log, "another chunk", |op| {
        to_sink(Extended(EPR_SOURCE_CAPABILITIES))(op)
    });
    at(
        &log,
        "Soft_Reset for the wrong chunk",
        to_sink(Control(SOFT_RESET)),
    );
}

// 9.2.3.3: tSenderResponse for the EPR_Request
#[test]
fn missing_epr_request_ends_in_a_hard_reset() {
    let mut s = before_epr();
    first_chunk(&mut s);
    s.chunk_request(EPR_SOURCE_CAPABILITIES, 1);
    let sent = s.until(15, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    let reset = s.until(100, |op| *op == Op::HardReset);
    assert!(
        (27..=65).contains(&(reset - sent)),
        "Hard Reset {} ms after the last chunk",
        reset - sent
    );
}

// 7.30.3, 9.2.3.4, 9.2.3.5
#[test]
fn fixed_28_v_is_granted_with_the_exact_pdo_copy() {
    let mut s = before_epr();
    let log = enter(&mut s, EPR);
    in_order(
        &log,
        &[
            ("Accept", &to_sink(Control(ACCEPT))),
            ("Transition", &|op| {
                matches!(op, Op::Event(Event::Transition(_)))
            }),
            ("supply transition", &|op| matches!(op, Op::Move(_))),
            ("settled", &|op| *op == Op::Settled),
            ("PS_RDY", &to_sink(Control(PS_RDY))),
        ],
    );
    let Some(Event::Contract(request)) = events(&log).last().copied() else {
        panic!("expected a contract in {log:#?}")
    };
    assert_eq!(request.mode(), Mode::Epr);
    assert_eq!(request.voltage(), Mv(28_000));
    assert_eq!(request.current(), Ma(5_000));
}

// 6.4.2.1.5, 7.30.5: an EPR_Request may name an SPR supply
#[test]
fn epr_request_may_select_an_spr_supply() {
    let mut s = before_epr();
    let log = enter(&mut s, EPR_AT_20V);
    let Some(Event::Contract(request)) = events(&log).last().copied() else {
        panic!("expected a contract in {log:#?}")
    };
    assert_eq!(request.voltage(), Mv(20_000));
    assert_eq!(request.current(), Ma(5_000));
}

// Table 6.22, Table 6.15
#[test]
fn epr_avs_request_within_its_limits_is_granted() {
    let mut s = in_epr(EPR);
    for (mv, ma) in [(15_000, 5_000), (20_100, 3_050), (28_000, 5_000)] {
        s.data(EPR_REQUEST, &[avs(9, mv, ma) | EPR_SINK, PDO_AVS]);
        let log = serve_until(&mut s, EPR, 800, "an AVS contract", contracted);
        no_reset(&log);
        let Some(Event::Contract(request)) = events(&log).last().copied() else {
            unreachable!()
        };
        assert_eq!(request.voltage(), Mv(mv));
        assert_eq!(request.current(), Ma(ma));
    }
}

// 7.30.3: an excessive but matching request is invalid, not an error
#[test]
fn epr_requests_beyond_the_offer_are_rejected() {
    let mut s = in_epr(EPR);
    for (name, rdo, copy) in [
        ("28 V fixed at 5.01 A", fixed(8, 5_010), PDO_28V),
        ("9 V fixed at 3.01 A", fixed(2, 3_010), PDO_9V),
        ("AVS below its minimum", avs(9, 14_900, 1_000), PDO_AVS),
        ("AVS above its maximum", avs(9, 28_100, 1_000), PDO_AVS),
        ("AVS above 5 A", avs(9, 15_000, 5_050), PDO_AVS),
    ] {
        s.data(EPR_REQUEST, &[rdo | EPR_SINK, copy]);
        assert_eq!(
            answer(&mut s),
            source_frame(REJECT, 0b10, 0, &[]),
            "expected Reject for {name}"
        );
    }
    still_ready(&mut s);
}

// Table 6.22: RoundDown(PDP / voltage) to 50 mA; 100 W at 28 V is 3.571 A.
// Table 3.6: only a port with more than 100 W maximum PDP has EPR supplies.
#[test]
fn epr_avs_current_limit_is_rounded_down_to_50_ma() {
    // 28 V rounds up, so that it is not weaker than 20 V at 5 A (Section 3.2.1).
    let supply = EprAvs::new(Mv(15_000), Mv(28_000), Mw(100_000));
    let epr = [pdo(28_000, 3_580), SourcePdo::EprAvs(supply)];
    let port = port_with(Offer::new(&spr_100w(), &epr).unwrap());
    let config = Config {
        guaranteed_pdp: Mw(100_000),
        ..config_140w(CAPTIVE)
    };
    let peers = Peers {
        epr: [fixed(8, 3_580) | EPR_SINK, 0x0008_c166],
        ..EPR
    };
    let mut s = settled(port, config, peers);
    enter(&mut s, peers);
    let copy = 0xd230_9664;
    s.data(EPR_REQUEST, &[avs(9, 28_000, 3_600) | EPR_SINK, copy]);
    assert_eq!(answer(&mut s), source_frame(REJECT, 0b10, 0, &[]));
    s.data(EPR_REQUEST, &[avs(9, 28_000, 3_550) | EPR_SINK, copy]);
    assert_eq!(answer(&mut s), source_frame(ACCEPT, 0b10, 0, &[]));
}

// 7.30.7.3, 6.4.2.1.5, 9.2.3.9
#[test]
fn malformed_requests_in_epr_mode_cause_a_hard_reset() {
    let spr = |port: &Port| port.data(REQUEST, &[fixed(1, 3_000) | EPR_SINK]);
    let altered = |port: &Port| port.data(EPR_REQUEST, &[EPR.epr[0], PDO_28V ^ 1]);
    let shifted = |port: &Port| port.data(EPR_REQUEST, &[EPR.epr[0], PDO_AVS]);
    let absent = |port: &Port| port.data(EPR_REQUEST, &[fixed(10, 1_000), PDO_28V]);
    let cases: [Case; 4] = [
        ("Request", &spr),
        ("EPR_Request with one altered PDO bit", &altered),
        ("EPR_Request with the copy of another PDO", &shifted),
        ("EPR_Request for a position that was not offered", &absent),
    ];
    for (name, send) in cases {
        let mut s = in_epr(EPR);
        send(&s);
        s.advance(15);
        let log = s.take_log();
        at(&log, &format!("Hard Reset after {name}"), |op| {
            *op == Op::HardReset
        });
        at(&log, "Event::HardReset", |op| {
            *op == Op::Event(Event::HardReset)
        });
        assert!(frames(&log, Sop::Sop).is_empty(), "no answer to {name}");
    }
}

// 9.2.3.9: EPR_Request in SPR Mode at an EPR capable port
#[test]
fn epr_request_in_spr_mode_causes_a_hard_reset() {
    let mut s = before_epr();
    s.data(EPR_REQUEST, &EPR.epr);
    s.until(15, |op| *op == Op::HardReset);
}

// 9.2.3.9 names EPR capable ports only; Table 7.4: unsupported elsewhere
#[test]
fn epr_request_to_a_port_without_epr_is_not_supported() {
    let mut s = contract();
    s.data(EPR_REQUEST, &EPR.epr);
    assert_eq!(answer(&mut s), source_frame(NOT_SUPPORTED, 0b10, 0, &[]));
}

// 7.30.6, 6.5.17.4
#[test]
fn keep_alive_is_acknowledged() {
    let mut s = in_epr(EPR);
    extended_control(&s, EPR_KEEP_ALIVE);
    assert_eq!(
        answer(&mut s),
        source_block(EXTENDED_CONTROL, &[EPR_KEEP_ALIVE_ACK, 0])
    );
}

/// Send a keep-alive and return the time of its answer.
#[track_caller]
fn keep_alive(s: &mut Session) -> u64 {
    extended_control(s, EPR_KEEP_ALIVE);
    s.until(15, to_sink(Extended(EXTENDED_CONTROL)))
}

// 7.31.18.3: tSourceEPRKeepAlive 750 to 1000 ms, then up to 15 ms to send
#[test]
fn silence_in_epr_mode_ends_in_a_hard_reset() {
    let mut s = in_epr(EPR);
    let last = keep_alive(&mut s);
    let reset = s.until(1_100, |op| *op == Op::HardReset);
    assert!(
        (750..=1_015).contains(&(reset - last)),
        "Hard Reset after {} ms of silence",
        reset - last
    );
}

// 7.31.18.3: any acknowledged message in either direction counts
#[test]
fn any_message_restarts_the_keep_alive_timer() {
    let answered = |port: &Port| port.control(GET_REVISION);
    let unanswered = |port: &Port| port.data(ALERT, &[0x8000_0002]);
    let own = |port: &Port| port.command(Command::Query(Query::Revision));
    let cases: [Case; 3] = [
        ("Get_Revision from the sink", &answered),
        ("Alert from the sink", &unanswered),
        ("Get_Revision from the source", &own),
    ];
    for (name, traffic) in cases {
        let mut s = in_epr(EPR);
        keep_alive(&mut s);
        s.advance(700);
        s.take_log();
        traffic(&s);
        s.advance(740);
        never(&s.take_log(), &format!("Hard Reset after {name}"), |op| {
            *op == Op::HardReset
        });
        s.until(1_100, |op| *op == Op::HardReset);
    }
}

// 7.31.18.3: the timer only runs in EPR Mode
#[test]
fn silence_in_spr_mode_is_no_error() {
    let mut s = before_epr();
    silent(&mut s, 3_000, "traffic or a reset in an idle SPR contract");
}

// 9.2.3.6, 7.30.8: EPR_Get_Source_Cap in EPR Mode starts a negotiation
#[test]
fn epr_get_source_cap_in_epr_mode_expects_an_epr_request() {
    let mut s = in_epr(EPR);
    extended_control(&s, EPR_GET_SOURCE_CAP);
    let log = serve_until(&mut s, EPR, 400, "a contract", contracted);
    assert_eq!(epr_offer(&log), EPR_OFFER);
    no_reset(&log);

    extended_control(&s, EPR_GET_SOURCE_CAP);
    s.until(15, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    s.chunk_request(EPR_SOURCE_CAPABILITIES, 1);
    s.until(15, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    s.until(65, |op| *op == Op::HardReset);
}

// 9.2.3.6 (PE_SRC_Give_Source_Cap), 7.30.5
#[test]
fn get_source_cap_in_epr_mode_only_informs() {
    let mut s = in_epr(EPR);
    s.control(GET_SOURCE_CAP);
    assert_eq!(
        answer(&mut s),
        source_frame(SOURCE_CAPABILITIES, 0b10, 0, &EPR_OFFER[..4])
    );
    silent(&mut s, 200, "a reset, as no Request is due");
    still_ready(&mut s);
}

// 9.2.3.6 (PE_SRC_Give_Source_Cap), 7.30.8
#[test]
fn epr_get_source_cap_in_spr_mode_only_informs() {
    let mut s = before_epr();
    extended_control(&s, EPR_GET_SOURCE_CAP);
    let mut log = Log::new();
    s.until(15, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    log.extend(s.take_log());
    s.chunk_request(EPR_SOURCE_CAPABILITIES, 1);
    s.until(15, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    log.extend(s.take_log());
    assert_eq!(epr_offer(&log), EPR_OFFER);
    silent(&mut s, 200, "a reset, as no EPR_Request is due");
    still_ready(&mut s);
}

// 9.1.2.1.3: no request after chunk 0 counts as sent
#[test]
fn informative_transfer_ends_quietly_if_no_chunk_is_requested() {
    let mut s = before_epr();
    extended_control(&s, EPR_GET_SOURCE_CAP);
    s.until(15, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    silent(&mut s, 200, "a reset or another chunk");
    still_ready(&mut s);
}

// 7.30.8, 7.30.9: Not_Supported from a port that is neither EPR nor DRP
#[test]
fn epr_capability_requests_a_port_cannot_answer_get_not_supported() {
    let mut s = contract();
    for kind in [EPR_GET_SOURCE_CAP, EPR_GET_SINK_CAP] {
        extended_control(&s, kind);
        assert_eq!(
            answer(&mut s),
            source_frame(NOT_SUPPORTED, 0b10, 0, &[]),
            "Extended_Control type {kind} to a non-EPR port"
        );
    }
    drop(s);
    let mut s = before_epr();
    extended_control(&s, EPR_GET_SINK_CAP);
    assert_eq!(answer(&mut s), source_frame(NOT_SUPPORTED, 0b10, 0, &[]));
}

// 7.30.7.1, 9.2.27.3.2
#[test]
fn sink_can_exit_from_an_spr_supply() {
    let mut s = in_epr(EPR_AT_20V);
    s.data(EPR_MODE, &[EXIT]);
    s.poll();
    let left = embassy_time::Instant::now().as_millis();
    let log = serve_until(&mut s, EPR, 700, "an SPR contract", contracted);
    let offer = at(
        &log,
        "Source_Capabilities",
        to_sink(Data(SOURCE_CAPABILITIES)),
    );
    assert!(offer - left <= 250, "offer {} ms after Exit", offer - left);
    assert!(events(&log).contains(&Event::ExitedEpr));
    no_reset(&log);
    // SPR rules apply again: silence is allowed.
    silent(&mut s, 1_200, "a keep-alive timeout in SPR Mode");
}

// 7.30.7.3, 9.2.27.3.2
#[test]
fn sink_exit_from_an_epr_supply_causes_a_hard_reset() {
    let mut s = in_epr(EPR);
    s.data(EPR_MODE, &[EXIT]);
    s.until(15, |op| *op == Op::HardReset);
    never(
        &s.take_log(),
        "Source_Capabilities before the reset",
        |op| to_sink(Data(SOURCE_CAPABILITIES))(op),
    );
}

// 7.30.2, 7.30.7.1, 9.2.27.3.1: first an SPR supply, then Exit
#[test]
fn source_withdraws_epr_supplies_before_it_exits() {
    let mut s = in_epr(EPR);
    s.command(Command::ExitEpr);
    let exited = |op: &Op| to_sink(Data(SOURCE_CAPABILITIES))(op);
    let log = serve_until(&mut s, EPR_AT_20V, 2_000, "Source_Capabilities", exited);
    no_reset(&log);
    let offer = epr_offer(&log);
    assert!(
        offer.len() <= 7 && offer[..4] == EPR_OFFER[..4] && offer[4..].iter().all(|o| *o == 0),
        "expected SPR supplies only, optionally zero-padded, got {offer:x?}"
    );
    in_order(
        &log,
        &[
            (
                "EPR_Source_Capabilities",
                &to_sink(Extended(EPR_SOURCE_CAPABILITIES)),
            ),
            ("Accept", &to_sink(Control(ACCEPT))),
            ("PS_RDY", &to_sink(Control(PS_RDY))),
            ("EPR_Mode Exit", &epr_mode(EXIT)),
            ("Source_Capabilities", &to_sink(Data(SOURCE_CAPABILITIES))),
        ],
    );
    let left = at(&log, "EPR_Mode Exit", epr_mode(EXIT));
    let offer = at(&log, "the SPR offer", exited);
    assert!(offer - left <= 250, "offer {} ms after Exit", offer - left);
    assert!(events(&log).contains(&Event::ExitedEpr));
}

// 7.30.7.1 step 1 already holds
#[test]
fn source_exits_at_once_from_an_spr_supply() {
    let mut s = in_epr(EPR_AT_20V);
    s.command(Command::ExitEpr);
    let caps = to_sink(Data(SOURCE_CAPABILITIES));
    let log = serve_until(&mut s, EPR_AT_20V, 400, "Source_Capabilities", caps);
    announced(&log, "EPR_Mode Exit", epr_mode(EXIT));
    never(&log, "another EPR offer", |op| {
        to_sink(Extended(EPR_SOURCE_CAPABILITIES))(op)
    });
}

// 7.1.3.2, Table 4.7 (tSrcRecover in EPR Mode), 9.2.3.11
#[test]
fn hard_reset_leaves_epr_mode_after_the_longer_recovery() {
    let mut s = in_epr(EPR);
    s.command(Command::HardReset);
    let log = serve(&mut s, SINK, 3_000);
    let off = log.iter().position(|(_, op)| *op == Op::VbusOff);
    let log = &log[off.expect("VBUS off after a Hard Reset")..];
    let discharged = at(log, "vSafe0V", |op| *op == Op::Settled);
    let on = at(log, "VBUS on again", |op| *op == Op::VbusOn);
    assert!(
        (1_085..=1_425).contains(&(on - discharged)),
        "tSrcRecover was {} ms",
        on - discharged
    );
    never(log, "EPR_Source_Capabilities in SPR Mode", |op| {
        to_sink(Extended(EPR_SOURCE_CAPABILITIES))(op)
    });
    at(log, "a new SPR contract", contracted);
}

// 7.30.2: after a Soft Reset the offer stays in the mode
#[test]
fn soft_reset_in_epr_mode_is_followed_by_epr_capabilities() {
    let mut s = in_epr(EPR);
    s.reset_ids();
    s.control(SOFT_RESET);
    let log = serve_until(&mut s, EPR, 700, "a contract", contracted);
    assert_eq!(
        frames(&log, Sop::Sop)[0],
        source_frame(ACCEPT, 0b10, 0, &[]),
        "expected Accept with MessageID 0"
    );
    assert_eq!(epr_offer(&log), EPR_OFFER);
    assert!(
        offers(&log).is_empty(),
        "no Source_Capabilities in EPR Mode"
    );
}

// 7.30.5: only EPR_Source_Capabilities advertise in EPR Mode
#[test]
fn new_offer_in_epr_mode_is_an_epr_offer() {
    let mut s = in_epr(EPR);
    s.command(Command::UpdateOffer);
    let log = serve_until(&mut s, EPR, 700, "a contract", contracted);
    announced(
        &log,
        "EPR_Source_Capabilities",
        to_sink(Extended(EPR_SOURCE_CAPABILITIES)),
    );
    assert!(
        offers(&log).is_empty(),
        "no Source_Capabilities in EPR Mode"
    );
    no_reset(&log);
}

// 7.30.5: Reject here, although a source-only port answers Not_Supported in SPR
#[test]
fn power_role_swap_in_epr_mode_is_rejected() {
    let mut s = in_epr(EPR);
    s.control(PR_SWAP);
    assert_eq!(answer(&mut s), source_frame(REJECT, 0b10, 0, &[]));
}

/// EPR_Sink_Capabilities with 28 V at position 8 and AVS at position 9.
fn epr_sink_block() -> ([u32; 9], Vec<u8>) {
    let objects = [0x0001_912c, PDO_9V, 0, 0, 0, 0, 0, 0x0008_c0c8, 0xd230_9638];
    let block = objects.iter().flat_map(|o| o.to_le_bytes()).collect();
    (objects, block)
}

// 7.30.9, 9.2.3.12 note 12, 9.1.2.1.2: allowed in SPR and in EPR Mode
#[test]
fn epr_sink_capabilities_are_collected_from_chunks() {
    for in_epr_mode in [false, true] {
        let mut s = before_epr();
        if in_epr_mode {
            enter(&mut s, EPR);
        }
        let (_, frame) = ask(&mut s, Query::EprSinkCapabilities);
        assert_eq!(
            frame,
            source_block(EXTENDED_CONTROL, &[EPR_GET_SINK_CAP, 0])
        );
        let (objects, block) = epr_sink_block();
        s.chunk(EPR_SINK_CAPABILITIES, 0, 36, &block[..26]);
        assert_eq!(
            answer(&mut s),
            [0x80 | 0x20 | EPR_SINK_CAPABILITIES, 0x91, 0x00, 0x8c, 0, 0],
            "expected a request for chunk 1"
        );
        s.chunk(EPR_SINK_CAPABILITIES, 1, 36, &block[26..]);
        let Reply::EprSinkCapabilities(caps) = reply(&mut s) else {
            panic!("expected EprSinkCapabilities")
        };
        assert_eq!(caps[..9], objects);
        assert_eq!(caps[9..], [0, 0]);
    }
}

// 6.5.17.2: Shall Not be sent by a port that does not support EPR Mode
#[test]
fn port_without_epr_does_not_ask_for_epr_sink_capabilities() {
    let mut s = contract();
    refused(&mut s, Command::Query(Query::EprSinkCapabilities));
}

// Information requests to the source.

/// Queue one message of any class from the sink. An extended message has to
/// fit in one chunk.
fn send(port: &Port, what: Msg, data: &[u8]) {
    match what {
        Control(kind) => port.control(kind),
        Data(kind) => {
            let (objects, _) = data.as_chunks::<4>();
            let objects: Vec<_> = objects.iter().map(|o| u32::from_le_bytes(*o)).collect();
            port.data(kind, &objects);
        }
        Extended(kind) => sink_block(port, kind, data),
    }
}

/// Every request is answered with this control message alone, within 15 ms.
#[track_caller]
fn all_get(s: &mut Session, expected: u8, requests: &[(Msg, &[u8])]) {
    for (request, data) in requests {
        s.take_log();
        send(s, *request, data);
        s.advance(15);
        let tx: Vec<_> = s.take_tx().iter().map(|frame| plain(frame)).collect();
        assert_eq!(
            tx,
            [source_frame(expected, s.revision.get(), 0, &[])],
            "expected control message {expected} for {request:?} {data:?}"
        );
    }
}

/// The Data Block of a single-chunk extended message of this type.
#[track_caller]
fn block(frame: &[u8], kind: u8) -> Vec<u8> {
    assert_eq!(msg(frame), Extended(kind), "wrong message: {frame:?}");
    let (number, size) = chunk_header(frame);
    assert_eq!(number, 0);
    frame[4..4 + size].to_vec()
}

const OBJECT: &[u8] = &[0; 4];

/// Vendor data that shows up in several answers.
fn vendor() -> LocalSourceCaps {
    LocalSourceCaps {
        vid: 0x1234,
        pid: 0x5678,
        xid: 0xaabb_ccdd,
        ..LocalSourceCaps::default()
    }
}

fn with_vendor() -> Config {
    Config {
        extended: vendor(),
        ..config()
    }
}

// Tables 7.1 and 7.4; 6.4.7, 6.5.9, 6.5.11, 6.5.17, 6.5.20
#[test]
fn unsupported_and_reserved_messages_get_not_supported() {
    let mut s = contract();
    all_get(
        &mut s,
        NOT_SUPPORTED,
        &[
            (Control(GOTO_MIN), &[]),
            (Control(GET_SINK_CAP), &[]),
            (Control(PR_SWAP), &[]),
            (Control(DATA_RESET), &[]),
            (Control(FR_SWAP), &[]),
            (Control(GET_SINK_CAP_EXTENDED), &[]),
            (Control(0), &[]),
            (Control(25), &[]),
            (Control(31), &[]),
            (Data(ENTER_USB), OBJECT),
            (Data(0), OBJECT),
            (Data(13), OBJECT),
            (Data(14), OBJECT),
            (Data(16), OBJECT),
            (Data(31), OBJECT),
            (Extended(SECURITY_REQUEST), &[0; 4]),
            (Extended(FIRMWARE_UPDATE_REQUEST), &[0; 4]),
            (Extended(VENDOR_DEFINED_EXTENDED), &[0; 4]),
            (Extended(0), &[0; 2]),
            (Extended(19), &[0; 2]),
            (Extended(29), &[0; 2]),
            (Extended(31), &[0; 2]),
            (Extended(EXTENDED_CONTROL), &[0; 2]),
            (Extended(EXTENDED_CONTROL), &[5, 0]),
        ],
    );
    still_ready(&mut s);
}

// PD 2.0 6.3.4, 6.7.1, Tables 6-36 and 6-39: Not_Supported does not exist there
#[test]
fn unsupported_and_reserved_messages_get_reject_in_pd2() {
    let mut s = pd2_contract();
    all_get(
        &mut s,
        REJECT,
        &[
            (Control(GOTO_MIN), &[]),
            (Control(GET_SINK_CAP), &[]),
            (Control(DR_SWAP), &[]),
            (Control(PR_SWAP), &[]),
            (Control(14), &[]),
            (Control(GET_SOURCE_CAP_EXTENDED), &[]),
            (Control(GET_STATUS), &[]),
            (Data(5), OBJECT),
            (Data(ALERT), OBJECT),
            (Data(ENTER_USB), OBJECT),
        ],
    );
}

// 7.12.1 lists Accept, Wait and Reject, Table 7.4 lets a port without
// Dual-Role Data answer Not_Supported. Accept needs a port that can swap.
#[test]
fn data_role_swap_is_refused() {
    let mut s = contract();
    s.control(DR_SWAP);
    let got = answer(&mut s);
    assert!(
        [REJECT, NOT_SUPPORTED].map(Control).contains(&msg(&got)),
        "expected Reject or Not_Supported, got {got:?}"
    );
    still_ready(&mut s);
}

// 6.3.5: Not_Supported or no answer
#[test]
fn ping_does_no_harm() {
    let mut s = contract();
    s.take_log();
    s.control(5);
    s.advance(15);
    let log = s.take_log();
    never(
        &log,
        "an answer other than Not_Supported",
        |op| matches!(op, Op::Tx(_, frame) if msg(frame) != Control(NOT_SUPPORTED)),
    );
    no_reset(&log);
    still_ready(&mut s);
}

// Table 7.1: supported, but unexpected in PE_SRC_Ready
#[test]
fn unexpected_messages_in_ready_cause_a_soft_reset() {
    for kind in [ACCEPT, REJECT, PS_RDY, WAIT] {
        let mut s = contract();
        s.take_log();
        s.control(kind);
        s.advance(15);
        let log = s.take_log();
        assert_eq!(
            frames(&log, Sop::Sop),
            [source_frame(SOFT_RESET, 0b10, 0, &[])],
            "expected Soft_Reset with MessageID 0 after control message {kind}"
        );
        never(&log, "Hard Reset", |op| *op == Op::HardReset);
    }
}

// 6.5.2, Table 6.59
#[test]
fn source_capabilities_extended_has_the_configured_fields() {
    let config = Config {
        extended: LocalSourceCaps {
            fw_version: 1,
            hw_version: 2,
            voltage_regulation: 0b101,
            holdup_time_ms: 3,
            compliance: 0b001,
            touch_current: 0b001,
            // 50% overload, 100 ms period, 20% duty cycle
            peak_currents: [0x20a5, 0, 0],
            touch_temp: 1,
            source_inputs: 0b011,
            ..vendor()
        },
        ..config()
    };
    let mut s = settled(Port::default(), config, SINK);
    s.control(GET_SOURCE_CAP_EXTENDED);
    let data = [
        0x34, 0x12, 0x78, 0x56, 0xdd, 0xcc, 0xbb, 0xaa, 1, 2, 5, 3, 1, 1, 0xa5, 0x20, 0, 0, 0, 0,
        1, 3, 0, 15, 0,
    ];
    assert_eq!(answer(&mut s), source_block(SOURCE_CAPS_EXTENDED, &data));
}

// Table 6.59, bytes 23 and 24: Port Maximum PDP, 100 W at most for SPR
#[test]
fn source_capabilities_extended_of_an_epr_port_has_both_ratings() {
    for in_epr_mode in [false, true] {
        let mut s = before_epr();
        if in_epr_mode {
            enter(&mut s, EPR);
        }
        s.control(GET_SOURCE_CAP_EXTENDED);
        let data = block(&answer(&mut s), SOURCE_CAPS_EXTENDED);
        assert_eq!(data.len(), 25);
        assert_eq!(data[23..], [100, 140], "in EPR Mode: {in_epr_mode}");
    }
}

/// 25 °C, AC powered, no events, normal temperature.
const STATUS_OK: [u8; 7] = [25, 6, 0, 0, 2, 0, 0];

// 7.15, 6.5.3, Table 6.60
#[test]
fn status_is_the_policys_snapshot_and_reported_once_acknowledged() {
    let mut s = contract();
    let status = Status::new(STATUS_OK);
    s.status.set(Some(status));
    s.take_log();
    s.control(GET_STATUS);
    s.advance(15);
    let log = s.take_log();
    let tx = frames(&log, Sop::Sop);
    assert_eq!(tx.len(), 1, "expected one answer: {log:#?}");
    assert_eq!(plain(&tx[0]), source_block(STATUS, &STATUS_OK));
    assert_eq!(events(&log), [Event::StatusSent(status)]);
}

// 9.2.11.2: Status counts as sent once it was acknowledged
#[test]
fn unacknowledged_status_is_not_reported_as_sent() {
    let mut s = contract();
    s.status.set(Some(Status::new(STATUS_OK)));
    s.take_log();
    s.tx_error.set(Some(TxError::NoGoodCrc));
    s.control(GET_STATUS);
    s.advance(15);
    let log = s.take_log();
    at(&log, "Status", to_sink(Extended(STATUS)));
    never(&log, "StatusSent without GoodCRC", |op| {
        matches!(op, Op::Event(Event::StatusSent(_)))
    });
}

// Table 7.4: required only from ports that support Alert
#[test]
fn port_without_status_or_pps_declines_both_status_requests() {
    let mut s = contract();
    all_get(
        &mut s,
        NOT_SUPPORTED,
        &[(Control(GET_STATUS), &[]), (Control(GET_PPS_STATUS), &[])],
    );
}

fn pps_contract() -> Session {
    let offer = Offer::standard(Rating {
        maximum: Mw(27_000),
        guaranteed: Mw(27_000),
        present: Mw(27_000),
        avs: true,
        pps: true,
        epr: false,
    });
    let config = Config {
        maximum_pdp: Mw(27_000),
        guaranteed_pdp: Mw(27_000),
        ..config()
    };
    settled(port_with(offer.unwrap()), config, SINK)
}

// 7.16: a source with PPS supports Alert, and so Status (Table 7.4)
#[test]
fn pps_port_always_answers_get_status() {
    let mut s = pps_contract();
    s.control(GET_STATUS);
    let data = block(&answer(&mut s), STATUS);
    assert_eq!(data.len(), 7);
    assert_eq!(data[3], 0, "expected no Event Flags without a snapshot");
}

// 7.16, Table 6.67: FFFFh and FFh when not measured
#[test]
fn pps_status_of_a_port_that_does_not_measure() {
    let mut s = pps_contract();
    s.control(GET_PPS_STATUS);
    assert_eq!(
        answer(&mut s),
        source_block(PPS_STATUS, &[0xff, 0xff, 0xff, 0])
    );
}

// 7.26.2, Tables 6.29 and 6.30
#[test]
fn source_info_of_a_15_w_guaranteed_port() {
    let mut s = contract();
    s.control(GET_SOURCE_INFO);
    assert_eq!(
        answer(&mut s),
        source_frame(SOURCE_INFO, 0b10, 0, &[0x800f_0f0f, 0x8000_3c1e])
    );
}

// 7.26.2.4, Table 6.29: Port Reported PDP is limited to 100 W in SPR Mode
#[test]
fn source_info_reports_the_pdp_of_the_present_mode() {
    let mut s = before_epr();
    s.control(GET_SOURCE_INFO);
    assert_eq!(
        answer(&mut s),
        source_frame(SOURCE_INFO, 0b10, 0, &[0x808c_8c64, 0x8002_3118])
    );
    enter(&mut s, EPR);
    s.control(GET_SOURCE_INFO);
    assert_eq!(
        answer(&mut s),
        source_frame(SOURCE_INFO, 0b10, 0, &[0x808c_8c8c, 0x8002_3118])
    );
}

// 7.25, Table 6.31: Revision 3.3, Version 1.0
#[test]
fn revision_is_3_3_version_1_0() {
    let mut s = contract();
    s.control(GET_REVISION);
    assert_eq!(
        answer(&mut s),
        source_frame(REVISION, 0b10, 0, &[0x3310_0000])
    );
}

// 7.22, Tables 6.65 and 6.66: target 0 is the port, the string ends with NUL
#[test]
fn manufacturer_info_of_the_port() {
    let mut s = settled(Port::default(), with_vendor(), SINK);
    sink_block(&s, GET_MANUFACTURER_INFO, &[0, 0]);
    assert_eq!(
        answer(&mut s),
        source_block(MANUFACTURER_INFO, &[0x34, 0x12, 0x78, 0x56, b'P', 0])
    );
}

// Table 6.65: "Not Supported" for an unknown target or battery reference
#[test]
fn manufacturer_info_of_an_unknown_target_says_not_supported() {
    let mut s = settled(Port::default(), with_vendor(), SINK);
    for request in [[2, 0], [255, 0], [1, 0], [1, 8]] {
        sink_block(&s, GET_MANUFACTURER_INFO, &request);
        let data = block(&answer(&mut s), MANUFACTURER_INFO);
        assert_eq!(data[4..], *b"Not Supported\0", "for {request:?}");
    }
}

fn first_battery() -> BatteryRef {
    BatteryRef::new(0).unwrap()
}

/// One fixed battery: 29.1 Wh by design, last full capacity unknown, empty.
fn battery_contract() -> Session {
    let port = Port::default();
    let maker = ManufacturerInfo::new(1, 2, b"B").unwrap();
    let charge = Some((0, ChargeState::Discharging));
    let battery = BatterySnapshot::present(maker, Some(0x0123), None, charge);
    port.battery.set(battery.unwrap());
    let config = Config {
        extended: LocalSourceCaps {
            source_inputs: 0b100,
            battery_info: 1,
            ..vendor()
        },
        ..config()
    };
    settled(port, config, SINK)
}

// 7.20 to 7.22, Tables 6.24 and 6.64 to 6.66
#[test]
fn battery_requests_report_the_slot() {
    let mut s = battery_contract();
    sink_block(&s, GET_BATTERY_CAP, &[0]);
    assert_eq!(
        answer(&mut s),
        source_block(
            BATTERY_CAPABILITIES,
            &[1, 0, 2, 0, 0x23, 0x01, 0xff, 0xff, 0]
        )
    );
    sink_block(&s, GET_BATTERY_STATUS, &[0]);
    assert_eq!(
        answer(&mut s),
        source_frame(BATTERY_STATUS, 0b10, 0, &[0x0000_0600])
    );
    sink_block(&s, GET_MANUFACTURER_INFO, &[1, 0]);
    assert_eq!(
        answer(&mut s),
        source_block(MANUFACTURER_INFO, &[1, 0, 2, 0, b'B', 0])
    );
}

// Table 6.24 B8, Table 6.64 byte 8: Invalid Battery Reference
#[test]
fn battery_requests_for_an_unknown_slot_say_so() {
    let mut s = battery_contract();
    for slot in [1, 4, 8, 255] {
        sink_block(&s, GET_BATTERY_CAP, &[slot]);
        assert_eq!(
            answer(&mut s),
            source_block(BATTERY_CAPABILITIES, &[0xff, 0xff, 0, 0, 0, 0, 0, 0, 1]),
            "for slot {slot}"
        );
        sink_block(&s, GET_BATTERY_STATUS, &[slot]);
        assert_eq!(
            answer(&mut s),
            source_frame(BATTERY_STATUS, 0b10, 0, &[0xffff_0100]),
            "for slot {slot}"
        );
    }
}

// Table 7.4: required only if the product contains a battery
#[test]
fn port_without_batteries_never_claims_to_have_one() {
    let mut s = contract();
    sink_block(&s, GET_BATTERY_CAP, &[0]);
    let got = answer(&mut s);
    assert!(
        msg(&got) == Control(NOT_SUPPORTED) || block(&got, BATTERY_CAPABILITIES)[8] & 1 == 1,
        "expected Not_Supported or an invalid reference, got {got:?}"
    );
    sink_block(&s, GET_BATTERY_STATUS, &[0]);
    let got = answer(&mut s);
    assert!(
        msg(&got) == Control(NOT_SUPPORTED) || words(&got)[0] & 1 << 8 != 0,
        "expected Not_Supported or an invalid reference, got {got:?}"
    );
}

fn china() -> CountryCode {
    CountryCode::new(*b"CN").unwrap()
}

// 7.23, 7.24, Tables 6.26, 6.68 and 6.69
#[test]
fn country_requests_report_the_local_records() {
    let mut port = Port::default();
    port.countries = vec![CountryInfo::new(china(), &[7, 8, 9]).unwrap()];
    let mut s = settled(port, config(), SINK);
    s.control(GET_COUNTRY_CODES);
    assert_eq!(
        answer(&mut s),
        source_block(COUNTRY_CODES, &[1, 0, b'C', b'N'])
    );
    s.data(GET_COUNTRY_INFO, &[0x434e_0000]);
    assert_eq!(
        answer(&mut s),
        source_block(COUNTRY_INFO, &[b'C', b'N', 0, 0, 7, 8, 9])
    );
    s.data(GET_COUNTRY_INFO, &[0x5553_0000]);
    assert_eq!(
        answer(&mut s),
        source_block(COUNTRY_INFO, b"US\0\0Unsupported Code\0")
    );
}

// Table 7.4: required only if mandated by a country authority
#[test]
fn country_requests_without_records_get_not_supported() {
    let mut s = contract();
    all_get(
        &mut s,
        NOT_SUPPORTED,
        &[
            (Control(GET_COUNTRY_CODES), &[]),
            (Data(GET_COUNTRY_INFO), &0x434e_0000_u32.to_le_bytes()),
        ],
    );
}

// Queries sent by the source.

/// A query, the message it sends, and the sink's answer.
struct Exchange {
    query: Query,
    request: Vec<u8>,
    answer: (Msg, Vec<u8>),
    reply: Reply,
}

fn control_frame(kind: u8) -> Vec<u8> {
    source_frame(kind, 0b10, 0, &[])
}

fn exchanges() -> Vec<Exchange> {
    let source_caps: Vec<u8> = (1..=25).collect();
    let mut sink_caps = [0; 24];
    sink_caps[..4].copy_from_slice(&[0x34, 0x12, 0x78, 0x56]);
    sink_caps[10] = 1; // SKEDB Version 1.0
    sink_caps[17..20].copy_from_slice(&[5, 15, 15]);
    let maker = [1, 0, 2, 0, b'A', b'B', 0];
    let battery = [1, 0, 2, 0, 100, 0, 90, 0, 0];
    let codes = [2, 0, b'C', b'N', b'U', b'S'];
    let info = [b'C', b'N', 0, 0, 7];
    vec![
        // 7.19.1, 6.5.2
        Exchange {
            query: Query::SourceCapabilitiesExtended,
            request: control_frame(GET_SOURCE_CAP_EXTENDED),
            answer: (Extended(SOURCE_CAPS_EXTENDED), source_caps.clone()),
            reply: Reply::SourceCapabilitiesExtended(
                SourceCapsExtended::from_block(&source_caps).unwrap(),
            ),
        },
        // 7.19.3, 6.5.16
        Exchange {
            query: Query::SinkCapabilitiesExtended,
            request: control_frame(GET_SINK_CAP_EXTENDED),
            answer: (Extended(SINK_CAPS_EXTENDED), sink_caps.to_vec()),
            reply: Reply::SinkCapabilitiesExtended(
                PartnerSinkCaps::from_block(&sink_caps).unwrap(),
            ),
        },
        // 7.26, 6.4.10
        Exchange {
            query: Query::SourceInfo,
            request: control_frame(GET_SOURCE_INFO),
            answer: (Data(SOURCE_INFO), 0x800f_0f0f_u32.to_le_bytes().to_vec()),
            reply: Reply::SourceInfo(SourceInfo {
                sido1: 0x800f_0f0f,
                sido2: None,
            }),
        },
        // 7.25, 6.4.11
        Exchange {
            query: Query::Revision,
            request: control_frame(GET_REVISION),
            answer: (Data(REVISION), 0x3218_0000_u32.to_le_bytes().to_vec()),
            reply: Reply::Revision(Revision(0x3218_0000)),
        },
        // 7.15, 6.5.3
        Exchange {
            query: Query::Status,
            request: control_frame(GET_STATUS),
            answer: (Extended(STATUS), STATUS_OK.to_vec()),
            reply: Reply::Status(Status::new(STATUS_OK)),
        },
        // 7.22, Table 6.65: target 0
        Exchange {
            query: Query::ManufacturerInfo,
            request: source_block(GET_MANUFACTURER_INFO, &[0, 0]),
            answer: (Extended(MANUFACTURER_INFO), maker.to_vec()),
            reply: Reply::ManufacturerInfo(ManufacturerInfo::new(1, 2, b"AB").unwrap()),
        },
        // 7.22, Table 6.65: target 1, battery reference
        Exchange {
            query: Query::BatteryManufacturerInfo(first_battery()),
            request: source_block(GET_MANUFACTURER_INFO, &[1, 0]),
            answer: (Extended(MANUFACTURER_INFO), maker.to_vec()),
            reply: Reply::BatteryManufacturerInfo(
                first_battery(),
                ManufacturerInfo::new(1, 2, b"AB").unwrap(),
            ),
        },
        // 7.20, Tables 6.62 and 6.64
        Exchange {
            query: Query::BatteryCapabilities(first_battery()),
            request: source_block(GET_BATTERY_CAP, &[0]),
            answer: (Extended(BATTERY_CAPABILITIES), battery.to_vec()),
            reply: Reply::BatteryCapabilities(
                first_battery(),
                BatteryCapabilities::from_block(&battery).unwrap(),
            ),
        },
        // 7.21, Tables 6.24 and 6.63
        Exchange {
            query: Query::BatteryStatus(first_battery()),
            request: source_block(GET_BATTERY_STATUS, &[0]),
            answer: (Data(BATTERY_STATUS), 0x0123_0600_u32.to_le_bytes().to_vec()),
            reply: Reply::BatteryStatus(first_battery(), BatteryStatus(0x0123_0600)),
        },
        // 7.23, Table 6.69
        Exchange {
            query: Query::CountryCodes,
            request: control_frame(GET_COUNTRY_CODES),
            answer: (Extended(COUNTRY_CODES), codes.to_vec()),
            reply: Reply::CountryCodes(CountryCodes::from_block(&codes).unwrap()),
        },
        // 7.24, Tables 6.26 and 6.68
        Exchange {
            query: Query::CountryInfo(china()),
            request: source_frame(GET_COUNTRY_INFO, 0b10, 0, &[0x434e_0000]),
            answer: (Extended(COUNTRY_INFO), info.to_vec()),
            reply: Reply::CountryInfo(CountryInfo::new(china(), &[7]).unwrap()),
        },
    ]
}

// 7.15 and 7.19 to 7.26, see `exchanges`
#[test]
fn queries_send_the_exact_request_and_deliver_the_answer() {
    for exchange in exchanges() {
        let mut s = contract();
        let (_, frame) = ask(&mut s, exchange.query);
        assert_eq!(frame, exchange.request, "for {:?}", exchange.query);
        send(&s, exchange.answer.0, &exchange.answer.1);
        assert_eq!(reply(&mut s), exchange.reply);
        still_ready(&mut s);
    }
}

// 7.18, 6.4.1, 9.2.3.12
#[test]
fn sink_capabilities_are_delivered_in_both_revisions() {
    for (contract, revision) in [(contract as fn() -> Session, 0b10), (pd2_contract, 0b01)] {
        let mut s = contract();
        let (_, frame) = ask(&mut s, Query::SinkCapabilities);
        assert_eq!(frame, source_frame(GET_SINK_CAP, revision, 0, &[]));
        s.data(SINK_CAPABILITIES, &[0x0001_912c, PDO_9V]);
        let Reply::SinkCapabilities(caps) = reply(&mut s) else {
            panic!("expected SinkCapabilities")
        };
        assert_eq!(caps.as_slice(), [0x0001_912c, PDO_9V]);
    }
}

// PD 2.0 Tables 6-3 and 6-39: the other requests do not exist there
#[test]
fn pd2_partner_is_only_asked_for_sink_capabilities() {
    let mut s = pd2_contract();
    for exchange in exchanges() {
        refused(&mut s, Command::Query(exchange.query));
    }
}

/// The unanswered query ends within the window and without a reset.
#[track_caller]
fn times_out(s: &mut Session, query: Query, shortest: u64) {
    let (sent, _) = ask(s, query);
    let ended = s.until(60, |op| *op == Op::Event(Event::QueryTimeout));
    assert!(
        (shortest..=50).contains(&(ended - sent)),
        "expected a timeout after {shortest} to 50 ms, got {} ms",
        ended - sent
    );
    s.advance(20);
    let log = s.take_log();
    no_reset(&log);
    never(&log, "a message after the timeout", |op| {
        matches!(op, Op::Tx(..))
    });
    if s.revision.get() == 0b10 {
        let rp = log.iter().rev().find(|(_, op)| matches!(op, Op::Rp(_)));
        assert!(
            matches!(rp, Some((_, Op::Rp(Rp::SinkTxOk)))),
            "expected SinkTxOk back in Ready, got {rp:?}"
        );
    }
}

// 7.31.2, 9.2.3.12, 9.2.11.1: tSenderResponse (27 to 50 ms), then Ready
#[test]
fn unanswered_query_times_out_without_a_reset() {
    let mut s = contract();
    times_out(&mut s, Query::SinkCapabilities, 27);
    times_out(&mut s, Query::Status, 27);
    still_ready(&mut s);
}

// PD 2.0 6.5.2: tSenderResponse starts at 24 ms; R3.3 allows up to 50 ms
#[test]
fn unanswered_query_times_out_without_a_reset_in_pd2() {
    let mut s = pd2_contract();
    times_out(&mut s, Query::SinkCapabilities, 24);
}

// 9.2.7.1.2: Not_Supported ends the query; 7.4.5: tAMSRepeat
#[test]
fn unsupported_query_is_reported_and_not_repeated_within_100_ms() {
    let mut s = contract();
    ask(&mut s, Query::Status);
    s.control(NOT_SUPPORTED);
    s.advance(15);
    let log = s.take_log();
    assert_eq!(events(&log), [Event::NotSupported]);
    no_reset(&log);
    let answered = at(&log, "NotSupported", |op| {
        *op == Op::Event(Event::NotSupported)
    });
    s.command(Command::Query(Query::Status));
    s.advance(300);
    for sent in times(&s.take_log(), to_sink(Control(GET_STATUS))) {
        assert!(
            sent - answered >= 100,
            "Get_Status repeated {} ms after Not_Supported",
            sent - answered
        );
    }
}

/// A Soft_Reset, but neither a Reply nor a Hard Reset.
#[track_caller]
fn soft_reset_without_reply(log: &[(u64, Op)]) {
    at(log, "Soft_Reset", to_sink(Control(SOFT_RESET)));
    never(log, "a Reply or a Hard Reset", |op| {
        matches!(op, Op::HardReset | Op::Event(Event::Reply(_)))
    });
}

// Table 7.1: after the timeout the answer is unexpected in PE_SRC_Ready
#[test]
fn late_answer_is_a_protocol_error() {
    let mut s = contract();
    ask(&mut s, Query::SinkCapabilities);
    s.until(60, |op| *op == Op::Event(Event::QueryTimeout));
    s.advance(5);
    s.data(SINK_CAPABILITIES, &[0x0001_912c]);
    s.advance(15);
    soft_reset_without_reply(&s.take_log());
}

// Table 7.1: unexpected during an AMS, supply not transitioning
#[test]
fn mismatching_answer_is_a_protocol_error() {
    let mut s = contract();
    ask(&mut s, Query::SinkCapabilities);
    s.control(PS_RDY);
    s.advance(15);
    soft_reset_without_reply(&s.take_log());
}

// 9.2.3.12: queries start from PE_SRC_Ready only
#[test]
fn query_waits_for_the_first_contract() {
    let port = Port::default();
    port.sink_absent.set(true);
    let mut s = Session::new(port, config());
    s.advance(20);
    s.take_log();
    s.command(Command::Query(Query::SinkCapabilities));
    s.advance(300);
    let log = s.take_log();
    never(&log, "Get_Sink_Cap", to_sink(Control(GET_SINK_CAP)));
    assert_eq!(events(&log), [], "expected the command to stay queued");

    s.sink_absent.set(false);
    let log = serve(&mut s, SINK, 900);
    let ready = at(&log, "a first contract", contracted);
    assert!(at(&log, "Get_Sink_Cap", to_sink(Control(GET_SINK_CAP))) >= ready);
}

// Structured VDMs from the sink.

fn identity(product: DfpProduct) -> PortIdentity {
    PortIdentity {
        port_number: 3,
        ..PortIdentity::dfp(product, ConnectorType::Receptacle, 0x0210)
    }
}

fn identified(product: DfpProduct) -> Session {
    let port = Port::default();
    port.identity.set(Some(identity(product)));
    let usb = matches!(product, DfpProduct::Host(_) | DfpProduct::Hub(_));
    let config = Config {
        usb_communications: usb,
        ..with_vendor()
    };
    settled(port, config, SINK)
}

#[track_caller]
fn identity_ack(s: &mut Session, request: u32) -> Vec<u32> {
    s.data(VDM, &[request]);
    let frame = answer(s);
    assert_eq!(msg(&frame), Data(VDM));
    words(&frame)
}

// 6.4.12.3, Tables 6.34, 6.37 and 6.43
#[test]
fn power_brick_identity_has_a_dfp_vdo_without_usb() {
    let mut s = identified(DfpProduct::PowerBrick);
    assert_eq!(
        identity_ack(&mut s, IDENTITY_REQ),
        [
            IDENTITY_ACK,
            0x01c0_1234,
            0xaabb_ccdd,
            0x5678_0210,
            0x6000_0003
        ]
    );
}

// Table 6.37: "Not a DFP" product type has no VDO
#[test]
fn undefined_product_identity_has_no_dfp_vdo() {
    let mut s = identified(DfpProduct::Undefined);
    assert_eq!(
        identity_ack(&mut s, IDENTITY_REQ),
        [IDENTITY_ACK, 0x0040_1234, 0xaabb_ccdd, 0x5678_0210]
    );
}

// Tables 6.34 and 6.43: B31 host, type 010b; USB3 Gen2 x1 and USB2
#[test]
fn host_identity_lists_its_usb_capabilities() {
    let mut s = identified(DfpProduct::Host(UsbData::Usb3 {
        gen2: true,
        two_lanes: false,
        usb2: true,
    }));
    assert_eq!(
        identity_ack(&mut s, IDENTITY_REQ),
        [
            IDENTITY_ACK,
            0x8140_1234,
            0xaabb_ccdd,
            0x5678_0210,
            0x6300_0043
        ]
    );
}

// Tables 6.34 and 6.43: type 001b. A hub is a USB device (B30), not a host.
#[test]
fn hub_identity_has_the_hub_product_type() {
    let mut s = identified(DfpProduct::Hub(UsbData::Usb2));
    let objects = identity_ack(&mut s, IDENTITY_REQ);
    assert_eq!(objects[1], 0x40c0_1234);
    assert_eq!(objects[4], 0x6100_0003);
}

// 8.5.1: the ACK uses the older version, whose layout (PD 2.0 Table 6-23) has
// B25..16 of the ID Header reserved and no DFP VDO
#[test]
fn identity_for_svdm_1_0_uses_the_old_layout() {
    let mut s = identified(DfpProduct::PowerBrick);
    assert_eq!(
        identity_ack(&mut s, 0xff00_8001),
        [0xff00_8041, 0x0000_1234, 0xaabb_ccdd, 0x5678_0210]
    );
}

// 8.5.1: the lower of both versions, or the own one if that is lower. Table
// 6.33: an invalid major version counts as 2.x.
#[test]
fn svdm_answers_use_the_lower_version() {
    let mut s = contract();
    for (request, expected) in [
        (0xff00_8001, 0xff00_8081),
        (0xff00_a001, 0xff00_a081),
        (IDENTITY_REQ, IDENTITY_NAK),
        (0xff00_c001, 0xff00_a081),
        (0xff00_f801, IDENTITY_NAK),
    ] {
        s.data(VDM, &[request]);
        assert_eq!(
            answer(&mut s),
            source_frame(VDM, 0b10, 0, &[expected]),
            "for {request:#010x}"
        );
    }
}

// 6.4.12.2.3, 8.5, 8.6: unknown SVID or command, with the SVID of the request.
// 8.6.4: the response to Enter Mode keeps the Object Position.
#[test]
fn commands_for_modes_and_unknown_commands_get_nak() {
    let mut s = identified(DfpProduct::PowerBrick);
    for (request, expected) in [
        (0xff00_a802, 0xff00_a882),
        (0xff01_a803, 0xff01_a883),
        (0x1234_a801, 0x1234_a881),
        (0x1234_a904, 0x1234_a984),
        (0x1234_a805, 0x1234_a885),
        (0xff00_a800, 0xff00_a880),
        (0xff00_a807, 0xff00_a887),
        (0xff00_a80f, 0xff00_a88f),
        (0xff01_a810, 0xff01_a890),
    ] {
        s.data(VDM, &[request]);
        assert_eq!(
            answer(&mut s),
            source_frame(VDM, 0b10, 0, &[expected]),
            "for {request:#010x}"
        );
    }
}

// Table 8.1: no response to Attention
#[test]
fn attention_gets_no_response() {
    let mut s = contract();
    s.data(VDM, &[0xff01_a906, 1]);
    silent(&mut s, 60, "a response to Attention");
    still_ready(&mut s);
}

// 8.4, Table 7.2; PD 2.0 6.4.4.1 ignores them
#[test]
fn unstructured_vdm_gets_not_supported_or_silence_in_pd2() {
    let mut s = contract();
    s.data(VDM, &[0x1234_0000, 7]);
    assert_eq!(answer(&mut s), source_frame(NOT_SUPPORTED, 0b10, 0, &[]));
    drop(s);

    let mut s = pd2_contract();
    s.data(VDM, &[0x1234_0000, 7]);
    silent(&mut s, 60, "a response to an unstructured VDM");
}

// PD 2.0 6.4.4.2 and Table 6-41: a DFP answers NAK or ignores the command
#[test]
fn discover_identity_in_pd2_gets_no_ack() {
    let port = Port::default();
    port.revision.set(0b01);
    port.identity.set(Some(identity(DfpProduct::PowerBrick)));
    let mut s = settled(port, with_vendor(), SINK);
    s.take_log();
    s.data(VDM, &[0xff00_8001]);
    s.advance(30);
    let log = s.take_log();
    no_reset(&log);
    for frame in frames(&log, Sop::Sop) {
        assert_eq!(
            plain(&frame),
            source_frame(VDM, 0b01, 0, &[0xff00_8081]),
            "only a NAK is allowed"
        );
    }
}

// 8.3: VDMs are ignored until there is an Explicit Contract
#[test]
fn vdm_before_the_first_contract_is_ignored() {
    let mut s = Session::new(Port::default(), config());
    s.until(400, to_sink(Data(SOURCE_CAPABILITIES)));
    s.take_log();
    s.data(VDM, &[IDENTITY_REQ]);
    s.advance(5);
    s.data(REQUEST, &[SINK.spr]);
    let log = serve_until(&mut s, SINK, 400, "a contract", contracted);
    never(&log, "a response to the VDM", to_sink(Data(VDM)));
    no_reset(&log);
}

// Structured VDMs sent by the source.

/// A UFP with Alternate Modes (Table 6.34, B26).
const MODAL_SINK: [u32; 5] = [
    IDENTITY_ACK,
    0x5440_1234,
    0x0000_0000,
    0x5678_0001,
    0x6100_0010,
];

fn respond(port: &Port, target: DiscoveryTarget, objects: &[u32]) {
    match target {
        DiscoveryTarget::Partner => port.data(VDM, objects),
        DiscoveryTarget::Cable => port.plug(VDM, objects),
    }
}

fn vdm_request(target: DiscoveryTarget, vdm_header: u32) -> Vec<u8> {
    match target {
        DiscoveryTarget::Partner => source_frame(VDM, 0b10, 0, &[vdm_header]),
        DiscoveryTarget::Cable => cable_frame(VDM, &[vdm_header]),
    }
}

const TARGETS: [DiscoveryTarget; 2] = [DiscoveryTarget::Partner, DiscoveryTarget::Cable];

/// A contract in which `target` said that it supports Alternate Modes.
#[track_caller]
fn modal(target: DiscoveryTarget) -> Session {
    let (mut s, query, ack) = match target {
        DiscoveryTarget::Partner => (contract(), Query::Identity, MODAL_SINK.to_vec()),
        DiscoveryTarget::Cable => (
            cabled(CABLE_ACTIVE),
            Query::CableIdentity,
            CABLE_ACTIVE.ack(),
        ),
    };
    ask(&mut s, query);
    respond(&s, target, &ack);
    reply(&mut s);
    s
}

/// Discover the one SVID 8087h.
#[track_caller]
fn one_svid(s: &mut Session, target: DiscoveryTarget) -> DiscoveredSvid {
    ask(s, Query::Svids(target));
    respond(s, target, &[0xff00_a842, 0x8087_0000]);
    let Reply::Svids(page) = reply(s) else {
        panic!("expected Svids")
    };
    assert!(!page.more(), "a page that ends with 0000h is the last");
    page.iter().next().unwrap()
}

// 8.6.1.1, 9.2.22.1, Table 8.1
#[test]
fn sink_identity_is_asked_on_sop_and_every_answer_is_reported() {
    let mut s = contract();
    let (_, frame) = ask(&mut s, Query::Identity);
    assert_eq!(frame, source_frame(VDM, 0b10, 0, &[IDENTITY_REQ]));
    s.data(VDM, &MODAL_SINK);
    let Reply::Identity(identity) = reply(&mut s) else {
        panic!("expected Identity")
    };
    assert_eq!(identity.objects(), MODAL_SINK);
    drop(s);

    for (response, expected) in [
        (IDENTITY_NAK, Reply::IdentityNak),
        (IDENTITY_BUSY, Reply::IdentityBusy),
    ] {
        let mut s = contract();
        ask(&mut s, Query::Identity);
        s.data(VDM, &[response]);
        assert_eq!(reply(&mut s), expected);
        still_ready(&mut s);
    }
}

// 8.5: a port without Structured VDMs answers Not_Supported
#[test]
fn sink_without_structured_vdms_is_no_error() {
    let mut s = contract();
    ask(&mut s, Query::Identity);
    s.control(NOT_SUPPORTED);
    s.advance(15);
    let log = s.take_log();
    assert_eq!(events(&log), [Event::NotSupported]);
    no_reset(&log);
}

// 7.31.11.1: tVDMSenderResponse 24 to 50 ms, then PE_SRC_Ready (8.6)
#[test]
fn unanswered_identity_request_times_out_without_a_reset() {
    let mut s = contract();
    times_out(&mut s, Query::Identity, 24);
    still_ready(&mut s);
}

// 7.31.11.4: at least 50 ms between BUSY and the next attempt
#[test]
fn busy_sink_is_not_asked_again_within_50_ms() {
    let mut s = contract();
    ask(&mut s, Query::Identity);
    s.data(VDM, &[IDENTITY_BUSY]);
    s.poll();
    let answered = embassy_time::Instant::now().as_millis();
    assert_eq!(reply(&mut s), Reply::IdentityBusy);
    s.command(Command::Query(Query::Identity));
    s.advance(200);
    for sent in times(&s.take_log(), to_sink(Data(VDM))) {
        assert!(
            sent - answered >= 50,
            "Discover Identity repeated {} ms after BUSY",
            sent - answered
        );
    }
}

// 8.5.1: the discovered version is used until Detach or Hard Reset
#[test]
fn discovery_goes_on_in_the_version_of_the_identity_ack() {
    for (version, svids) in [(0xff00_a041, 0xff00_a002), (0xff00_8041, 0xff00_8002)] {
        let mut s = contract();
        ask(&mut s, Query::Identity);
        let mut ack = MODAL_SINK;
        ack[0] = version;
        s.data(VDM, &ack);
        reply(&mut s);
        let (_, frame) = ask(&mut s, Query::Svids(DiscoveryTarget::Partner));
        assert_eq!(
            frame,
            source_frame(VDM, 0b10, 0, &[svids]),
            "after an ACK with header {version:#010x}"
        );

        s.hard_reset();
        serve(&mut s, SINK, 3_000);
        let (_, frame) = ask(&mut s, Query::Identity);
        assert_eq!(
            frame,
            source_frame(VDM, 0b10, 0, &[IDENTITY_REQ]),
            "expected SVDM 2.1 again after a Hard Reset"
        );
    }
}

// 6.4.12.3.1, B26: SVIDs only from a product with Alternate Modes
#[test]
fn svids_are_not_asked_without_a_modal_identity() {
    let mut s = contract();
    refused(
        &mut s,
        Command::Query(Query::Svids(DiscoveryTarget::Partner)),
    );
    ask(&mut s, Query::Identity);
    let mut ack = MODAL_SINK;
    ack[1] &= !(1 << 26);
    s.data(VDM, &ack);
    reply(&mut s);
    refused(
        &mut s,
        Command::Query(Query::Svids(DiscoveryTarget::Partner)),
    );
}

// 8.6.2, 8.6.3, Tables 6.33 and 6.55
#[test]
fn svids_and_modes_are_discovered_on_sop_and_sop_prime() {
    for target in TARGETS {
        let mut s = modal(target);
        let (_, frame) = ask(&mut s, Query::Svids(target));
        assert_eq!(frame, vdm_request(target, 0xff00_a802));
        respond(&s, target, &[0xff00_a842, 0x8087_0000]);
        let Reply::Svids(page) = reply(&mut s) else {
            panic!("expected Svids")
        };
        let ids: Vec<_> = page.iter().collect();
        assert_eq!(ids.len(), 1);
        assert_eq!((ids[0].id(), ids[0].target()), (0x8087, target));

        let (_, frame) = ask(&mut s, Query::Modes(ids[0]));
        assert_eq!(frame, vdm_request(target, 0x8087_a803));
        respond(&s, target, &[0x8087_a843, 1, 2]);
        let Reply::Modes(svid, modes) = reply(&mut s) else {
            panic!("expected Modes")
        };
        assert_eq!(svid, ids[0]);
        assert_eq!(modes.vdos(), [1, 2]);
        still_ready(&mut s);
    }
}

// 6.4.12.4: twelve SVIDs per ACK, repeat until one ends with 0000h
#[test]
fn full_svid_page_is_followed_by_another_request() {
    let target = DiscoveryTarget::Partner;
    let mut s = modal(target);
    ask(&mut s, Query::Svids(target));
    let full = [
        0xff00_a842,
        0x0001_0002,
        0x0003_0004,
        0x0005_0006,
        0x0007_0008,
        0x0009_000a,
        0x000b_000c,
    ];
    s.data(VDM, &full);
    let Reply::Svids(page) = reply(&mut s) else {
        panic!("expected Svids")
    };
    assert_eq!(page.iter().count(), 12);
    assert!(page.more(), "expected more after twelve SVIDs");

    let (_, frame) = ask(&mut s, Query::Svids(target));
    assert_eq!(frame, vdm_request(target, 0xff00_a802));
    s.data(VDM, &[0xff00_a842, 0]);
    let Reply::Svids(page) = reply(&mut s) else {
        panic!("expected Svids")
    };
    assert_eq!(page.iter().count(), 0);
    assert!(!page.more());
}

// Table 8.1, 9.2.22.2, 9.2.22.3
#[test]
fn refused_discovery_is_reported_for_its_target() {
    for target in TARGETS {
        for (nak, reply_to_nak) in [
            (0x80, Reply::DiscoveryNak(target)),
            (0xc0, Reply::DiscoveryBusy(target)),
        ] {
            let mut s = modal(target);
            ask(&mut s, Query::Svids(target));
            respond(&s, target, &[0xff00_a802 | nak]);
            assert_eq!(reply(&mut s), reply_to_nak);
            drop(s);

            let mut s = modal(target);
            let svid = one_svid(&mut s, target);
            ask(&mut s, Query::Modes(svid));
            respond(&s, target, &[0x8087_a803 | nak]);
            assert_eq!(reply(&mut s), reply_to_nak);
        }
    }
}

// 8.6: a response has the SVID of its request
#[test]
fn modes_of_another_svid_are_not_accepted() {
    let target = DiscoveryTarget::Partner;
    let mut s = modal(target);
    let svid = one_svid(&mut s, target);
    ask(&mut s, Query::Modes(svid));
    s.take_log();
    s.data(VDM, &[0x1234_a843, 1]);
    let log = serve(&mut s, SINK, 100);
    never(&log, "a Reply or a Hard Reset", |op| {
        matches!(op, Op::HardReset | Op::Event(Event::Reply(_)))
    });
}

// 8.5.1: after a Hard Reset discovery starts over
#[test]
fn svid_from_before_a_hard_reset_is_stale() {
    let target = DiscoveryTarget::Partner;
    let mut s = modal(target);
    let svid = one_svid(&mut s, target);
    s.hard_reset();
    let log = serve(&mut s, SINK, 3_000);
    at(&log, "a new contract", contracted);
    refused(&mut s, Command::Query(Query::Modes(svid)));
}

// Alerts.

/// Over-temperature: event flag, temperature state and power limit agree.
const STATUS_OTP: [u8; 7] = [25, 6, 0, 0x04, 0x06, 0x10, 0];

fn otp_alert() -> SourceAlert {
    SourceAlert::new(Alert(1 << 27), Status::new(STATUS_OTP)).unwrap()
}

// 6.4.5, 9.2.8.1.2: without Get_Status back to Ready after tSenderResponse
#[test]
fn alert_without_get_status_ends_quietly() {
    let mut s = contract();
    s.status.set(Some(Status::new(STATUS_OK)));
    s.take_log();
    s.command(Command::SendAlert(SourceAlert::REDUCING_CAPABILITIES));
    s.advance(100);
    let log = s.take_log();
    announced(&log, "Alert", to_sink(Data(ALERT)));
    let sent: Vec<_> = frames(&log, Sop::Sop).iter().map(|f| plain(f)).collect();
    assert_eq!(sent, [source_frame(ALERT, 0b10, 0, &[0x8000_0005])]);
    assert_eq!(
        events(&log),
        [
            Event::AlertSent(SourceAlert::REDUCING_CAPABILITIES),
            Event::AlertFinished
        ]
    );
    let waited = at(&log, "AlertFinished", |op| {
        *op == Op::Event(Event::AlertFinished)
    }) - at(&log, "Alert", to_sink(Data(ALERT)));
    assert!(
        (27..=50).contains(&waited),
        "expected tSenderResponse (27 to 50 ms), got {waited} ms"
    );
    no_reset(&log);
    still_ready(&mut s);
}

// 7.15, 9.2.8.1.2, Tables 6.25 and 6.60: the flags of the event are in Status
#[test]
fn alert_is_followed_by_the_status_that_explains_it() {
    let mut s = contract();
    let status = Status::new(STATUS_OTP);
    s.status.set(Some(status));
    s.take_log();
    s.command(Command::SendAlert(otp_alert()));
    s.until(60, to_sink(Data(ALERT)));
    let mut log = s.take_log();
    s.control(GET_STATUS);
    s.advance(60);
    log.extend(s.take_log());
    let sent: Vec<_> = frames(&log, Sop::Sop).iter().map(|f| plain(f)).collect();
    assert_eq!(
        sent,
        [
            source_frame(ALERT, 0b10, 0, &[0x0800_0000]),
            source_block(STATUS, &STATUS_OTP)
        ]
    );
    let events = events(&log);
    assert_eq!(events.len(), 3, "unexpected events: {events:?}");
    for event in [
        Event::AlertSent(otp_alert()),
        Event::StatusSent(status),
        Event::AlertFinished,
    ] {
        assert!(
            events.contains(&event),
            "expected {event:?} among {events:?}"
        );
    }
    no_reset(&log);
}

// Table 7.9: the sink may ask for the battery instead of Status
#[test]
fn battery_alert_may_be_followed_by_get_battery_status() {
    let mut s = battery_contract();
    s.status.set(Some(Status::new([25, 8, 1, 0, 2, 0, 0])));
    s.take_log();
    let alert = SourceAlert::battery_change(first_battery());
    s.command(Command::SendAlert(alert));
    s.until(60, to_sink(Data(ALERT)));
    let sent = frames(&s.take_log(), Sop::Sop);
    assert_eq!(
        plain(&sent[0]),
        source_frame(ALERT, 0b10, 0, &[0x0210_0000]),
        "expected Battery Status Change for fixed battery 0"
    );
    sink_block(&s, GET_BATTERY_STATUS, &[0]);
    assert_eq!(
        answer(&mut s),
        source_frame(BATTERY_STATUS, 0b10, 0, &[0x0000_0600])
    );
}

// 7.14.1: event bits are cleared once the Alert has been sent, not before
#[test]
fn unacknowledged_alert_is_not_reported_as_sent() {
    let mut s = contract();
    s.status.set(Some(Status::new(STATUS_OTP)));
    s.take_log();
    s.tx_error.set(Some(TxError::NoGoodCrc));
    s.command(Command::SendAlert(otp_alert()));
    s.advance(60);
    let log = s.take_log();
    at(&log, "Alert", to_sink(Data(ALERT)));
    never(&log, "AlertSent without GoodCRC", |op| {
        matches!(op, Op::Event(Event::AlertSent(_)))
    });
}

// Table 7.4: a source that sends Alert must be able to answer Get_Status.
// PD 2.0 Table 6-3 has no Alert.
#[test]
fn alert_needs_a_status_and_a_pd3_partner() {
    let mut s = contract();
    refused(&mut s, Command::SendAlert(otp_alert()));
    drop(s);

    let mut s = pd2_contract();
    s.status.set(Some(Status::new(STATUS_OTP)));
    refused(&mut s, Command::SendAlert(otp_alert()));
}

// 9.2.8.4, Table 7.4: Alert is a message without an answer
#[test]
fn sink_alert_is_reported_and_not_answered() {
    let mut s = contract();
    s.take_log();
    s.data(ALERT, &[0x8000_0002]);
    s.advance(60);
    let log = s.take_log();
    assert_eq!(events(&log), [Event::Alert(Alert(0x8000_0002))]);
    never(&log, "an answer to Alert", |op| matches!(op, Op::Tx(..)));
    still_ready(&mut s);
}

// Chunking.

// 9.1.2.1: the policy engine answers once all chunks were collected. The timer
// of 7.31.15.1 is for ports without a chunking layer.
#[test]
fn unsupported_chunked_message_is_collected_before_not_supported() {
    let mut s = contract();
    s.take_log();
    s.chunk(SECURITY_REQUEST, 0, 30, &[0; 26]);
    let request = answer(&mut s);
    assert_eq!(msg(&request), Extended(SECURITY_REQUEST));
    assert_eq!(
        request[2..4],
        [0x00, 0x8c],
        "expected a request for chunk 1"
    );
    silent(&mut s, 10, "a message before the last chunk");
    s.chunk(SECURITY_REQUEST, 1, 30, &[0; 4]);
    assert_eq!(
        plain(&answer(&mut s)),
        source_frame(NOT_SUPPORTED, 0b10, 0, &[])
    );
    still_ready(&mut s);
}

// Table 6.57: Chunk Number 10 to 15, receiver Shall ignore this Message
#[test]
fn invalid_chunk_numbers_are_ignored() {
    let mut s = contract();
    for number in 10..=15 {
        s.chunk(GET_MANUFACTURER_INFO, number, 2, &[0, 0]);
        silent(&mut s, 60, "an answer to an invalid chunk number");
    }
    still_ready(&mut s);
}

// Table 6.57, Data Size: additional fields are ignored
#[test]
fn surplus_data_in_a_request_is_ignored() {
    let mut s = settled(Port::default(), with_vendor(), SINK);
    sink_block(&s, GET_MANUFACTURER_INFO, &[0, 0, 9, 9]);
    assert_eq!(
        answer(&mut s),
        source_block(MANUFACTURER_INFO, &[0x34, 0x12, 0x78, 0x56, b'P', 0])
    );
}

/// Ask for the EPR sink capabilities, answer with chunk 0 and return once
/// chunk 1 was requested.
#[track_caller]
fn half_a_transfer() -> (Session, Vec<u8>) {
    let mut s = before_epr();
    ask(&mut s, Query::EprSinkCapabilities);
    let (_, block) = epr_sink_block();
    s.chunk(EPR_SINK_CAPABILITIES, 0, 36, &block[..26]);
    let request = answer(&mut s);
    assert_eq!(msg(&request), Extended(EPR_SINK_CAPABILITIES));
    (s, block)
}

// 9.1.2.1.2.5: the missing chunk ends the transfer, partial data is no Reply
#[test]
fn missing_chunk_ends_the_query_without_a_hard_reset() {
    let (mut s, _) = half_a_transfer();
    let log = serve(&mut s, EPR, 400);
    never(&log, "a Reply or a Hard Reset", |op| {
        matches!(op, Op::HardReset | Op::Event(Event::Reply(_)))
    });
    at(&log, "QueryTimeout or Soft_Reset", |op| {
        *op == Op::Event(Event::QueryTimeout) || to_sink(Control(SOFT_RESET))(op)
    });
    still_ready(&mut s);
}

// 9.1.2.1.2.3: not the requested chunk
#[test]
fn wrong_chunk_is_a_protocol_error() {
    let (mut s, block) = half_a_transfer();
    s.chunk(EPR_SINK_CAPABILITIES, 2, 36, &block[26..]);
    s.advance(15);
    soft_reset_without_reply(&s.take_log());
}

// 9.1.2.1.2.5: another message aborts the transfer
#[test]
fn interrupted_transfer_delivers_nothing() {
    let (mut s, _) = half_a_transfer();
    s.control(GET_REVISION);
    let log = serve(&mut s, EPR, 400);
    never(&log, "a Reply or a Hard Reset", |op| {
        matches!(op, Op::HardReset | Op::Event(Event::Reply(_)))
    });
    still_ready(&mut s);
}

// State that must be kept, or forgotten, across errors and collisions.

fn port_with_identity(product: DfpProduct, port_number: u8) -> Port {
    let port = Port::default();
    port.identity.set(Some(PortIdentity {
        port_number,
        ..identity(product)
    }));
    port
}

#[test]
fn contradicting_descriptions_of_the_port_are_refused_before_power_is_on() {
    let country = || CountryInfo::new(CountryCode::new(*b"CN").unwrap(), &[7]).unwrap();
    let mut twice = Port::default();
    twice.countries = vec![country(), country()];
    let batteries = |info| {
        let mut config = config();
        config.extended.battery_info = info;
        config
    };
    let host = DfpProduct::Host(UsbData::Usb2);
    for (port, config, valid) in [
        (
            port_with_identity(DfpProduct::PowerBrick, 31),
            config(),
            true,
        ),
        (
            port_with_identity(DfpProduct::PowerBrick, 32),
            config(),
            false,
        ),
        (port_with_identity(host, 0), config(), false),
        (twice, config(), false),
        // An empty slot is fine if a battery can be put in.
        (Port::default(), batteries(0x10), true),
        (Port::default(), batteries(0x01), false),
    ] {
        let s = Session::new(port, config);
        assert_eq!(s.exit().is_none(), valid, "{config:?}");
        assert_eq!(s.take_log().is_empty(), !valid);
    }
}

// 4.4: a port that cannot supply VCONN still works, up to 3 A
#[test]
fn failure_to_supply_vconn_costs_only_the_cable_rating() {
    let port = port_100w();
    port.vconn_error.set(Some(TxError::Discarded));
    let mut s = settled(
        port,
        config_100w(CableConnection::Marked),
        SINK.with(CABLE_5A),
    );
    s.take_log();
    // The role stays with the port with Rp (§7.1.3), so the sink gets VCONN by
    // the usual way, and gives it back.
    give_vconn(&mut s);
    s.advance(100);
    own_swap(&mut s);
    s.control(ACCEPT);
    let log = serve(&mut s, SINK.with(CABLE_5A), 300);
    in_order(
        &log,
        &[
            ("VCONN on", &|op| *op == Op::Vconn(true)),
            ("VconnSource", &|op| {
                *op == Op::Event(Event::VconnSource(true))
            }),
            ("Discover Identity", &asks_identity),
        ],
    );
    assert_eq!(offered_ma(&offers(&log).pop().unwrap()), 5_000);
}

#[test]
fn vconn_failure_at_attach_is_reported() {
    let port = port_100w();
    port.vconn_error.set(Some(TxError::Discarded));
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let log = serve(&mut s, SINK.with(CABLE_5A), 900);
    at(&log, "VconnSource(false)", |op| {
        *op == Op::Event(Event::VconnSource(false))
    });
    never(&log, "a message to the plug", on_cable);
    assert_eq!(offered_ma(&offers(&log)[0]), 3_000);
}

// 9.2.3.1: nothing to wait for without an electronic marker
#[test]
fn first_offer_does_not_wait_without_a_marked_cable() {
    let mut s = Session::new(Port::default(), config());
    s.advance(20);
    let log = s.take_log();
    let on = at(&log, "vSafe5V", |op| *op == Op::Settled);
    let caps = to_sink(Data(SOURCE_CAPABILITIES));
    assert_eq!(at(&log, "Source_Capabilities", caps), on);
}

// 8.6.1.2.2: worth waiting for, within tFirstSourceCap
#[test]
fn first_offer_waits_for_a_plug_that_wakes_up_late() {
    let port = port_100w();
    port.plug_absent.set(true);
    let mut s = Session::new(port, config_100w(CableConnection::Marked));
    let peers = SINK.with(CABLE_5A);
    serve_until(&mut s, peers, 100, "Discover Identity", asks_identity);
    s.plug_absent.set(false);
    let caps = to_sink(Data(SOURCE_CAPABILITIES));
    let log = serve_until(&mut s, peers, 150, "Source_Capabilities", caps);
    assert_eq!(offered_ma(&offers(&log)[0]), 5_000);
}

// Table 4.7, tFirstSourceCap: a plug that only acknowledges costs tVDMSenderResponse
#[test]
fn plug_that_turns_silent_late_does_not_delay_the_first_offer() {
    for awake in (100..250).step_by(5) {
        let port = port_100w();
        port.plug_absent.set(true);
        let mut s = Session::new(port, config_100w(CableConnection::Marked));
        let on = s.until(20, |op| *op == Op::Settled);
        s.advance(awake);
        s.plug_absent.set(false);
        s.advance(300);
        let log = s.take_log();
        let first = at(
            &log,
            "Source_Capabilities",
            to_sink(Data(SOURCE_CAPABILITIES)),
        );
        assert!(first - on <= 250, "{} ms after vSafe5V", first - on);
    }
}

#[test]
fn update_while_offering_leads_to_one_offer() {
    let mut s = Session::new(Port::default(), config());
    s.sink_absent.set(true);
    s.advance(10);
    s.command(Command::UpdateOffer);
    s.advance(10);
    s.take_log();
    s.sink_absent.set(false);
    let log = serve(&mut s, SINK, 900);
    assert_eq!(offers(&log).len(), 1, "expected one offer: {log:#?}");
}

#[test]
fn offer_beyond_the_port_is_reported_and_not_advertised() {
    let mut s = contract();
    let before = pdo(5_000, 3_000).raw();
    s.offer
        .set(Offer::new(&[pdo(5_000, 3_000), pdo(9_000, 3_000)], &[]).unwrap());
    s.command(Command::UpdateOffer);
    let log = serve(&mut s, SINK, 200);
    assert!(events(&log).contains(&Event::InvalidCommand));
    let offered = offers(&log).pop().expect("a new negotiation");
    assert_eq!(words(&offered).len(), 1);
    assert_eq!(words(&offered)[0] & 0x000f_ffff, before);
}

fn stray_accept(s: &mut Session) -> Log {
    s.control(ACCEPT);
    serve(s, SINK, 300)
}

fn soft_resets(log: &[(u64, Op)]) -> usize {
    times(log, to_sink(Control(SOFT_RESET))).len()
}

// 9.2.5.1.2: a second error during recovery needs a Hard Reset, but recovery
// ends with the next answer to a Request
#[test]
fn an_error_after_recovery_gets_a_soft_reset_again() {
    let recovers = |s: &mut Session, what: &str| {
        for round in 0..3 {
            let log = stray_accept(s);
            assert_eq!(soft_resets(&log), 1, "{what}, round {round}");
            never(&log, "a Hard Reset", |op| *op == Op::HardReset);
        }
    };
    let mut s = contract();
    recovers(&mut s, "new contract");
    s.decision.set(Decision::Reject);
    recovers(&mut s, "contract kept after Reject");
    drop(s);

    let port = Port::default();
    port.decision.set(Decision::Reject);
    let mut s = Session::new(port, config());
    serve(&mut s, SINK, 300);
    recovers(&mut s, "Reject without a contract");
}

#[test]
fn an_error_during_recovery_gets_a_hard_reset() {
    let mut s = contract();
    s.control(ACCEPT);
    s.until(15, to_sink(Control(SOFT_RESET)));
    s.sink_id.set(0);
    s.take_log();
    s.sink_absent.set(true);
    s.control(ACCEPT);
    s.advance(50);
    let log = s.take_log();
    in_order(
        &log,
        &[
            ("Source_Capabilities", &to_sink(Data(SOURCE_CAPABILITIES))),
            ("Hard Reset", &|op| *op == Op::HardReset),
        ],
    );
    assert_eq!(soft_resets(&log), 0);
}

// 7.32.3: nHardResetCount applies to resets in a row
#[test]
fn hard_resets_are_counted_from_the_last_answered_offer() {
    let mut s = contract();
    let resets = |log: &Log| times(log, |op| *op == Op::HardReset).len();
    for _ in 0..4 {
        s.command(Command::HardReset);
        let log = serve(&mut s, SINK, 2_000);
        assert_eq!(resets(&log), 1);
        at(&log, "a contract", contracted);
    }
    s.sink_absent.set(true);
    s.command(Command::HardReset);
    let log = serve(&mut s, SINK, 20_000);
    assert_eq!(resets(&log), 3);
    assert!(matches!(s.exit(), Some(Error::NoResponse)));
}

// 7.31.3.3: an acknowledged offer stops the NoResponseTimer
#[test]
fn no_response_timer_stops_with_the_first_answer() {
    let port = Port::default();
    port.decision.set(Decision::Reject);
    let mut s = Session::new(port, config());
    s.command(Command::HardReset);
    serve(&mut s, SINK, 7_000);
    s.command(Command::UpdateOffer);
    let log = serve(&mut s, SINK, 300);
    no_reset(&log);
    assert_eq!(offers(&log).len(), 1);
}

const MISMATCH: u32 = 1 << 26;

// 7.9.2.1: a mismatch leads to a new offer only if there is more to offer
#[test]
fn mismatch_in_epr_mode_does_not_repeat_the_same_offer() {
    let mut s = before_epr();
    let mismatch = Peers {
        epr: [EPR.epr[0] | MISMATCH, EPR.epr[1]],
        ..EPR
    };
    enter(&mut s, mismatch);
    let log = serve(&mut s, mismatch, 300);
    never(&log, "another offer", |op| {
        to_sink(Extended(EPR_SOURCE_CAPABILITIES))(op)
    });
}

#[test]
fn displaced_offer_is_sent_later() {
    let mut s = settled(port_100w(), config_100w(CAPTIVE_5A), SINK);
    s.offer.set(Offer::new(&spr_100w()[..3], &[]).unwrap());
    s.data(REQUEST, &[SINK.spr | MISMATCH]);
    s.until(100, contracted);
    s.take_log();
    s.tx_error.set(Some(TxError::Discarded));
    let log = serve(&mut s, Peers { spr: 0, ..SINK }, 100);
    assert_eq!(
        offers(&log).len(),
        2,
        "expected a displaced and a repeated offer: {log:#?}"
    );
}

const CAPTIVE_5A: CableConnection = CableConnection::Captive {
    max_current: Ma(5_000),
    epr: false,
};

/// Issue a query whose first transmission is displaced.
fn displaced_query() -> Session {
    let mut s = contract();
    s.tx_error.set(Some(TxError::Discarded));
    ask(&mut s, Query::Status);
    s
}

// 9.2.5.1.1: the AMS that lost arbitration may be started again
#[test]
fn displaced_query_is_sent_later() {
    let mut s = displaced_query();
    s.until(100, to_sink(Control(GET_STATUS)));
    drop(s);

    // The frame that displaced it is answered first.
    let mut s = displaced_query();
    s.control(GET_REVISION);
    s.advance(100);
    let log = s.take_log();
    in_order(
        &log,
        &[
            ("Revision", &to_sink(Data(REVISION))),
            ("Get_Status", &to_sink(Control(GET_STATUS))),
        ],
    );
    assert!(!events(&log).contains(&Event::Interrupted));
    drop(s);

    // Only one command can wait.
    let mut s = displaced_query();
    s.command(Command::Query(Query::Revision));
    s.advance(100);
    let log = s.take_log();
    assert_eq!(events(&log)[0], Event::InvalidCommand);
    never(&log, "Get_Revision", to_sink(Control(GET_REVISION)));
    at(&log, "Get_Status", to_sink(Control(GET_STATUS)));
}

#[test]
fn sink_that_starts_before_a_query_is_served_first() {
    let mut s = contract();
    s.take_log();
    s.command(Command::Query(Query::Status));
    s.until(5, |op| *op == Op::Rp(Rp::SinkTxNg));
    s.control(GET_REVISION);
    s.advance(100);
    in_order(
        &s.take_log(),
        &[
            ("Revision", &to_sink(Data(REVISION))),
            ("Get_Status", &to_sink(Control(GET_STATUS))),
        ],
    );
}

// Table 7.1: traffic of the sink inside a chunked reply ends the query
#[test]
fn sink_that_interrupts_its_own_reply_is_served() {
    let (mut s, _) = half_a_transfer();
    s.take_log();
    s.control(GET_REVISION);
    s.advance(15);
    let log = s.take_log();
    no_reset(&log);
    assert_eq!(events(&log), [Event::Interrupted]);
    at(&log, "Revision", to_sink(Data(REVISION)));
}

// 9.2.26.2.3: the query is over once the plug had to be power-cycled
#[test]
fn query_to_a_lost_plug_is_reported_as_interrupted() {
    let mut s = cabled(CABLE_3A);
    s.plug_absent.set(true);
    s.take_log();
    s.command(Command::Query(Query::CableManufacturerInfo));
    s.advance(200);
    let log = s.take_log();
    assert_eq!(events(&log).last(), Some(&Event::Interrupted));
    let reset = log.iter().position(|(_, op)| *op == Op::CableReset);
    never(&log[reset.unwrap()..], "a message to the plug", on_cable);
}

// 8.6.1.2.1: tVCONNStable after VCONN came back
#[test]
fn plug_is_not_asked_within_50_ms_after_vconn() {
    let mut s = cabled(CABLE_3A);
    give_vconn(&mut s);
    s.advance(150);
    s.control(VCONN_SWAP);
    let on = s.until(50, |op| *op == Op::Vconn(true));
    s.command(Command::Query(Query::CableIdentity));
    let log = serve(&mut s, SINK.with(CABLE_3A), 200);
    let first = at(&log, "Soft_Reset or a query on SOP'", on_cable);
    assert!(first - on >= 50, "{} ms after VCONN", first - on);
    at(&log, "Discover Identity", asks_identity);
}

// 7.31.4.2 (tAMSRepeat)
#[test]
fn rejected_query_and_unsupported_alert_are_not_repeated_within_100_ms() {
    let alert = Command::SendAlert(otp_alert());
    let query = Command::Query(Query::SinkCapabilities);
    // Only PD 2.0 rejects a query (PD 2.0 Table 6-2).
    let sessions: [(fn() -> Session, _, _, _); 2] = [
        (pd2_contract, query, REJECT, Event::Rejected),
        (contract, alert, NOT_SUPPORTED, Event::NotSupported),
    ];
    for (session, command, answer, event) in sessions {
        let mut s = session();
        s.status.set(Some(Status::new(STATUS_OTP)));
        s.command(command);
        s.until(60, |op| matches!(op, Op::Tx(..)));
        s.control(answer);
        let refused = s.until(5, |op| *op == Op::Event(event));
        s.take_log();
        s.command(command);
        s.advance(300);
        let again = at(&s.take_log(), "the command", |op| matches!(op, Op::Tx(..)));
        assert!(again - refused >= 100, "{} ms", again - refused);
    }
}

// Table 7.4: only a sink sends Get_PPS_Status. An alert needs a status of the
// policy, not the empty one that a PPS port falls back to.
#[test]
fn pps_port_refuses_commands_it_cannot_back() {
    let mut s = pps_contract();
    refused(&mut s, Command::Query(Query::PpsStatus));
    refused(&mut s, Command::SendAlert(otp_alert()));
}

// 7.19.4.3, Sink Modes (byte 17): B0 PPS charging
#[test]
fn offer_follows_the_modes_that_the_sink_reports() {
    let mut s = pps_contract();
    let mut caps = [0; 24];
    caps[10] = 1; // SKEDB Version 1.0
    ask(&mut s, Query::SinkCapabilitiesExtended);
    sink_block(&s, SINK_CAPS_EXTENDED, &caps);
    let log = serve(&mut s, SINK, 300);
    let without = words(&offers(&log).pop().expect("a smaller offer"));
    assert!(without.iter().all(|pdo| pdo >> 30 != 0b11));

    caps[17] = 1 << 0;
    ask(&mut s, Query::SinkCapabilitiesExtended);
    sink_block(&s, SINK_CAPS_EXTENDED, &caps);
    let log = serve(&mut s, SINK, 300);
    let with = words(&offers(&log).pop().expect("a larger offer"));
    assert!(with.iter().any(|pdo| pdo >> 28 == 0b1100));
}

// Table 6.67: only a PPS contract has a current limit mode
#[test]
fn current_limit_flag_is_only_sent_during_a_pps_contract() {
    // 9 V, 1 A, Operating Mode Flag (B3 of byte 3) set.
    let limited = PpsStatus([0xc2, 0x01, 20, 1 << 3]);
    let mut s = pps_contract();
    s.pps_status.set(limited);
    s.control(GET_PPS_STATUS);
    assert_eq!(
        answer(&mut s),
        source_block(PPS_STATUS, &[0xff, 0xff, 0xff, 0])
    );
    // 9 V at 2 A from the PPS after 5 V and 9 V.
    s.data(REQUEST, &[3 << 28 | 450 << 9 | 40]);
    s.until(400, contracted);
    s.control(GET_PPS_STATUS);
    assert_eq!(answer(&mut s), source_block(PPS_STATUS, &limited.0));
}

// 9.2.27: once both ports left, the exit is over
#[test]
fn exit_from_epr_mode_happens_once() {
    let mut s = in_epr(EPR);
    s.command(Command::ExitEpr);
    let log = serve(&mut s, EPR_AT_20V, 2_000);
    assert_eq!(times(&log, epr_mode(EXIT)).len(), 1);
    no_reset(&log);
}

// 7.1.4: a Cable Reset power-cycles the plug, so EPR entry may ask it again
#[test]
fn plug_that_was_reset_is_asked_again_for_epr() {
    let mut s = before_epr_with_unknown_cable();
    give_vconn(&mut s);
    let mut log = serve_until(&mut s, EPR, 300, "Cable Reset", |op| *op == Op::CableReset);
    let reset = log
        .iter()
        .position(|(_, op)| *op == Op::CableReset)
        .unwrap();
    log.drain(..reset);
    never(&log, "a message right after Cable Reset", on_cable);
    silent(&mut s, 200, "a message to a plug that was given up");
    s.plug_absent.set(false);
    enter(&mut s, EPR.with(CABLE_EPR));
}

// tEnterEPR of the sink is 450 ms at least
#[test]
fn plug_that_turns_silent_late_does_not_delay_the_end_of_epr_entry() {
    for awake in (250..450).step_by(5) {
        let mut s = before_epr_with_unknown_cable();
        s.data(EPR_MODE, &[ENTER]);
        s.poll();
        let start = embassy_time::Instant::now().as_millis();
        s.take_log();
        s.advance(awake);
        s.plug_absent.set(false);
        s.advance(500);
        let failed =
            |op: &Op| *op == Op::Event(Event::EnterFailed(EnterFailure::CableNotEprCapable));
        let failed = at(&s.take_log(), "EnterFailed", failed);
        assert!(failed - start <= 450, "{} ms", failed - start);
    }
}

// Informative answers show what the port can supply now
#[test]
fn informative_offers_are_current() {
    let less = Offer::new(&[pdo(5_000, 3_000), pdo(9_000, 2_000)], &[]).unwrap();
    // A port that guarantees 15 W and can manage 140 W.
    let config = Config {
        guaranteed_pdp: Mw(15_000),
        ..config_140w(CAPTIVE)
    };
    let mut s = settled(port_140w(), config, EPR);
    s.offer.set(less);
    s.control(GET_SOURCE_INFO);
    let info = words(&answer(&mut s))[0];
    assert_eq!(info >> 8 & 0xff, 18, "expected a present PDP of 18 W");
    s.offer.set(port_140w().offer.get());
    extended_control(&s, EPR_GET_SOURCE_CAP);
    s.until(15, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    s.chunk_request(EPR_SOURCE_CAPABILITIES, 1);
    s.advance(15);
    assert_eq!(epr_offer(&s.take_log()), EPR_OFFER);

    enter(&mut s, EPR);
    s.offer.set(less);
    s.control(GET_SOURCE_CAP);
    assert_eq!(words(&answer(&mut s)).len(), 2);
}

// 6.4.5.5: a sink that changed must be discovered again
#[test]
fn update_discovery_alert_makes_earlier_identities_stale() {
    let mut s = contract();
    ask(&mut s, Query::Identity);
    s.data(VDM, &MODAL_SINK);
    reply(&mut s);
    s.data(ALERT, &[1 << 12]);
    s.advance(20);
    refused(
        &mut s,
        Command::Query(Query::Svids(DiscoveryTarget::Partner)),
    );
}

#[test]
fn goodcrc_from_the_phy_is_ignored() {
    let mut s = contract();
    s.raw(Sop::Sop, &header(1, 0b10, 0, 0, false));
    silent(&mut s, 60, "a reaction to GoodCRC");
    still_ready(&mut s);
}

// 7.1.3: a Hard Reset voids what a PHY had received before it
#[test]
fn frame_from_before_a_hard_reset_is_dropped() {
    let mut s = contract();
    s.command(Command::HardReset);
    s.until(5, |op| *op == Op::HardReset);
    s.take_log();
    s.rx_age_ms.set(1);
    s.data(REQUEST, &[SINK.spr]);
    s.sink_id.set(0);
    let log = serve(&mut s, SINK, 1_500);
    no_soft_reset(&log);
    at(&log, "a contract", contracted);
}

#[track_caller]
fn no_soft_reset(log: &[(u64, Op)]) {
    assert_eq!(soft_resets(log), 0, "unexpected Soft_Reset in {log:#?}");
}

// 6.1.3.1: the Request fixes the revision, not what came before it
#[test]
fn only_the_request_fixes_the_revision() {
    let port = Port::default();
    port.revision.set(0b01);
    let mut s = Session::new(port, config());
    s.control(GET_SOURCE_CAP);
    s.until(20, to_sink(Data(SOURCE_CAPABILITIES)));
    s.take_log();
    s.revision.set(0b10);
    s.data(REQUEST, &[SINK.spr]);
    let log = serve(&mut s, SINK, 200);
    let accept = &frames(&log, Sop::Sop)[0];
    assert_eq!(plain(accept), source_frame(ACCEPT, 0b10, 0, &[]));
}

// Table 7.5, 6.1.3.2
#[test]
fn plug_can_decline_a_query() {
    let mut s = cabled(CABLE_3A);
    ask(&mut s, Query::CableManufacturerInfo);
    s.plug(NOT_SUPPORTED, &[]);
    s.advance(15);
    let log = s.take_log();
    no_reset(&log);
    assert_eq!(events(&log), [Event::NotSupported]);
}

// Table 7.5: only active cables report a revision and a status
#[test]
fn plug_is_not_asked_what_it_cannot_know() {
    let mut s = cabled(CABLE_3A);
    for query in [
        Query::CableRevision,
        Query::CableStatus(CablePlug::Near),
        Query::CableStatus(CablePlug::Far),
    ] {
        refused(&mut s, Command::Query(query));
    }
}

// 6.1.3.2, Table 6.1
#[test]
fn unknown_plug_is_asked_in_revision_2_in_a_pd2_contract() {
    let port = Port::default();
    port.revision.set(0b01);
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    serve_until(&mut s, SINK, 500, "a contract", contracted);
    let log = serve(&mut s, SINK, 200);
    let requests = frames(&log, Sop::SopPrime);
    assert!(!requests.is_empty());
    for frame in requests {
        assert_eq!(plain(&frame), [0x4f, 0x10, 0x01, 0x80, 0x00, 0xff]);
    }
}

// 8.6.1: a new request voids what the last answer allowed
#[test]
fn unanswered_identity_request_ends_discovery() {
    let mut s = contract();
    ask(&mut s, Query::Identity);
    s.data(VDM, &MODAL_SINK);
    reply(&mut s);
    ask(&mut s, Query::Identity);
    s.advance(100);
    refused(
        &mut s,
        Command::Query(Query::Svids(DiscoveryTarget::Partner)),
    );
}

// 9.2.5.1.1: also if the offer takes several chunks
#[test]
fn displaced_epr_offer_is_sent_later() {
    let mut s = in_epr(EPR);
    s.tx_error.set(Some(TxError::Discarded));
    s.command(Command::UpdateOffer);
    // The sink never saw the first one.
    s.until(50, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    let mut log = s.take_log();
    log.extend(serve(&mut s, EPR, 60));
    no_reset(&log);
    let first = |op: &Op| {
        to_sink(Extended(EPR_SOURCE_CAPABILITIES))(op)
            && matches!(op, Op::Tx(_, frame) if chunk_header(frame).0 == 0)
    };
    assert_eq!(times(&log, first).len(), 2);
}

// 9.2.5.1.2: the Soft_Reset that displaced ours is as good
#[test]
fn soft_reset_displaced_by_another_one_is_enough() {
    let mut s = contract();
    s.tx_error.set(Some(TxError::Discarded));
    s.control(ACCEPT);
    s.until(5, to_sink(Control(SOFT_RESET)));
    s.advance(5);
    s.take_log();
    s.sink_id.set(0);
    s.control(SOFT_RESET);
    let log = serve(&mut s, SINK, 200);
    never(&log, "a Hard Reset", |op| *op == Op::HardReset);
    no_soft_reset(&log);
    at(&log, "a contract", contracted);
}

// 7.31.16.2: silence is measured from the last exchange, whoever began it
#[test]
fn pps_watchdog_starts_again_with_a_new_offer() {
    let mut s = pps_contract();
    let pps = Peers {
        spr: 3 << 28 | 450 << 9 | 40,
        ..SINK
    };
    s.data(REQUEST, &[pps.spr]);
    s.advance(10_000);
    s.take_log();
    s.command(Command::UpdateOffer);
    let log = serve(&mut s, pps, 20_000);
    let contract = at(&log, "a contract", contracted);
    let reset = at(&log, "a Hard Reset", |op| *op == Op::HardReset);
    let silence = reset - contract;
    assert!((12_000..=15_000).contains(&silence), "{silence} ms");
}

// ---- Collisions and resets in the middle of something ----

// 9.2.5.1.1: capabilities come right after the Soft Reset, the exit later
#[test]
fn own_soft_reset_while_leaving_epr_mode_is_followed_by_an_offer() {
    let mut s = in_epr(EPR_AT_20V);
    s.advance(5);
    s.take_log();
    s.fail
        .borrow_mut()
        .push((Sop::Sop, EPR_MODE, TxError::NoGoodCrc));
    s.command(Command::ExitEpr);
    let log = serve(&mut s, EPR_AT_20V, 150);
    let after = log
        .iter()
        .position(|(_, op)| to_sink(Control(SOFT_RESET))(op))
        .unwrap();
    let next = frames(&log[after + 1..], Sop::Sop);
    assert_eq!(msg(&next[0]), Extended(EPR_SOURCE_CAPABILITIES), "{log:?}");
}

// 9.2.5.1.2
#[test]
fn soft_reset_while_leaving_epr_mode_is_followed_by_an_offer() {
    let mut s = in_epr(EPR_AT_20V);
    s.advance(5);
    s.take_log();
    s.command(Command::ExitEpr);
    s.advance(5);
    s.sink_id.set(0);
    s.control(SOFT_RESET);
    let log = serve(&mut s, EPR_AT_20V, 150);
    let next = frames(&log, Sop::Sop);
    assert_eq!(msg(&next[0]), Control(ACCEPT));
    assert_eq!(msg(&next[1]), Extended(EPR_SOURCE_CAPABILITIES), "{log:?}");
}

fn status() -> Status {
    let mut b = [0; pd_message::status::STATUS_LEN];
    b[1] = 1 << 4;
    Status::new(b)
}

fn pps_reset_after(exchange: impl Fn(&mut Session), what: &str) {
    let mut s = pps_contract();
    s.data(REQUEST, &[3 << 28 | (9_000 / 20) << 9 | 40]);
    s.until(400, contracted);
    s.advance(9_000);
    exchange(&mut s);
    let resumed = embassy_time::Instant::now().as_millis();
    s.take_log();
    let reset = s.until(16_000, |op| *op == Op::HardReset);
    assert!(
        (12_000..=15_000).contains(&(reset - resumed)),
        "{what}: {} ms",
        reset - resumed
    );
}

// 7.31.16.2: every exchange counts, whoever starts it
#[test]
fn not_supported_restarts_the_pps_watchdog() {
    pps_reset_after(
        |s| {
            s.command(Command::Query(Query::Status));
            s.until(50, to_sink(Control(GET_STATUS)));
            s.control(NOT_SUPPORTED);
            s.until(5, |op| *op == Op::Event(Event::NotSupported));
        },
        "Not_Supported",
    );
}

#[test]
fn alert_restarts_the_pps_watchdog() {
    pps_reset_after(
        |s| {
            s.status.set(Some(status()));
            s.take_log();
            s.command(Command::SendAlert(SourceAlert::REDUCING_CAPABILITIES));
            s.until(150, |op| matches!(op, Op::Event(Event::AlertFinished)));
        },
        "Alert",
    );
}

#[test]
fn own_vconn_swap_restarts_the_pps_watchdog() {
    pps_reset_after(
        |s| {
            s.command(Command::SwapVconn);
            s.until(50, to_sink(Control(VCONN_SWAP)));
            s.control(ACCEPT);
            s.advance(5);
            s.control(PS_RDY);
            s.until(5, |op| *op == Op::Event(Event::VconnSource(false)));
        },
        "VCONN_Swap",
    );
}

#[test]
fn status_after_an_alert_restarts_the_pps_watchdog() {
    pps_reset_after(
        |s| {
            s.status.set(Some(status()));
            s.command(Command::SendAlert(SourceAlert::REDUCING_CAPABILITIES));
            s.until(50, to_sink(Data(ALERT)));
            s.control(GET_STATUS);
            s.until(50, |op| matches!(op, Op::Event(Event::AlertFinished)));
        },
        "Alert + Get_Status",
    );
}

// 7.30.2: a reduction must be announced, even one that comes between two chunks
#[test]
fn offer_that_changes_between_its_chunks_is_sent_again() {
    let mut s = in_epr(EPR);
    s.advance(5);
    s.take_log();
    s.command(Command::UpdateOffer);
    s.until(50, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    // The power drops after chunk 0 was built from the old offer.
    let avs = SourcePdo::EprAvs(EprAvs::new(Mv(15_000), Mv(28_000), Mw(112_000)));
    s.offer
        .set(Offer::new(&spr_100w(), &[pdo(28_000, 4_000), avs]).unwrap());
    s.command(Command::UpdateOffer);
    s.advance(2);
    s.chunk_request(EPR_SOURCE_CAPABILITIES, 1);
    s.take_log();
    s.until(5, to_sink(Extended(EPR_SOURCE_CAPABILITIES)));
    s.data(EPR_REQUEST, &EPR.epr);
    s.until(100, contracted);
    s.take_log();
    let log = serve(&mut s, EPR, 700);
    assert!(
        epr_offer(&log).contains(&pdo(28_000, 4_000).raw()),
        "{log:?}"
    );
}

// 7.30.7.1 with 7.3
#[test]
fn offer_after_epr_exit_survives_a_collision() {
    let mut s = in_epr(EPR_AT_20V);
    s.advance(5);
    s.take_log();
    s.fail
        .borrow_mut()
        .push((Sop::Sop, SOURCE_CAPABILITIES, TxError::Discarded));
    s.command(Command::ExitEpr);
    s.until(50, to_sink(Data(SOURCE_CAPABILITIES)));
    s.take_log();
    s.control(GET_REVISION);
    let log = serve(&mut s, EPR_AT_20V, 300);
    assert!(offers(&log).len() == 1, "{log:?}");
}

// 7.3
#[test]
fn query_is_not_repeated_after_a_late_frame() {
    let mut s = contract();
    s.command(Command::Query(Query::SinkCapabilities));
    s.until(50, to_sink(Control(GET_SINK_CAP)));
    s.take_log();
    s.advance(39);
    // Reception and timeout in the same millisecond.
    s.fail
        .borrow_mut()
        .push((Sop::Sop, REVISION, TxError::Discarded));
    s.control(GET_REVISION);
    s.advance(1);
    let log = serve(&mut s, SINK, 200);
    assert_eq!(
        times(&log, to_sink(Control(GET_SINK_CAP))).len(),
        0,
        "{log:?}"
    );
}

// 9.2.26.2: trouble with the plug stays with the plug
#[test]
fn displaced_cable_soft_reset_does_not_reset_the_sink() {
    for revision in [0b01, 0b10] {
        let port = Port::default();
        port.revision.set(revision);
        let mut s = settled(port, marked(), SINK.with(CABLE_3A));
        s.plug_revision.set(revision);
        s.take_log();
        s.fail
            .borrow_mut()
            .push((Sop::SopPrime, SOFT_RESET, TxError::Discarded));
        s.command(Command::Query(Query::CableIdentity));
        s.until(60, asks_identity);
        s.plug(PS_RDY, &[]);
        // A legal request that collides with the engine's SOP' Soft_Reset.
        s.until(15, to_plug(Control(SOFT_RESET)));
        s.control(GET_SOURCE_CAP);
        let log = serve(&mut s, SINK.with(CABLE_3A), 100);
        never(&log, "SOP reset", |op| {
            *op == Op::HardReset || to_sink(Control(SOFT_RESET))(op)
        });
        at(&log, "the offer", to_sink(Data(SOURCE_CAPABILITIES)));
        drop(s);
    }
}

// Table 6.1
#[test]
fn plug_stays_in_revision_2_after_a_vconn_swap() {
    let port = Port::default();
    port.revision.set(0b01);
    port.plug_absent.set(true);
    let mut s = Session::new(port, marked());
    serve_until(&mut s, SINK, 500, "a contract", contracted);
    s.advance(5);
    give_vconn(&mut s);
    s.plug_absent.set(false);
    s.plug_revision.set(0b10);
    s.control(VCONN_SWAP);
    let mut log = serve(&mut s, SINK.with(CABLE_3A), 300);
    log.retain(|(_, op)| on_cable(op));
    for (_, op) in &log {
        let Op::Tx(_, f) = op else { unreachable!() };
        // §6.1.3.2 allows the highest revision in the Soft_Reset after a swap.
        if f[0] & 0x1f != SOFT_RESET {
            assert_eq!(f[0] >> 6, 0b01, "Table 6.1: {log:x?}");
        }
    }
    assert!(!log.is_empty());
}

// 4.4: VCONN goes off in a Hard Reset, whatever caused it
#[test]
fn vconn_that_came_too_late_is_off_during_the_hard_reset() {
    let mut s = cabled(CABLE_3A);
    give_vconn(&mut s);
    s.advance(20);
    s.take_log();
    s.vconn_ms.set(50);
    s.control(VCONN_SWAP);
    s.until(100, |op| *op == Op::HardReset);
    s.vconn_ms.set(0);
    s.until(1_000, |op| *op == Op::VbusOn);
    s.advance(20);
    let log = s.take_log();
    in_order(
        &log,
        &[
            ("on", &|op| *op == Op::Vconn(true)),
            ("off", &|op| *op == Op::Vconn(false)),
            ("vbus", &|op| *op == Op::VbusOn),
        ],
    );
}

// 7.3, 8.6.1.2.1
#[test]
fn collision_with_the_first_discover_identity_is_no_error() {
    let port = Port::default();
    port.fail
        .borrow_mut()
        .push((Sop::SopPrime, VDM, TxError::Discarded));
    let mut s = Session::new(port, marked());
    let log = serve_until(&mut s, SINK.with(CABLE_3A), 900, "contract", contracted);
    no_reset(&log);
}

// Table 7.1 note 3, 9.2.21.5: VBUS does not move
#[test]
fn unexpected_message_in_a_vconn_swap_is_a_soft_reset() {
    let mut s = cabled(CABLE_3A);
    s.control(VCONN_SWAP);
    s.until(15, to_sink(Control(ACCEPT)));
    s.control(GET_REVISION);
    let log = serve(&mut s, SINK, 300);
    never(&log, "hard reset", |op| *op == Op::HardReset);
    at(&log, "Soft_Reset", to_sink(Control(SOFT_RESET)));
    at(&log, "a contract", contracted);
}

#[test]
fn soft_reset_in_a_vconn_swap_is_accepted() {
    let mut s = cabled(CABLE_3A);
    s.control(VCONN_SWAP);
    s.until(15, to_sink(Control(ACCEPT)));
    s.sink_id.set(0);
    s.control(SOFT_RESET);
    let log = serve(&mut s, SINK, 300);
    never(&log, "hard reset", |op| *op == Op::HardReset);
    at(&log, "Accept", to_sink(Control(ACCEPT)));
    at(&log, "a contract", contracted);
}

// 9.2.21.5: only silence is worth a Hard Reset
#[test]
fn missing_ps_rdy_in_a_vconn_swap_is_a_hard_reset() {
    let mut s = cabled(CABLE_3A);
    let start = embassy_time::Instant::now().as_millis();
    s.control(VCONN_SWAP);
    let reset = s.until(200, |op| *op == Op::HardReset);
    // tVCONNSourceTimeout
    assert!(
        (100..=200).contains(&(reset - start)),
        "{} ms",
        reset - start
    );
}

// 7.31.18.4 with 7.4.3: ask again after Wait, but not after Reject
#[test]
fn vconn_is_asked_for_again_after_wait() {
    for (answer, again) in [(WAIT, true), (REJECT, false)] {
        let mut s = before_epr_with_unknown_cable();
        keep_vconn(&mut s, answer);
        let log = serve(&mut s, EPR, 400);
        let swaps = times(&log, to_sink(Control(VCONN_SWAP))).len();
        assert_eq!(swaps, usize::from(again), "after answer {answer}");
        let returned = log.iter().any(|(_, op)| *op == Op::Vconn(true));
        assert_eq!(returned, again);
        // The application did not ask for anything.
        assert!(
            !events(&log)
                .iter()
                .any(|e| matches!(e, Event::Wait | Event::Rejected))
        );
    }
}

// 7.31.18.4: a sink that gives VCONN back itself is not asked for it, and the
// source does not give it away again
#[test]
fn vconn_that_came_back_is_not_swapped_again() {
    let mut s = before_epr_with_unknown_cable();
    give_vconn(&mut s);
    s.control(VCONN_SWAP);
    let log = serve(&mut s, EPR, 1_000);
    at(&log, "VCONN", |op| *op == Op::Vconn(true));
    never(&log, "VCONN_Swap", to_sink(Control(VCONN_SWAP)));
}

// 6.1.3.2: a plug that acknowledges but does not answer is asked in both
// revisions, and then left alone
#[test]
fn plug_that_never_answers_is_not_asked_forever() {
    let mut s = Session::new(Port::default(), marked());
    let log = serve(&mut s, SINK, 3_000);
    let asked: Vec<u8> = frames(&log, Sop::SopPrime)
        .iter()
        .map(|frame| frame[0] >> 6)
        .collect();
    assert_eq!(asked, [0b10, 0b10, 0b01, 0b01]);
    at(&log, "a contract", contracted);
}

/// A contract while the plug, silent so far, gets `wrong` answers.
fn faulty_plug(wrong: usize, accepts_reset: bool, then: Peers) -> Log {
    let mut s = before_epr_with_unknown_cable();
    s.plug_absent.set(false);
    s.take_log();
    let mut log = Log::new();
    for _ in 0..wrong {
        s.until(100, asks_identity);
        s.plug(PS_RDY, &[]);
        s.until(5, to_plug(Control(SOFT_RESET)));
        if accepts_reset {
            s.plug_id.set(0);
            s.plug(ACCEPT, &[]);
        }
        log.extend(s.take_log());
    }
    log.extend(serve(&mut s, then, 3_000));
    never(&log, "a reset of the sink", |op| {
        *op == Op::HardReset || to_sink(Control(SOFT_RESET))(op)
    });
    log
}

// 9.2.26.2.3: a plug that fails its Soft_Reset gets one Cable Reset, and then
// the background search leaves it alone
#[test]
fn faulty_plug_is_not_reset_again_and_again() {
    let silent = Peers { cable: None, ..EPR };
    let log = faulty_plug(1, false, silent);
    assert_eq!(times(&log, to_plug(Control(SOFT_RESET))).len(), 1);
    assert_eq!(times(&log, |op| *op == Op::CableReset).len(), 1);
    assert_eq!(times(&log, asks_identity).len(), 1);
}

// 9.2.26.2: after a successful Soft_Reset the plug may be asked again
#[test]
fn plug_is_asked_again_after_a_wrong_message() {
    let log = faulty_plug(1, true, EPR.with(CABLE_EPR));
    at(&log, "the identity", |op| {
        matches!(op, Op::Event(Event::Reply(Reply::CableIdentity(_))))
    });
    assert_eq!(times(&log, asks_identity).len(), 2);
    // But not forever.
    let log = faulty_plug(4, true, EPR.with(CABLE_EPR));
    assert_eq!(times(&log, asks_identity).len(), 4);
    never(&log, "Cable Reset", |op| *op == Op::CableReset);
}

// 7.31.12.4: the limit of 20 requests has no exception for a VCONN swap
#[test]
fn plug_that_was_given_up_stays_alone_after_a_vconn_swap() {
    let port = port_140w();
    port.plug_absent.set(true);
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    let log = serve(&mut s, EPR, 2_500);
    assert_eq!(times(&log, asks_identity).len(), 20);
    give_vconn(&mut s);
    s.advance(200);
    s.control(VCONN_SWAP);
    let log = serve(&mut s, EPR, 2_500);
    at(&log, "VCONN", |op| *op == Op::Vconn(true));
    never(&log, "a message to the plug", on_cable);
}

// 9.2.3.9: Hard Reset Signaling while VCONN is being switched on
#[test]
fn hard_reset_while_vconn_comes_up_is_served() {
    let port = Port::default();
    port.vconn_error.set(Some(TxError::HardReset));
    let mut s = Session::new(port, marked());
    let log = serve_until(&mut s, SINK.with(CABLE_3A), 2_500, "contract", contracted);
    in_order(
        &log,
        &[
            ("reset", &|op| *op == Op::Event(Event::HardReset)),
            ("VCONN off", &|op| *op == Op::Vconn(false)),
            ("VBUS off", &|op| *op == Op::VbusOff),
            ("VBUS on", &|op| *op == Op::VbusOn),
            ("VCONN on", &|op| *op == Op::Vconn(true)),
        ],
    );
}

// The same while VCONN comes back from the sink: the switch may be on already
#[test]
fn hard_reset_while_vconn_comes_back_turns_it_off() {
    let mut s = cabled(CABLE_3A);
    give_vconn(&mut s);
    s.advance(150);
    s.take_log();
    s.vconn_error.set(Some(TxError::HardReset));
    s.command(Command::SwapVconn);
    let log = serve(&mut s, SINK.with(CABLE_3A), 200);
    in_order(
        &log,
        &[
            ("reset", &|op| *op == Op::Event(Event::HardReset)),
            ("VCONN off", &|op| *op == Op::Vconn(false)),
            ("VBUS off", &|op| *op == Op::VbusOff),
        ],
    );
}

// 7.31.12.4: the limit counts requests in a row without a GoodCRC
#[test]
fn goodcrc_from_the_plug_restarts_the_count_of_unheard_requests() {
    let mut s = before_epr_with_unknown_cable();
    let silent = Peers { cable: None, ..EPR };
    let before = times(&serve(&mut s, silent, 500), asks_identity).len();
    assert!((5..19).contains(&before));
    s.plug_absent.set(false);
    s.until(100, asks_identity);
    s.plug_absent.set(true);
    s.take_log();
    let log = serve(&mut s, silent, 3_000);
    assert_eq!(times(&log, asks_identity).len(), 20);
}

// ---- Data role swap ----

/// After a DR_Swap that the source asked for.
#[track_caller]
fn become_ufp(s: &mut Session) {
    s.take_log();
    s.command(Command::SwapDataRole);
    s.until(60, to_sink(Control(DR_SWAP)));
    s.control(ACCEPT);
    s.until(5, |op| *op == Op::Event(Event::DataRole(DataRole::Ufp)));
    s.sink_dfp.set(true);
    s.take_log();
}

// 7.12.1, 9.2.20.1, Table 6.2; 7.1.3 for the way back
#[test]
fn data_role_follows_the_swap_until_a_hard_reset() {
    let mut s = contract();
    become_ufp(&mut s);
    assert_eq!(s.data_role.get(), DataRole::Ufp);
    s.control(GET_REVISION);
    s.until(15, to_sink(Data(REVISION)));
    let sent = s.take_tx();
    assert_eq!(sent[0][0] & 1 << 5, 0, "still a DFP header");
    s.command(Command::HardReset);
    s.until(5, |op| *op == Op::Event(Event::DataRole(DataRole::Dfp)));
    s.sink_dfp.set(false);
    assert_eq!(s.data_role.get(), DataRole::Dfp);
    s.sink_id.set(0);
    serve_until(&mut s, SINK, 2_500, "a contract", contracted);
}

#[test]
fn sink_can_swap_data_roles_only_with_permission() {
    let mut s = contract();
    s.control(DR_SWAP);
    s.until(15, to_sink(Control(REJECT)));
    s.accept_data.set(true);
    s.control(DR_SWAP);
    s.until(15, to_sink(Control(ACCEPT)));
    assert_eq!(s.data_role.get(), DataRole::Ufp);
}

// 9.2.26.2.4: only a DFP can send Cable Reset
#[test]
fn ufp_needs_a_hard_reset_for_a_faulty_plug() {
    let mut s = cabled(CABLE_3A);
    become_ufp(&mut s);
    s.plug_absent.set(true);
    s.command(Command::Query(Query::CableManufacturerInfo));
    s.until(100, |op| *op == Op::HardReset);
    never(&s.take_log(), "Cable Reset", |op| *op == Op::CableReset);
}

// Table 6.8, bit 25
#[test]
fn dual_role_data_is_advertised() {
    for dual_role_data in [false, true] {
        let config = Config {
            dual_role_data,
            ..config()
        };
        let mut s = Session::new(Port::default(), config);
        s.until(500, to_sink(Data(SOURCE_CAPABILITIES)));
        let caps = words(&s.take_tx().pop().expect("an offer"));
        assert_eq!(caps[0] >> 25 & 1 == 1, dual_role_data);
    }
}

// Figure 9.10: only a new MessageID voids a pending message
#[test]
fn answer_is_sent_again_if_only_a_repeat_displaced_it() {
    for (kind, objects, answer) in [
        (REQUEST, &[SINK.spr][..], ACCEPT),
        (GET_REVISION, &[], REVISION),
        (GET_SOURCE_INFO, &[], SOURCE_INFO),
    ] {
        let mut s = contract();
        let id = s.sink_id.get();
        s.fail
            .borrow_mut()
            .push((Sop::Sop, answer, TxError::Discarded));
        // The GoodCRC for the first one was lost.
        for _ in 0..2 {
            s.sink_id.set(id);
            match objects {
                [] => s.control(kind),
                _ => s.data(kind, objects),
            }
        }
        let log = serve(&mut s, SINK, 300);
        no_reset(&log);
        let sent = frames(&log, Sop::Sop);
        assert_eq!(sent[0][0] & 0x1f, answer);
        assert_eq!(
            sent[0], sent[1],
            "the same message, with the same MessageID"
        );
        still_ready(&mut s);
    }
}

// Table 7.3: whatever else came first voids the answer, and is served or void
#[test]
fn answer_is_not_repeated_after_a_new_message() {
    let mut s = contract();
    s.fail
        .borrow_mut()
        .push((Sop::Sop, REVISION, TxError::Discarded));
    s.control(GET_REVISION);
    s.control(GET_SOURCE_CAP);
    let log = serve(&mut s, SINK, 300);
    never(&log, "hard reset", |op| *op == Op::HardReset);
    assert_eq!(times(&log, to_sink(Data(REVISION))).len(), 1);
    assert_eq!(times(&log, to_sink(Control(SOFT_RESET))).len(), 1);
    assert_eq!(offers(&log).len(), 1);
    at(&log, "a contract", contracted);
}

// 7.3: the frame that displaced a Soft_Reset is void after it
#[test]
fn soft_reset_is_repeated_after_a_collision() {
    let mut s = contract();
    s.fail
        .borrow_mut()
        .push((Sop::Sop, SOFT_RESET, TxError::Discarded));
    s.control(ACCEPT); // unexpected
    s.until(5, to_sink(Control(SOFT_RESET)));
    s.control(GET_REVISION);
    let log = serve(&mut s, SINK, 300);
    never(&log, "hard reset", |op| *op == Op::HardReset);
    never(&log, "Revision", to_sink(Data(REVISION)));
    assert_eq!(times(&log, to_sink(Control(SOFT_RESET))).len(), 2);
    at(&log, "a contract", contracted);
}

// 9.1.2.4.1: PD communication is off until the Hard Reset is complete
#[test]
fn what_crosses_a_hard_reset_is_discarded() {
    let mut s = contract();
    s.command(Command::HardReset);
    s.until(5, |op| *op == Op::HardReset);
    s.advance(5);
    s.hard_reset();
    s.control(SOFT_RESET);
    s.sink_id.set(0);
    let log = serve(&mut s, SINK, 1_500);
    assert_eq!(times(&log, |op| *op == Op::VbusOff).len(), 1);
    assert_eq!(times(&log, |op| *op == Op::HardReset).len(), 1);
    no_soft_reset(&log);
    at(&log, "a contract", contracted);
}

// 7.31.18.4: tEPRSourceCableDiscovery includes the VCONN swap
#[test]
fn epr_source_takes_vconn_back_to_discover_the_plug_in_time() {
    let port = port_140w();
    port.plug_absent.set(true);
    let mut s = Session::new(port, config_140w(CableConnection::Marked));
    serve_until(&mut s, EPR, 500, "a contract", contracted);
    s.advance(2);
    give_vconn(&mut s);
    s.plug_absent.set(false);
    let log = serve(&mut s, EPR.with(CABLE_EPR), 2_000);
    at(
        &log,
        "Discover Identity within tEPRSourceCableDiscovery",
        asks_identity,
    );
}

// 9.2.5.1.2
#[test]
fn command_that_waits_during_a_soft_reset_is_sent_later() {
    let mut s = contract();
    s.take_log();
    s.command(Command::Query(Query::SinkCapabilities));
    s.advance(5);
    s.sink_id.set(0);
    s.control(SOFT_RESET);
    let log = serve(&mut s, SINK, 400);
    in_order(
        &log,
        &[
            ("Accept", &to_sink(Control(ACCEPT))),
            ("contract", &contracted),
            ("Get_Sink_Cap", &to_sink(Control(GET_SINK_CAP))),
        ],
    );
}

#[test]
fn request_that_displaces_the_first_discover_identity_is_answered() {
    let port = Port::default();
    port.fail
        .borrow_mut()
        .push((Sop::SopPrime, VDM, TxError::Discarded));
    let mut s = Session::new(port, marked());
    s.until(80, asks_identity);
    s.control(GET_SOURCE_CAP);
    let log = serve_until(&mut s, SINK.with(CABLE_3A), 1_500, "contract", contracted);
    never(&log, "hard reset", |op| *op == Op::HardReset);
    no_reset(&log);
}

// Table 7.1: the sink may object to anything but an offer after a Soft Reset
#[test]
fn soft_resets_of_both_ports_do_not_go_on_forever() {
    let mut s = in_epr(EPR_AT_20V);
    s.advance(5);
    s.take_log();
    s.command(Command::ExitEpr);
    s.advance(5);
    s.sink_id.set(0);
    s.control(SOFT_RESET);
    let (mut waiting, mut resets) = (true, 1);
    for _ in 0..2_000 {
        s.poll();
        for (_, op) in s.take_log() {
            let Op::Tx(Sop::Sop, f) = &op else { continue };
            match msg(f) {
                Extended(EPR_SOURCE_CAPABILITIES) => {
                    waiting = false;
                    EPR_AT_20V.react(&s, &op);
                }
                Control(ACCEPT) if waiting => {}
                _ if waiting => {
                    resets += 1;
                    s.sink_id.set(0);
                    s.control(SOFT_RESET);
                }
                _ => EPR_AT_20V.react(&s, &op),
            }
        }
        s.advance(1);
    }
    assert_eq!(resets, 1);
}
