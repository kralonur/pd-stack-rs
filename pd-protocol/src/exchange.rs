//! Message exchanges that span more than one frame. Every receive, including
//! a wait for a chunk, uses the same reset and deadline arbitration.

use core::future::Future;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Instant, Timer};
use pd_message::country::CountryInfo;
use pd_message::enter_usb::EnterUsb;
use pd_message::extended::chunk_count;
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::status::{BatterySnapshot, ManufacturerInfo, Status};
use pd_message::vdm::{IDENTITY_OBJECTS, SvdmVersion, SvidModes, VdmHeader};
use pd_message::{DataRole, SpecRevision};
use pd_phy::{Phy, RxError, TxError, TxMode};

use crate::link::{Contract, Crossed, Fault, Frame, Kept, Link, Packet, Receive};
use crate::modes::{
    ActiveModes, AltMode, ModeDecision, ModeError, ModeEvent, ModeTarget, VdmAnswer, VendorAnswer,
    VendorMessage,
};
use crate::payload::{PayloadAnswer, PayloadKind};
use crate::usb::{DataReset, UsbAnswer, UsbDecision};
use crate::{CablePlug, CableSyncError, Reply, timers};

/// What the shared exchanges tell the device policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    InvalidCommand,
    QueryTimeout,
    NotSupported,
    StatusSent(Status),
    VconnSource(bool),
    DataRole(DataRole),
    CableSyncFailed(CablePlug, CableSyncError),
    Mode(ModeEvent),
    EnterUsb(ModeTarget, UsbAnswer),
    DataReset(DataReset),
    PayloadSent(ModeTarget, PayloadKind),
    PayloadFailed(ModeTarget, PayloadKind),
    Reply(Reply),
}

/// The data of an extended message to send.
#[derive(Clone, Copy)]
pub(crate) enum Block<'a> {
    Bytes(&'a [u8]),
    /// Read from the policy for every chunk, instead of keeping a copy.
    Payload(PayloadKind),
}

/// The application waits for an event that says how this has ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Promise {
    Mode(AltMode),
    Payload(ModeTarget, PayloadKind),
}

/// Commands that no wait may hold up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Urgent {
    HardReset,
    /// This source has lost its power (§10.4).
    FastRoleSwap,
}

/// The local side of one port: its policy and static description.
pub trait Host {
    type Command: Copy;

    /// What the end of this command has to be reported for.
    fn promise(command: &Self::Command) -> Option<Promise>;

    /// Must be cancel-safe.
    fn command(&mut self) -> impl Future<Output = Self::Command>;

    fn urgent(&self, command: &Self::Command) -> Option<Urgent>;

    fn notify(&mut self, notice: Notice);

    /// May the port take this data role at the partner's request?
    fn accept_data_role(&mut self, role: DataRole) -> bool;

    /// Port identity for Get_Manufacturer_Info.
    fn manufacturer(&self) -> ManufacturerInfo;

    /// None for a slot that is not advertised.
    fn battery(&self, index: u8) -> Option<BatterySnapshot>;

    fn country_info(&self) -> &[CountryInfo];

    /// A block that is valid for the port's power role.
    fn status(&self) -> Option<Status>;

    /// Discover Identity ACK and its length. None sends NAK.
    fn identity(&self, version: SvdmVersion) -> Option<([u32; IDENTITY_OBJECTS], usize)>;

    /// The Alternate Modes this port offers as UFP.
    fn modes(&self) -> &[SvidModes<'_>];

    /// Enter this mode for the DFP, or say why not. Can be cancelled.
    fn enter_mode(&mut self, mode: AltMode, vdo: Option<u32>)
    -> impl Future<Output = ModeDecision>;

    /// Resolves once the pins of an exited mode are back in a safe state.
    fn pins_safe(&mut self) -> impl Future<Output = ()>;

    /// A structured command that an SVID of this port or an active mode defines.
    fn svid_command(&mut self, request: VdmHeader, vdos: &[u32])
    -> impl Future<Output = VdmAnswer>;

    fn vendor_message(&mut self, message: VendorMessage) -> VendorAnswer;

    /// The DFP wants this port to enter a USB mode.
    fn enter_usb(&mut self, request: EnterUsb) -> UsbDecision;

    /// Can the application reset its USB connection?
    fn data_reset(&self) -> bool;

    /// The payload to send now. Empty if there is none.
    fn payload(&self, target: ModeTarget, kind: PayloadKind) -> &[u8];

    fn payload_received(
        &mut self,
        from: ModeTarget,
        kind: PayloadKind,
        data: &[u8],
    ) -> PayloadAnswer;
}

/// How the partner answered an optional question.
#[derive(Debug)]
pub enum Answer<T> {
    Got(T),
    NotSupported,
    Rejected,
    /// Nothing in time. A late frame that starts a new AMS still needs service.
    Timeout(Option<Kept>),
}

/// How a request went out. Unlike the result itself, this can be kept over an
/// `.await` for free: a [`Fault`] may need code that drops it.
#[derive(Clone, Copy)]
pub(crate) enum Sent {
    Acknowledged,
    /// These may have arrived nevertheless.
    Discarded,
    Unacknowledged,
}

impl Sent {
    pub(crate) fn check<E>(sent: Result<(), Fault<E>>) -> Result<Self, Fault<E>> {
        match sent {
            Ok(()) => Ok(Self::Acknowledged),
            Err(Fault::Discarded) => Ok(Self::Discarded),
            Err(Fault::Unacknowledged) => Ok(Self::Unacknowledged),
            Err(fault) => Err(fault),
        }
    }
}

/// A [`Link`] together with the policy that owns it, for as long as one engine
/// serves the [`Connection`](crate::Connection).
pub struct Exchange<'l, 'a, P, H: Host> {
    pub link: &'l mut Link<'a, P>,
    pub host: H,
    /// One command that arrived during a wait, for revalidation when idle.
    pub queued: Option<H::Command>,
    /// Counts discovery passes per attach, not per reset or VCONN handoff:
    /// neither may revive old IDs.
    pub(crate) generation: &'l mut u32,
    pub(crate) modes: &'l mut ActiveModes,
    /// Next SVID to report to the partner (§8.6.2).
    pub(crate) svid_page: &'l mut usize,
}

impl<P: Phy, H: Host> Exchange<'_, '_, P, H> {
    /// Hard Reset preempts any wait (§9.2.4.8), and so does Fast Role Swap once
    /// there is an Explicit Contract (§9.2.20.6.1).
    pub fn preempt(&self, command: H::Command) -> Result<(), Fault<P::Error>> {
        match self.host.urgent(&command) {
            Some(Urgent::HardReset) => Err(Fault::HardRequested),
            Some(Urgent::FastRoleSwap) if self.link.contract != Contract::Default => {
                Err(Fault::FastRoleSwap)
            }
            _ => Ok(()),
        }
    }

    /// This command is over. Some promise an event, whatever ends them.
    pub fn failed(&mut self, command: &H::Command) {
        match H::promise(command) {
            // The mode may be active already: then the pins have to stay.
            Some(Promise::Mode(mode)) if !self.modes.contains(mode) => {
                let failed = ModeEvent::Failed(mode, ModeError::Interrupted);
                self.host.notify(Notice::Mode(failed));
            }
            Some(Promise::Payload(target, kind)) => {
                self.host.notify(Notice::PayloadFailed(target, kind));
            }
            _ => {}
        }
    }

    /// This command makes no sense now. Only while the port does nothing else:
    /// the event could also mean a payload under way.
    pub fn refuse(&mut self, command: H::Command) {
        self.host.notify(Notice::InvalidCommand);
        self.failed(&command);
    }

    /// Keep one command for later.
    fn enqueue(&mut self, command: H::Command) -> Result<(), Fault<P::Error>> {
        self.preempt(command)?;
        if self.queued.is_some() || self.host.urgent(&command).is_some() {
            self.host.notify(Notice::InvalidCommand);
        } else {
            self.queued = Some(command);
        }
        Ok(())
    }

    /// Poll reset requests even if SinkTxNG persists or another AMS owns the
    /// link (§9.2.4.8). Retain one normal command for revalidation in Ready.
    /// Only race cancel-safe reception, never an in-flight transmission.
    pub async fn wait_frame(
        &mut self,
        until: Instant,
        expected: Receive,
    ) -> Result<Frame, Fault<P::Error>> {
        // Embassy timers yield once even if overdue. Keep this timer alive
        // across commands so a busy policy cannot indefinitely defer expiry.
        let mut timeout = core::pin::pin!(async {
            if Instant::now() < until {
                Timer::at(until).await;
            }
        });
        loop {
            match select3(self.link.frame(expected), &mut timeout, self.host.command()).await {
                Either3::First(Ok(frame))
                    if matches!(expected, Receive::Answer | Receive::SprOffer(_))
                        && self.link.last_sop < until =>
                {
                    match self.link.set_aside(frame) {
                        Ok(first) => {
                            if let Some(first) = first {
                                self.pass_on(first);
                            }
                        }
                        Err(frame) => return Ok(frame),
                    }
                }
                Either3::First(frame) => return frame,
                Either3::Second(()) => return Err(Fault::Timeout),
                Either3::Third(command) => self.enqueue(command)?,
            }
        }
    }

    /// Give the policy a message that has crossed an exchange, while that still
    /// goes on. There is no way to answer it.
    pub(crate) fn pass_on(&mut self, crossed: Crossed) {
        match crossed.packet {
            Packet::Data(D::VendorDefined) => {
                let words = crossed.words.as_slice();
                let header = VdmHeader(words[0]);
                if header.is_structured() {
                    self.incoming_attention(header, &words[1..]);
                } else {
                    self.crossed_vendor(crossed.words);
                }
            }
            Packet::Extended(kind) => {
                if let Some(kind) = PayloadKind::from_type(kind) {
                    self.crossed_payload(kind, crossed.data());
                }
            }
            Packet::Data(..) | Packet::Control(_) => {}
        }
    }

    /// The same between two exchanges, see [`Receive::Idle`].
    pub async fn wait_idle(&mut self, until: Instant) -> Result<Frame, Fault<P::Error>> {
        loop {
            match self.wait_frame(until, Receive::Idle).await {
                Err(Fault::CableProtocol) => self.link.dismiss_answer(),
                result => return result,
            }
        }
    }

    /// Send a request that Accept, Reject or Wait answers. Such an answer proves
    /// that the request has arrived, even if its GoodCRC was lost: the partner
    /// has begun to act on it.
    pub async fn request(
        &mut self,
        kind: C,
        mode: TxMode,
    ) -> Result<Answer<Packet>, Fault<P::Error>> {
        let sent = Sent::check(self.link.control(kind, mode).await)?;
        self.accepted(sent).await
    }

    /// The same for a request that was just sent in another way.
    pub(crate) async fn accepted(&mut self, sent: Sent) -> Result<Answer<Packet>, Fault<P::Error>> {
        if let Sent::Acknowledged = sent {
            return self.answer(Receive::Answer, None, true).await;
        }
        let until = Instant::now() + timers::EARLY_ANSWER;
        match self.wait_frame(until, Receive::Sop).await {
            Ok(Frame::Complete(packet @ Packet::Control(C::Accept | C::Wait))) => {
                Ok(Answer::Got(packet))
            }
            Ok(Frame::Complete(Packet::Control(C::Reject))) => Ok(Answer::Rejected),
            Ok(frame) => Err(Fault::Displaced(self.link.keep(frame))),
            Err(Fault::Timeout) => Err(match sent {
                Sent::Discarded => Fault::Discarded,
                _ => Fault::Unacknowledged,
            }),
            Err(e) => Err(e),
        }
    }

    // Reception wins simultaneous wakeups: compare the actual GoodCRC EOP
    // with the deadline, not the time at which the executor resumed.
    pub async fn response_frame(
        &mut self,
        until: Instant,
        expected: Receive,
    ) -> Result<Frame, Fault<P::Error>> {
        let frame = self.wait_frame(until, expected).await?;
        let at = match frame {
            ref frame if frame.from_plug() => self.link.last_cable,
            // An intervening SOP message is not subject to a plug's deadline.
            _ if matches!(expected, Receive::Cable(..)) => {
                return Err(Fault::Intervening(self.link.keep(frame)));
            }
            _ => self.link.last_sop,
        };
        if at >= until {
            return Err(Fault::Timeout);
        }
        Ok(frame)
    }

    /// When expiry mandates Hard Reset, even a Soft_Reset or malformed SOP
    /// frame acknowledged at or after expiry cannot displace it. Preserve
    /// remote Hard Reset, Type-C error recovery and driver errors.
    pub async fn required_frame(
        &mut self,
        until: Instant,
        expected: Receive,
    ) -> Result<Frame, Fault<P::Error>> {
        match self.response_frame(until, expected).await {
            Err(Fault::Timeout) => Err(Fault::HardRequired),
            Err(Fault::SoftReceived(_) | Fault::Protocol | Fault::Intervening(_))
                if self.link.last_sop >= until =>
            {
                Err(Fault::HardRequired)
            }
            result => result,
        }
    }

    /// An unrelated chunk exchange cannot extend a power transition (§9.2.4.6).
    pub async fn control_response(&mut self, until: Instant) -> Result<C, Fault<P::Error>> {
        match self.required_frame(until, Receive::Sop).await? {
            Frame::Complete(Packet::Control(c)) => Ok(c),
            _ => Err(Fault::Protocol),
        }
    }

    /// A response that never needs more than one chunk, such as each step of
    /// EPR entry (§7.30.1). Expiry is left to the caller.
    pub async fn packet_response(&mut self, until: Instant) -> Result<Packet, Fault<P::Error>> {
        match self.response_frame(until, Receive::Answer).await? {
            Frame::Complete(packet) => Ok(packet),
            _ => Err(Fault::Protocol),
        }
    }

    /// The answer to an optional question that was just sent. Only `block` may
    /// arrive in several chunks. A timeout is reported, not a protocol error.
    pub async fn answer(
        &mut self,
        expected: Receive,
        block: Option<X>,
        may_reject: bool,
    ) -> Result<Answer<Packet>, Fault<P::Error>> {
        let deadline = self.link.response_deadline();
        match self.wait_frame(deadline, expected).await {
            Ok(frame) if self.link.last_sop >= deadline => Ok(Answer::Timeout(
                (!self.link.is_reply(&frame)).then(|| self.link.keep(frame)),
            )),
            Err(Fault::Timeout) => Ok(Answer::Timeout(None)),
            Ok(Frame::Complete(Packet::Control(C::Reject))) if may_reject => Ok(Answer::Rejected),
            Ok(Frame::Complete(Packet::Control(C::NotSupported)))
                if self.link.revision() == SpecRevision::Rev3 =>
            {
                Ok(Answer::NotSupported)
            }
            Ok(frame) if !may_reject && self.link.may_cross(&frame) => {
                Ok(Answer::Timeout(Some(self.link.keep(frame))))
            }
            Ok(Frame::More(kind, _)) if Some(kind) != block => Err(Fault::Protocol),
            other => Ok(Answer::Got(self.complete(other?, None).await?)),
        }
    }

    pub async fn extended(&mut self, kind: X, block: &[u8]) -> Result<(), Fault<P::Error>> {
        let block = Block::Bytes(block);
        self.send_block(kind, block, TxMode::Normal).await.map(drop)
    }

    /// False if the partner did not ask for the second chunk. `mode` is for the
    /// first one.
    pub(crate) async fn send_block(
        &mut self,
        kind: X,
        block: Block<'_>,
        mode: TxMode,
    ) -> Result<bool, Fault<P::Error>> {
        let mut number = 0;
        loop {
            if number != 0 {
                let deadline = self.link.last_sop + timers::CHUNK;
                match self.wait_frame(deadline, Receive::Sop).await {
                    // Only chunk zero may be acknowledged without a follow-up
                    // request: peers without chunking send Not_Supported later
                    // (§9.1.2.1.3.8). Later timeouts remain protocol errors.
                    Err(Fault::Timeout) if number == 1 => return Ok(false),
                    Ok(Frame::Complete(Packet::Control(C::NotSupported))) if number == 1 => {
                        self.host.notify(Notice::NotSupported);
                        return Ok(false);
                    }
                    Err(e) => return Err(e),
                    Ok(Frame::ChunkRequest(k, n))
                        if k == kind && n == number && self.link.last_sop < deadline => {}
                    Ok(Frame::ChunkRequest(..)) => return Err(Fault::Protocol),
                    Ok(other) => return Err(Fault::Intervening(self.link.keep(other))),
                }
            }
            let data = match block {
                Block::Bytes(data) => data,
                Block::Payload(kind) => self.host.payload(ModeTarget::Partner, kind),
            };
            let last = !self.link.chunked() || usize::from(number) + 1 >= chunk_count(data.len());
            // Only the first chunk can lose the bus to a new AMS.
            if number == 0 {
                self.link.send_extended(kind, number, data, mode).await?;
            } else {
                (self.link)
                    .send_extended(kind, number, data, TxMode::Normal)
                    .await
                    .map_err(Fault::during_ams)?;
            }
            if last {
                return Ok(true);
            }
            number += 1;
        }
    }

    /// Chunking restarts SenderResponseTimer (§9.2.2), not the independent
    /// SinkWaitCapTimer. The PE needs the whole advertisement (§9.1.2.1).
    pub async fn complete(
        &mut self,
        mut frame: Frame,
        wait_cap: Option<Instant>,
    ) -> Result<Packet, Fault<P::Error>> {
        while let Frame::More(kind, next) = frame {
            if wait_cap.is_some_and(|until| Instant::now() >= until) {
                return Err(Fault::HardRequired);
            }
            self.link
                .request_chunk(kind, next)
                .await
                .map_err(Fault::during_ams)?;
            let chunk_deadline = self.link.last_sop + timers::CHUNK;
            frame = if let Some(until) = wait_cap.filter(|&t| t <= chunk_deadline) {
                self.required_frame(until, Receive::Chunk(next)).await?
            } else {
                self.response_frame(chunk_deadline, Receive::Chunk(next))
                    .await
                    .map_err(Fault::during_ams)?
            };
        }
        match frame {
            Frame::Complete(packet) => Ok(packet),
            _ => Err(Fault::Protocol),
        }
    }

    /// Answer a received Soft_Reset, or send one and require Accept.
    pub async fn soft_reset(
        &mut self,
        received: Option<SpecRevision>,
    ) -> Result<(), Fault<P::Error>> {
        let id = self.link.next_id();
        self.link.reset_ids();
        if let Some(revision) = received {
            return self.link.accept_soft_reset(revision).await;
        }
        let mut sent = self.link.control(C::SoftReset, TxMode::Normal).await;
        if matches!(sent, Err(Fault::Discarded)) {
            // A frame came first, e.g. the answer to a message whose GoodCRC
            // was lost. The reset voids it, unless it is a reset as well.
            let until = Instant::now() + timers::RESPONSE;
            match self.wait_frame(until, Receive::Sop).await {
                Ok(_) | Err(Fault::Protocol) => {
                    self.link.reset_ids();
                    sent = self.link.control(C::SoftReset, TxMode::Normal).await;
                }
                Err(Fault::SoftReceived(revision)) => {
                    self.link.reset_ids();
                    return self.link.accept_soft_reset(revision).await;
                }
                Err(e) => sent = Err(e),
            }
        }
        if matches!(sent, Err(Fault::FastRoleSwap)) {
            self.link.restore_id(id);
        }
        sent?;
        match self.control_response(self.link.response_deadline()).await {
            Ok(C::Accept) => Ok(()),
            // Both ports reset at once. The request is served from any state
            // (§§9.2.5.1.2, 9.2.5.2.2).
            Err(Fault::SoftReceived(revision)) => {
                self.link.reset_ids();
                self.link.accept_soft_reset(revision).await
            }
            Ok(_) => Err(Fault::HardRequired),
            Err(e) => Err(e),
        }
    }

    /// Only at vSafe5V (§6.4.3). `mode` is BIST Data Object B31…28.
    pub async fn bist(&mut self, mode: u32) -> Result<(), Fault<P::Error>> {
        /// BIST Test Mode field (Table 6.23).
        const CARRIER: u32 = 0b0101;
        const TEST_DATA: u32 = 0b1000;
        match mode {
            CARRIER => match self.link.phy.transmit_bist_carrier().await {
                Ok(()) | Err(TxError::HardReset) => Err(Fault::HardReceived),
                Err(TxError::FastRoleSwap) => Err(Fault::FastRoleSwap),
                Err(TxError::Phy(e)) => Err(Fault::Phy(e)),
                Err(_) => Ok(()),
            },
            TEST_DATA => {
                // GoodCRC only, until hard reset (§6.4.3.1).
                loop {
                    let receive = self.link.phy.receive(&mut self.link.rx);
                    match select(receive, self.host.command()).await {
                        Either::First(Ok(_)) => continue,
                        Either::First(Err(RxError::HardReset)) => return Err(Fault::HardReceived),
                        Either::First(Err(RxError::FastRoleSwap)) => {
                            return Err(Fault::FastRoleSwap);
                        }
                        Either::First(Err(RxError::Phy(e))) => return Err(Fault::Phy(e)),
                        Either::Second(command) => {
                            self.preempt(command)?;
                            self.host.notify(Notice::InvalidCommand);
                        }
                    }
                }
            }
            _ => Ok(()),
        }
    }
}
