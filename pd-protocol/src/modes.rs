//! Alternate Modes and vendor messages (§§8.2–8.7, 9.2.22.4, 9.2.24 and
//! 9.2.25). A DFP enters and exits modes, a UFP or a cable plug follows. What a
//! mode does with the pins is up to the application.

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, with_timeout};
use pd_message::SpecRevision;
use pd_message::header::{ControlType as C, DataType as D};
use pd_message::message::Objects;
use pd_message::vdm::{
    CableKind, Command, CommandType, MAX_VDOS, SvdmVersion, SvidModes, VdmHeader,
};
use pd_phy::{Phy, TxMode};

use crate::exchange::{Exchange, Host, Notice};
use crate::link::{CableTx, Fault, Frame, Link, Packet, Phase, Receive};
use crate::{CablePlug, DiscoveredSvid, DiscoveryTarget, timers};

/// Object Position that names every active mode in Exit Mode (Table 6.33).
const ALL_MODES: u8 = 0b111;
/// SVID-specific command numbers (Table 6.33).
const SVID_COMMANDS: core::ops::RangeInclusive<u8> = 16..=31;
/// Modes that can be active at once, in the partner and both plugs together.
pub const MAX_ACTIVE_MODES: usize = 8;

/// Who shares an Alternate Mode with this port, or receives Enter_USB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeTarget {
    Partner,
    Cable(CablePlug),
}

impl ModeTarget {
    pub fn plug(self) -> Option<CablePlug> {
        match self {
            Self::Partner => None,
            Self::Cable(plug) => Some(plug),
        }
    }
}

/// One Alternate Mode of the partner or of a cable plug. If this port is the
/// UFP, it is a mode of this port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AltMode {
    pub target: ModeTarget,
    pub svid: u16,
    /// Position of its VDO in the Discover Modes ACK, from 1 to 6.
    pub position: u8,
}

/// A mode to enter. Built with [`DiscoveredSvid::enter`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModeEntry {
    svid: DiscoveredSvid,
    position: u8,
    plug: CablePlug,
    vdo: Option<u32>,
}

impl DiscoveredSvid {
    /// Enter the mode whose VDO has this position, from 1 to 6, in the answer
    /// to a mode query for this SVID. For a cable this means the near plug.
    pub fn enter(self, position: u8) -> ModeEntry {
        ModeEntry {
            svid: self,
            position,
            plug: CablePlug::Near,
            vdo: None,
        }
    }
}

impl ModeEntry {
    /// Address this plug of the cable. No effect for a mode of the partner.
    pub fn at(self, plug: CablePlug) -> Self {
        Self { plug, ..self }
    }

    /// The payload that some modes define for Enter Mode.
    pub fn with_vdo(self, vdo: u32) -> Self {
        Self {
            vdo: Some(vdo),
            ..self
        }
    }

    pub fn mode(self) -> AltMode {
        AltMode {
            target: match self.svid.target {
                DiscoveryTarget::Partner => ModeTarget::Partner,
                DiscoveryTarget::Cable => ModeTarget::Cable(self.plug),
            },
            svid: self.svid.id,
            position: self.position,
        }
    }
}

/// A structured command that the SVID of an active mode defines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SvidCommand {
    mode: AltMode,
    number: u8,
    vdos: Objects,
}

impl SvidCommand {
    /// None unless `number` is from 16 to 31 and there are at most six VDOs.
    pub fn new(mode: AltMode, number: u8, vdos: &[u32]) -> Option<Self> {
        (SVID_COMMANDS.contains(&number) && vdos.len() <= MAX_VDOS)
            .then(|| Objects::new(vdos))
            .flatten()
            .map(|vdos| Self { mode, number, vdos })
    }
}

/// An unstructured VDM (§8.4): the SVID in the upper half of the first object,
/// bit 15 clear, and the rest as the vendor likes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VendorMessage(Objects);

impl VendorMessage {
    /// `data` has 15 bits. None if a value is out of range.
    pub fn new(svid: u16, data: u16, vdos: &[u32]) -> Option<Self> {
        if data >> 15 != 0 || vdos.len() > MAX_VDOS {
            return None;
        }
        let mut words = [0; MAX_VDOS + 1];
        words[0] = u32::from(svid) << 16 | u32::from(data);
        words[1..=vdos.len()].copy_from_slice(vdos);
        Objects::new(&words[..=vdos.len()]).map(Self)
    }

    pub fn svid(&self) -> u16 {
        self.header().svid()
    }

    /// The 15 bits next to the SVID.
    pub fn data(&self) -> u16 {
        self.header().0 as u16
    }

    pub fn vdos(&self) -> &[u32] {
        &self.0.as_slice()[1..]
    }

    fn header(&self) -> VdmHeader {
        VdmHeader(self.0.as_slice()[0])
    }
}

/// What to do with Alternate Modes. Needs an Explicit Contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeCommand {
    /// Only as DFP. Put pins that the mode reconfigures into the USB Safe State
    /// first (§8.6.4). [`ModeEvent::Entered`] or [`ModeEvent::Failed`] follows,
    /// unless the engine returns the command or the mode is active already.
    Enter(ModeEntry),
    /// Only as DFP. [`ModeEvent::Exited`] follows, whatever the other side says.
    ///
    /// In PD 2.0 a Hard Reset follows if the other side answers neither ACK nor
    /// NAK (PD 2.0 §8.3.3.9.6.1).
    ///
    /// Only if the engine reports `Interrupted` instead does the mode stay
    /// active here. Send the command again then: a plug may have left the mode
    /// although a message from the partner displaced the exchange.
    Exit(AltMode),
    /// The same for all modes that are active in the partner or in one plug.
    ExitAll(ModeTarget),
    /// Tell the partner that an active mode needs service, optionally with a
    /// VDO that the mode defines. Not for cables.
    ///
    /// In PD 2.0 only as UFP, at most every 250 ms and ten times in ten seconds
    /// (PD 2.0 §6.4.4.3.6). The engine refuses more than that.
    Attention(AltMode, Option<u32>),
    /// [`ModeEvent::Answer`] follows, unless the partner does not answer or a
    /// Soft Reset ends the exchange. In
    /// PD 2.0 only as DFP. After [`VdmAnswer::Busy`] wait at least 50 ms.
    Svid(SvidCommand),
    /// Only as DFP, and only with the SVID of an active mode (§8.4). An answer
    /// arrives as [`ModeEvent::VendorMessage`].
    Vendor(ModeTarget, VendorMessage),
}

impl ModeCommand {
    /// The plug that the command addresses.
    pub fn plug(self) -> Option<CablePlug> {
        let target = match self {
            Self::Enter(entry) => entry.mode().target,
            Self::Exit(mode) | Self::Attention(mode, _) => mode.target,
            Self::Svid(command) => command.mode.target,
            Self::ExitAll(target) | Self::Vendor(target, _) => target,
        };
        target.plug()
    }
}

/// Why a mode was not entered. The pins go back to USB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeError {
    /// Do not ask again.
    Nak,
    /// Ask again after at least 50 ms (tVDMBusy).
    Busy,
    /// The other side knows no structured VDMs, or not this one.
    NotSupported,
    /// The other side may have entered the mode all the same. Exit it, or try
    /// again.
    Timeout,
    /// Other traffic or an error got in the way. As with [`Self::Timeout`], the
    /// other side may have entered the mode.
    Interrupted,
}

/// The answer to a [`SvidCommand`]. An ACK carries up to six VDOs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VdmAnswer {
    Ack(Objects),
    Nak,
    /// Not now, but later.
    Busy,
}

/// May the DFP's mode be entered?
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeDecision {
    /// The mode is entered: the pins are ready for it (§8.6.4).
    Entered,
    Nak,
    /// Not now, but later. PD 2.0 does not know this answer to Enter Mode, so a
    /// PD 2.0 partner gets NAK.
    Busy,
}

/// What to do with a [`VendorMessage`] from the DFP.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VendorAnswer {
    /// Nothing to say.
    Received,
    Reply(VendorMessage),
    NotSupported,
}

/// What happened to Alternate Modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeEvent {
    /// As DFP: the other side has entered the mode, so enter it now. As UFP:
    /// the policy has entered it, and the DFP was told.
    Entered(AltMode),
    /// The DFP's attempt failed. The mode is not active.
    Failed(AltMode, ModeError),
    /// The mode has ended, for whatever reason: Exit Mode, or a reset that ends
    /// all modes. Leave it at once. Every [`Self::Entered`] is followed by this,
    /// unless the port detaches first or fails.
    Exited(AltMode),
    /// The partner's mode needs service.
    Attention(AltMode, Option<u32>),
    AttentionSent(AltMode),
    /// The number of a [`SvidCommand`] and its answer.
    Answer(AltMode, u8, VdmAnswer),
    VendorMessage(ModeTarget, VendorMessage),
    VendorMessageSent(ModeTarget),
}

/// The modes in force. They outlive Soft_Reset, but no other reset.
#[derive(Default)]
pub(crate) struct ActiveModes([Option<AltMode>; MAX_ACTIVE_MODES]);

impl ActiveModes {
    fn iter(&self) -> impl Iterator<Item = AltMode> {
        self.0.iter().flatten().copied()
    }

    pub(crate) fn contains(&self, mode: AltMode) -> bool {
        self.iter().any(|m| m == mode)
    }

    fn has_room(&self) -> bool {
        self.0.contains(&None)
    }

    fn insert(&mut self, mode: AltMode) {
        if let Some(slot) = self.0.iter_mut().find(|slot| slot.is_none()) {
            *slot = Some(mode);
        }
    }

    fn has_svid(&self, target: ModeTarget, svid: u16) -> bool {
        self.iter().any(|m| m.target == target && m.svid == svid)
    }
}

/// nAttentionCount (PD 2.0 V1.3 Table 6-34).
const ATTENTION_COUNT: usize = 10;

/// When the last Attentions were sent, latest first. PD 2.0 §6.4.4.3.6 limits
/// their rate.
#[derive(Default)]
pub(crate) struct Attentions([Option<Instant>; ATTENTION_COUNT]);

impl Attentions {
    fn allowed(&self) -> bool {
        let now = Instant::now();
        let over = |at: Option<Instant>, pause| at.is_none_or(|at| now >= at + pause);
        over(self.0[0], timers::ATTENTION_SPACING)
            && over(self.0[ATTENTION_COUNT - 1], timers::ATTENTION_AVERAGE)
    }

    fn sent(&mut self, at: Instant) {
        self.0.rotate_right(1);
        self.0[0] = Some(at);
    }
}

impl<P: Phy, H: Host> Exchange<'_, P, H> {
    /// Are any modes active between the port partners?
    pub fn partner_modes(&self) -> bool {
        (self.modes.iter()).any(|m| m.target == ModeTarget::Partner)
    }

    /// Are any modes active at all? That rules out DR_Swap (§7.12.1).
    pub fn any_modes(&self) -> bool {
        self.modes.iter().next().is_some()
    }

    /// End some modes and tell the policy.
    pub fn end_modes(&mut self, which: impl Fn(AltMode) -> bool) {
        // What has crossed the end of its mode still belongs to it.
        if let Some(vdm) = self.link.take_vdm() {
            self.pass_on(vdm);
        }
        for slot in &mut self.modes.0 {
            if let Some(mode) = slot.take_if(|m| which(*m)) {
                self.host.notify(Notice::Mode(ModeEvent::Exited(mode)));
            }
        }
    }

    /// Is this command meaningful now? Not whether an AMS may start.
    pub fn can_command_mode(&self, command: ModeCommand) -> bool {
        let dfp = self.link.is_dfp();
        // There the DFP asks and the UFP only sends Attention (PD 2.0 §6.4.4.2).
        let legacy = self.link.revision() == SpecRevision::Rev2;
        let active = |mode| self.modes.contains(mode) && self.reachable(mode.target);
        let discovery = |target| match target {
            ModeTarget::Partner => Some(&self.link.discovery),
            ModeTarget::Cable(_) => self.link.cable.as_ref().map(|c| &c.discovery),
        };
        let rested = |target| discovery(target).is_some_and(|d| Instant::now() >= d.retry_at);
        match command {
            ModeCommand::Enter(entry) => {
                let mode = entry.mode();
                dfp && (1..=MAX_VDOS as u8).contains(&mode.position)
                    && self.modes.has_room()
                    && !self.modes.contains(mode)
                    && self.reachable(mode.target)
                    && rested(mode.target)
                    && discovery(mode.target)
                        .is_some_and(|d| d.phase == Phase::Modes(entry.svid.generation))
            }
            // Also after a failed entry: the responder may have entered.
            ModeCommand::Exit(mode) => {
                dfp && (1..=MAX_VDOS as u8).contains(&mode.position) && self.reachable(mode.target)
            }
            ModeCommand::ExitAll(target) => {
                dfp && self.reachable(target) && self.modes.iter().any(|m| m.target == target)
            }
            ModeCommand::Attention(mode, _) => {
                mode.target == ModeTarget::Partner
                    && active(mode)
                    && (!legacy || !dfp && self.link.attentions.allowed())
            }
            // Only the DFP talks to the cable about modes.
            ModeCommand::Svid(command) => {
                let target = command.mode.target;
                active(command.mode)
                    && (dfp || !legacy && target == ModeTarget::Partner)
                    && rested(target)
            }
            ModeCommand::Vendor(target, message) => {
                dfp && self.reachable(target) && self.modes.has_svid(target, message.svid())
            }
        }
    }

    /// Can this port talk to the plug? Discovery on SOP′ also speaks for SOP″
    /// (§8.7.1.2).
    pub(crate) fn reachable(&self, target: ModeTarget) -> bool {
        let ModeTarget::Cable(plug) = target else {
            return true;
        };
        let kind = self.link.cable.as_ref().map(|c| c.kind);
        match plug {
            CablePlug::Near => kind.is_some(),
            CablePlug::Far => {
                P::SOP_DOUBLE_PRIME
                    && matches!(
                        kind,
                        Some(Some(CableKind::Active {
                            second_controller: Some(true)
                        }))
                    )
            }
        }
    }

    /// Start the AMS of a command that passed [`Self::can_command_mode`]. A plug
    /// has to be synchronized first. False after Not_Supported: then no
    /// repetition for tAMSRepeat (§7.4.5).
    pub async fn command_mode(
        &mut self,
        command: ModeCommand,
        tx: TxMode,
    ) -> Result<bool, Fault<P::Error>> {
        self.link.limit_cable();
        match command {
            ModeCommand::Enter(entry) => self.enter_mode(entry, tx).await,
            ModeCommand::Exit(mode) => {
                self.exit_modes(mode.target, mode.svid, mode.position, tx)
                    .await
            }
            ModeCommand::ExitAll(target) => {
                let first = self.modes.iter().find(|m| m.target == target);
                match first {
                    Some(mode) => self.exit_modes(target, mode.svid, ALL_MODES, tx).await,
                    None => Ok(true),
                }
            }
            ModeCommand::Attention(mode, vdo) => {
                let header = self.request_header(mode, Command::Attention);
                let words = [header.0, vdo.unwrap_or_default()];
                let len = 1 + usize::from(vdo.is_some());
                self.link.data(D::VendorDefined, &words[..len], tx).await?;
                self.link.attentions.sent(self.link.last_sop);
                self.mode_event(ModeEvent::AttentionSent(mode));
                Ok(true)
            }
            ModeCommand::Svid(command) => self.svid_command(command, tx).await,
            ModeCommand::Vendor(target, message) => {
                self.vendor_message(target, message, tx).await?;
                Ok(true)
            }
        }
    }

    fn mode_event(&mut self, event: ModeEvent) {
        self.host.notify(Notice::Mode(event));
    }

    fn request_header(&self, mode: AltMode, command: Command) -> VdmHeader {
        let version = match mode.target {
            ModeTarget::Partner => self.link.discovery.version,
            ModeTarget::Cable(_) => (self.link.cable.as_ref())
                .map_or(SvdmVersion::V1_0, |cable| cable.discovery.version),
        };
        VdmHeader::structured(mode.svid, version, CommandType::Req, command)
            .at_position(mode.position)
    }

    /// Wait for tVDMBusy before the next request to this responder.
    fn busy(&mut self, target: ModeTarget) {
        let discovery = match target {
            ModeTarget::Partner => Some(&mut self.link.discovery),
            ModeTarget::Cable(_) => self.link.cable.as_mut().map(|c| &mut c.discovery),
        };
        if let Some(discovery) = discovery {
            discovery.retry_at = Instant::now() + timers::VDM_BUSY;
        }
    }

    /// PE_DFP_VDM_Mode_Entry_Request (§9.2.24.1).
    async fn enter_mode(&mut self, entry: ModeEntry, tx: TxMode) -> Result<bool, Fault<P::Error>> {
        let mode = entry.mode();
        let request = self.request_header(mode, Command::EnterMode);
        let vdos = entry.vdo.as_slice();
        let answer = self
            .vdm(mode.target, request, vdos, timers::MODE_ENTRY, tx)
            .await;
        let error = match answer {
            Ok(Ok(VdmAnswer::Ack(_))) => {
                self.modes.insert(mode);
                self.mode_event(ModeEvent::Entered(mode));
                return Ok(true);
            }
            Ok(Ok(VdmAnswer::Nak)) => ModeError::Nak,
            Ok(Ok(VdmAnswer::Busy)) => {
                self.busy(mode.target);
                ModeError::Busy
            }
            Ok(Err(error)) => error,
            Err(fault) if fault.unsent() => return Err(fault),
            // Figure 9.84, note 3: inform the policy, then serve the message.
            Err(fault) => {
                self.mode_event(ModeEvent::Failed(mode, ModeError::Interrupted));
                return Err(fault);
            }
        };
        self.mode_event(ModeEvent::Failed(mode, error));
        Ok(error != ModeError::NotSupported)
    }

    /// PE_DFP_VDM_Mode_Exit_Request (§9.2.24.2). The mode ends here whether the
    /// responder agrees, refuses or stays silent. Without ACK or NAK, PD 2.0 asks
    /// for a Hard Reset (PD 2.0 §8.3.3.9.6.1).
    async fn exit_modes(
        &mut self,
        target: ModeTarget,
        svid: u16,
        position: u8,
        tx: TxMode,
    ) -> Result<bool, Fault<P::Error>> {
        let mode = AltMode {
            target,
            svid,
            position,
        };
        let request = self.request_header(mode, Command::ExitMode);
        let was_active = self.modes.contains(mode);
        let result = self.vdm(target, request, &[], timers::MODE_EXIT, tx).await;
        if !matches!(&result, Err(fault) if fault.unsent()) {
            self.end_modes(|m| m.target == target && (position == ALL_MODES || m == mode));
            if position != ALL_MODES && !was_active {
                self.mode_event(ModeEvent::Exited(mode));
            }
        }
        match result? {
            Ok(VdmAnswer::Busy) | Err(ModeError::Timeout)
                if self.link.revision() == SpecRevision::Rev2 =>
            {
                Err(Fault::HardRequired)
            }
            answer => Ok(answer != Err(ModeError::NotSupported)),
        }
    }

    async fn svid_command(
        &mut self,
        command: SvidCommand,
        tx: TxMode,
    ) -> Result<bool, Fault<P::Error>> {
        let SvidCommand { mode, number, vdos } = command;
        let request = self.request_header(mode, Command::SvidSpecific(number));
        let answer = self
            .vdm(
                mode.target,
                request,
                vdos.as_slice(),
                timers::VDM_RESPONSE,
                tx,
            )
            .await?;
        match answer {
            Ok(answer) => {
                if answer == VdmAnswer::Busy {
                    self.busy(mode.target);
                }
                self.mode_event(ModeEvent::Answer(mode, number, answer));
            }
            Err(ModeError::NotSupported) => {
                self.host.notify(Notice::NotSupported);
                return Ok(false);
            }
            Err(_) => self.host.notify(Notice::QueryTimeout),
        }
        Ok(true)
    }

    /// The vendor decides whether there is an answer. One from the partner is a
    /// message like any other. A plug's can only be heard right away.
    async fn vendor_message(
        &mut self,
        target: ModeTarget,
        message: VendorMessage,
        tx: TxMode,
    ) -> Result<(), Fault<P::Error>> {
        let plug = match target {
            ModeTarget::Partner => {
                let words = message.0.as_slice();
                self.link.data(D::VendorDefined, words, tx).await?;
                self.mode_event(ModeEvent::VendorMessageSent(target));
                return Ok(());
            }
            ModeTarget::Cable(plug) => plug,
        };
        let vdos = Objects::new(message.vdos()).ok_or(Fault::Protocol)?;
        let sent = CableTx::Vdm(message.header(), vdos);
        self.link.send_cable(plug, sent, tx).await?;
        self.mode_event(ModeEvent::VendorMessageSent(target));
        let until = self.link.last_cable + timers::VDM_RESPONSE;
        match self.response_frame(until, Receive::Cable(plug, 0)).await {
            Ok(Frame::Cable(_, Packet::Data(D::VendorDefined)))
                if is_vendor(self.link.words(), message.svid()) =>
            {
                let words = self.link.words;
                self.mode_event(ModeEvent::VendorMessage(target, VendorMessage(words)));
                Ok(())
            }
            Ok(Frame::Cable(..) | Frame::CableMore(..)) => Err(Fault::CableProtocol),
            Err(Fault::Timeout) => Ok(()),
            Ok(frame) => Err(Fault::Intervening(self.link.keep(frame))),
            Err(e) => Err(e),
        }
    }

    /// One structured request and its answer. The inner error is one that the
    /// partner or a timer causes, without consequences for the protocol.
    async fn vdm(
        &mut self,
        target: ModeTarget,
        request: VdmHeader,
        vdos: &[u32],
        timeout: Duration,
        tx: TxMode,
    ) -> Result<Result<VdmAnswer, ModeError>, Fault<P::Error>> {
        let ModeTarget::Cable(plug) = target else {
            let mut words = [0; MAX_VDOS + 1];
            words[0] = request.0;
            words[1..=vdos.len()].copy_from_slice(vdos);
            let words = &words[..=vdos.len()];
            // As with a swap, an answer proves that the request has arrived,
            // and the responder has acted on it.
            let (until, lost) = match self.link.data(D::VendorDefined, words, tx).await {
                Ok(()) => (self.link.last_sop + timeout, None),
                Err(fault @ (Fault::Discarded | Fault::Unacknowledged)) => {
                    (Instant::now() + timers::EARLY_ANSWER, Some(fault))
                }
                Err(fault) => return Err(fault),
            };
            // Without a GoodCRC, anything else is what displaced the request.
            let expected = match lost {
                Some(_) => Receive::Sop,
                None => Receive::Answer,
            };
            return match self.wait_frame(until, expected).await {
                Ok(Frame::Complete(Packet::Data(D::VendorDefined)))
                    if answers(request, self.link.words()) =>
                {
                    Ok(if self.link.last_sop < until {
                        vdm_answer(self.link.words())
                    } else {
                        Err(ModeError::Timeout)
                    })
                }
                Ok(Frame::Complete(Packet::Control(C::NotSupported))) if lost.is_none() => {
                    Ok(Err(ModeError::NotSupported))
                }
                Ok(frame) if lost.is_some() => Err(Fault::Displaced(self.link.keep(frame))),
                // Too late for an answer, so this starts something new. For
                // Enter Mode see Figure 9.84, note 3.
                Ok(frame)
                    if self.link.last_sop >= until || request.command() == Command::EnterMode =>
                {
                    Err(Fault::Intervening(self.link.keep(frame)))
                }
                Ok(frame) => Err(self.link.unexpected(frame)),
                Err(Fault::Timeout) => lost.map_or(Ok(Err(ModeError::Timeout)), Err),
                Err(e) => Err(e),
            };
        };
        let vdos = Objects::new(vdos).ok_or(Fault::Protocol)?;
        self.link
            .send_cable(plug, CableTx::Vdm(request, vdos), tx)
            .await?;
        let until = self.link.last_cable + timeout;
        match self.response_frame(until, Receive::Cable(plug, 0)).await {
            Ok(Frame::Cable(header, packet)) => {
                let cable = self.link.cable.as_mut().ok_or(Fault::CableProtocol)?;
                if !cable.latch_revision(header) {
                    return Err(Fault::CableProtocol);
                }
                match packet {
                    Packet::Control(C::NotSupported)
                        if cable.revision == Some(SpecRevision::Rev3) =>
                    {
                        Ok(Err(ModeError::NotSupported))
                    }
                    Packet::Data(D::VendorDefined) if answers(request, self.link.words()) => {
                        Ok(vdm_answer(self.link.words()))
                    }
                    _ => Err(Fault::CableProtocol),
                }
            }
            Ok(Frame::CableMore(..)) => Err(Fault::CableProtocol),
            Err(Fault::Timeout) => Ok(Err(ModeError::Timeout)),
            Ok(frame) => Err(Fault::Intervening(self.link.keep(frame))),
            Err(e) => Err(e),
        }
    }

    // ---- Requests from the partner ----

    /// Unstructured VDMs belong to an active mode. Only a DFP starts such an
    /// exchange, so what a DFP receives is an answer (§8.4).
    pub(crate) async fn incoming_vendor(&mut self, words: Objects) -> Result<(), Fault<P::Error>> {
        let message = VendorMessage(words);
        let known = self.modes.has_svid(ModeTarget::Partner, message.svid());
        let answer = if known && self.link.is_dfp() {
            self.mode_event(ModeEvent::VendorMessage(ModeTarget::Partner, message));
            VendorAnswer::Received
        } else if known {
            self.host.vendor_message(message)
        } else {
            VendorAnswer::NotSupported
        };
        match answer {
            VendorAnswer::Received => Ok(()),
            VendorAnswer::Reply(reply) => {
                (self.link)
                    .data(D::VendorDefined, reply.0.as_slice(), TxMode::Normal)
                    .await
            }
            // PD 2.0 §6.4.4: ignore unrecognized unstructured VDMs.
            VendorAnswer::NotSupported if self.link.revision() == SpecRevision::Rev2 => Ok(()),
            VendorAnswer::NotSupported => self.unsupported().await,
        }
    }

    /// The answer of a UFP that has crossed another exchange.
    pub(crate) fn crossed_vendor(&mut self, words: Objects) {
        let message = VendorMessage(words);
        if self.modes.has_svid(ModeTarget::Partner, message.svid()) {
            self.mode_event(ModeEvent::VendorMessage(ModeTarget::Partner, message));
        }
    }

    /// Attention gets no answer, not even for an unknown mode (§8.6.6).
    pub(crate) fn incoming_attention(&mut self, header: VdmHeader, vdos: &[u32]) {
        let mode = AltMode {
            target: ModeTarget::Partner,
            svid: header.svid(),
            position: header.object_position(),
        };
        if self.modes.contains(mode) {
            self.mode_event(ModeEvent::Attention(mode, vdos.first().copied()));
        }
    }

    /// Everything about modes that needs an answer. NAK is the answer to
    /// whatever makes no sense (§8.6).
    pub(crate) async fn incoming_mode(
        &mut self,
        request: VdmHeader,
        vdos: &[u32],
        version: SvdmVersion,
    ) -> Result<(), Fault<P::Error>> {
        // PD 2.0 Table 6-41: a DFP is never the responder.
        let responder = self.link.revision() != SpecRevision::Rev2 || !self.link.is_dfp();
        let offered = (self.host.modes().iter())
            .find(|entry| entry.svid == request.svid())
            .copied();
        let answer = match request.command() {
            Command::DiscoverSvids
                if responder && request.svid() == pd_message::vdm::PD_SID && vdos.is_empty() =>
            {
                let modes = self.host.modes();
                if modes.is_empty() {
                    VdmAnswer::Nak
                } else {
                    let (words, len, next) = SvidModes::svids_ack(modes, self.svid_page, version);
                    let sent = self
                        .link
                        .data(D::VendorDefined, &words[..len], TxMode::Normal);
                    sent.await?;
                    self.svid_page = next;
                    return Ok(());
                }
            }
            Command::DiscoverModes if responder && vdos.is_empty() => match offered {
                Some(entry) => {
                    let (words, len) = entry.modes_ack(version);
                    let sent = self
                        .link
                        .data(D::VendorDefined, &words[..len], TxMode::Normal);
                    return sent.await;
                }
                None => VdmAnswer::Nak,
            },
            // Only a DFP may ask for these two (§8.5).
            Command::EnterMode if !self.link.is_dfp() => {
                let offers = offered.is_some_and(|entry| {
                    (1..=entry.vdos.len()).contains(&request.object_position().into())
                });
                if offers && vdos.len() <= 1 {
                    return self.incoming_enter(request, vdos.first(), version).await;
                }
                VdmAnswer::Nak
            }
            Command::ExitMode if !self.link.is_dfp() => self.incoming_exit(request).await?,
            Command::SvidSpecific(_)
                if responder
                    && (offered.is_some()
                        || self.modes.has_svid(ModeTarget::Partner, request.svid())) =>
            {
                let until = self.link.last_sop + timers::VDM_ANSWER;
                within(&mut self.link, until, self.host.svid_command(request, vdos))
                    .await?
                    .unwrap_or(VdmAnswer::Busy)
            }
            _ => VdmAnswer::Nak,
        };
        self.answer_vdm(request, version, answer).await
    }

    /// PE_UFP_VDM_Evaluate_Mode_Entry (§9.2.25.1). The mode is entered before
    /// the ACK (§8.6.4). A lost GoodCRC does not undo it: the DFP has most
    /// likely seen the ACK, and if not, it may enter or exit the mode again.
    async fn incoming_enter(
        &mut self,
        request: VdmHeader,
        vdo: Option<&u32>,
        version: SvdmVersion,
    ) -> Result<(), Fault<P::Error>> {
        let mode = AltMode {
            target: ModeTarget::Partner,
            svid: request.svid(),
            position: request.object_position(),
        };
        // The DFP has given up on an earlier attempt, or it would not ask.
        self.end_modes(|m| m == mode);
        let decision = if self.modes.has_room() {
            let until = self.link.last_sop + timers::MODE_ANSWER;
            within(
                &mut self.link,
                until,
                self.host.enter_mode(mode, vdo.copied()),
            )
            .await?
            .unwrap_or(ModeDecision::Busy)
        } else {
            ModeDecision::Busy
        };
        let answer = match decision {
            ModeDecision::Entered => VdmAnswer::Ack(Objects::default()),
            ModeDecision::Nak => VdmAnswer::Nak,
            // PD 2.0 §6.4.4.3.4 forbids BUSY.
            ModeDecision::Busy if self.link.revision() == SpecRevision::Rev2 => VdmAnswer::Nak,
            ModeDecision::Busy => VdmAnswer::Busy,
        };
        let sent = self.answer_vdm(request, version, answer).await;
        if decision == ModeDecision::Entered {
            self.modes.insert(mode);
            self.mode_event(ModeEvent::Entered(mode));
        }
        sent
    }

    /// PE_UFP_VDM_Mode_Exit (§9.2.25.2): never BUSY, and NAK only for a mode
    /// that is not active.
    async fn incoming_exit(&mut self, request: VdmHeader) -> Result<VdmAnswer, Fault<P::Error>> {
        let (svid, position) = (request.svid(), request.object_position());
        let affected = |m: AltMode| {
            m.target == ModeTarget::Partner
                && (position == ALL_MODES || (m.svid, m.position) == (svid, position))
        };
        if !self.modes.has_svid(ModeTarget::Partner, svid) || !self.modes.iter().any(affected) {
            return Ok(VdmAnswer::Nak);
        }
        self.end_modes(affected);
        // Late is better than never: the DFP leaves the mode in any case.
        let until = self.link.last_sop + timers::MODE_ANSWER;
        within(&mut self.link, until, self.host.pins_safe()).await?;
        Ok(VdmAnswer::Ack(Objects::default()))
    }

    async fn answer_vdm(
        &mut self,
        request: VdmHeader,
        version: SvdmVersion,
        answer: VdmAnswer,
    ) -> Result<(), Fault<P::Error>> {
        let (kind, vdos) = match answer {
            VdmAnswer::Ack(vdos) => (CommandType::Ack, vdos),
            VdmAnswer::Nak => (CommandType::Nak, Objects::default()),
            VdmAnswer::Busy => (CommandType::Busy, Objects::default()),
        };
        let mut words = [0; MAX_VDOS + 1];
        words[0] = request.answer(version, kind).0;
        let vdos = &vdos.as_slice()[..vdos.as_slice().len().min(MAX_VDOS)];
        words[1..=vdos.len()].copy_from_slice(vdos);
        let words = &words[..=vdos.len()];
        self.link
            .data(D::VendorDefined, words, TxMode::Normal)
            .await
    }
}

/// Let the application work, but keep listening: a Hard Reset cannot wait, and
/// whoever sends something else breaks off the exchange. None if the application
/// takes too long.
async fn within<P: Phy, T>(
    link: &mut Link<'_, P>,
    until: Instant,
    work: impl Future<Output = T>,
) -> Result<Option<T>, Fault<P::Error>> {
    let left = until.saturating_duration_since(Instant::now());
    match select(with_timeout(left, work), link.frame(Receive::Sop)).await {
        Either::First(done) => Ok(done.ok()),
        Either::Second(frame) => {
            let frame = frame?;
            Err(link.unexpected(frame))
        }
    }
}

/// The same SVID and command, and for a mode the same position (§8.6.4).
fn answers(request: VdmHeader, words: &[u32]) -> bool {
    let header = VdmHeader(words[0]);
    let same_mode = match request.command() {
        Command::EnterMode | Command::ExitMode => {
            header.object_position() == request.object_position()
        }
        _ => true,
    };
    header.is_structured()
        && header.command_type() != CommandType::Req
        && header.svid() == request.svid()
        && header.command() == request.command()
        && same_mode
}

fn vdm_answer(words: &[u32]) -> Result<VdmAnswer, ModeError> {
    let (header, vdos) = words.split_first().ok_or(ModeError::Interrupted)?;
    Ok(match VdmHeader(*header).command_type() {
        CommandType::Ack => VdmAnswer::Ack(Objects::new(vdos).unwrap_or_default()),
        CommandType::Busy => VdmAnswer::Busy,
        _ => VdmAnswer::Nak,
    })
}

fn is_vendor(words: &[u32], svid: u16) -> bool {
    let header = VdmHeader(words[0]);
    !header.is_structured() && header.svid() == svid
}
