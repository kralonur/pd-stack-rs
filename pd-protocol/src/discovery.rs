//! VCONN handoff (§9.2.21), structured discovery (§§9.2.22–24) and optional
//! queries, and the data role swap (§9.2.20). VBUS never changes here. The PHY
//! must opt in to sourcing VCONN and to changing its data role.

use embassy_time::{Duration, Instant};
use pd_message::country::{CountryCodes, CountryInfo};
use pd_message::extended::ExtendedControl;
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::message::Objects;
use pd_message::status::{
    BatteryCapabilities, BatteryStatus, CableStatus, ManufacturerInfo, PartnerSinkCaps, PpsStatus,
    Revision, SourceCapsExtended, SourceInfo, Status,
};
use pd_message::vdm::{
    CableIdentity, CableKind, Command as VdmCommand, CommandType, Identity, Modes, PD_SID,
    SvidPage, VdmHeader,
};
use pd_message::{DataRole, OBJECT_LEN, SpecRevision};
use pd_phy::TxMode::{self, Normal};
use pd_phy::{Phy, TxError};

use crate::exchange::{Answer, Exchange, Host, Notice};
use crate::link::{Cable, CableTx, Discovery, Due, Fault, Frame, Packet, Phase, Receive};
use crate::modes::{ModeEvent, ModeTarget};
use crate::respond::Response;
use crate::{
    CablePlug, CableSyncError, DiscoveryTarget as Target, MAX_PDOS, Query, Reply, Svids, timers,
};

impl<P: Phy, H: Host> Exchange<'_, '_, P, H> {
    /// Hand VCONN over after Accept, sent or received. `enable` when this port
    /// is not the present VCONN Source.
    async fn handoff(&mut self, enable: bool) -> Result<(), Fault<P::Error>> {
        if !enable {
            let ready = self
                .control_response(self.link.last_sop + timers::VCONN_TIMEOUT)
                .await;
            if matches!(ready, Err(Fault::FastRoleSwap)) {
                self.link.interrupted.due = Some(Due::Vconn);
            }
            match ready {
                Ok(C::PsRdy) => {}
                Err(Fault::Timeout) => return Err(Fault::HardRequired),
                // VBUS is not in transition: Table 7.1, note 3.
                Err(e) => return Err(e.during_ams()),
                Ok(_) => return Err(Fault::Protocol),
            }
        }
        let result = if enable {
            self.take_vconn(self.link.last_sop + timers::VCONN_ON)
                .await?;
            let result = self.link.control(C::PsRdy, Normal).await;
            if matches!(result, Err(Fault::FastRoleSwap)) {
                // The partner was busy with the signal, so it still is the VCONN
                // Source. See `Link::end_vconn_swap`.
                self.link.vconn = false;
                return result;
            }
            result
        } else {
            // The partner has it. If switching off takes too long, a Hard Reset
            // would not make it better.
            self.switch_vconn(false).await
        };
        self.host.notify(Notice::VconnSource(enable));
        // VBUS is not in transition here either, so Soft_Reset is enough. VCONN
        // stays on: the partner may have seen PS_RDY and switched its own off.
        result.map_err(Fault::during_ams)
    }

    /// Become the VCONN Source. If that fails or takes too long, only a Hard Reset
    /// helps, so remember it.
    async fn take_vconn(&mut self, deadline: Instant) -> Result<(), Fault<P::Error>> {
        let mut result = Err(Fault::HardRequired);
        if Instant::now() < deadline {
            result = self.switch_vconn(true).await;
        }
        let late = Instant::now() >= deadline;
        if late && result.is_ok() {
            self.link.vconn = false;
            result = Err(Fault::HardRequired);
        }
        match &result {
            Ok(()) => self.link.no_vconn = false,
            // The partner may have been the first to lose patience.
            Err(fault) => self.link.no_vconn |= late || matches!(fault, Fault::HardRequired),
        }
        result
    }

    async fn switch_vconn(&mut self, enable: bool) -> Result<(), Fault<P::Error>> {
        // If this fails, VCONN may be on, but does not count: see
        // `Link::end_vconn_swap`.
        self.link.vconn = false;
        if enable {
            self.link.cable = Some(Cable::powered());
        }
        self.link.phy.set_vconn(enable).await.map_err(vconn_fault)?;
        self.link.vconn = enable;
        self.link.cable = enable.then(Cable::powered);
        Ok(())
    }

    /// Accept a VCONN_Swap and carry it out.
    pub async fn incoming_vconn_swap(&mut self) -> Result<(), Fault<P::Error>> {
        let relinquish = self.link.vconn;
        let accepted = self.accept(relinquish).await;
        if matches!(accepted, Err(Fault::FastRoleSwap)) {
            // The partner may have heard it.
            self.link.interrupted.due = Some(Due::Vconn);
        }
        accepted?;
        let result = self.handoff(!relinquish).await;
        if relinquish && !self.link.vconn {
            // From the GoodCRC of the PS_RDY (§§7.31.4.3, 7.31.4.4).
            self.link.vconn_after = self.link.last_sop + self.link.vconn_retry_delay();
        }
        result
    }

    /// May this port ask for a VCONN swap now?
    pub fn can_swap_vconn(&self) -> bool {
        P::VCONN_SWAP && Instant::now() >= self.link.vconn_after
    }

    /// Send Accept. If the partner makes the next move, that may displace a
    /// repeat after a lost GoodCRC, and proves that the Accept got through.
    /// Otherwise a new Soft Reset would leave the roles unclear.
    pub(crate) async fn accept(&mut self, partner_continues: bool) -> Result<(), Fault<P::Error>> {
        match self.link.control(C::Accept, Normal).await {
            Err(Fault::Discarded) if partner_continues => Ok(()),
            result => result,
        }
    }

    /// Ask the partner to exchange data roles (§§9.2.20.1, 9.2.20.2). `Got`
    /// tells whether it accepted; if not, it asked to wait.
    pub async fn swap_data(&mut self, mode: TxMode) -> Result<Answer<bool>, Fault<P::Error>> {
        let answer = self.swap(C::DrSwap, mode).await;
        if matches!(answer, Err(Fault::FastRoleSwap)) {
            self.link.interrupted.due = Some(Due::DataRole);
        }
        let answer = answer?;
        if matches!(answer, Answer::Got(true)) {
            self.change_data_role().await?;
        }
        Ok(answer)
    }

    /// Ask the partner to exchange the VCONN Source role (§9.2.21).
    pub async fn swap_vconn(&mut self, mode: TxMode) -> Result<Answer<bool>, Fault<P::Error>> {
        let answer = self.swap(C::VconnSwap, mode).await;
        if matches!(answer, Err(Fault::FastRoleSwap)) {
            self.link.interrupted.due = Some(Due::VconnSwap);
        }
        let answer = answer?;
        match answer {
            Answer::Got(true) => self.handoff(!self.link.vconn).await?,
            // A partner that does not know VCONN_Swap leaves the role to this
            // port (§7.13, PE_VCS_Force_VCONN).
            Answer::NotSupported if !self.link.vconn => {
                self.take_vconn(Instant::MAX).await?;
                self.host.notify(Notice::VconnSource(true));
                return Ok(Answer::Got(true));
            }
            _ => {}
        }
        Ok(answer)
    }

    /// Every port answers DR_Swap, even one with a fixed role (§7.12.1).
    pub async fn incoming_data_swap(&mut self) -> Result<Response, Fault<P::Error>> {
        let wanted = if self.link.is_dfp() {
            DataRole::Ufp
        } else {
            DataRole::Dfp
        };
        // With an active mode a swap is an error that only Hard Reset repairs.
        if self.partner_modes() {
            return Err(Fault::HardRequired);
        }
        if !P::DATA_ROLE_SWAP || !self.host.accept_data_role(wanted) {
            return Ok(Response::Control(C::Reject));
        }
        // The DFP has to exit the cable's modes before it accepts.
        if self.any_modes() {
            return Ok(Response::Control(C::Wait));
        }
        self.link.control(C::Accept, Normal).await?;
        self.change_data_role().await?;
        Ok(Response::None)
    }

    async fn change_data_role(&mut self) -> Result<(), Fault<P::Error>> {
        self.link.swap_data_role().await?;
        self.host.notify(Notice::DataRole(self.link.data_role()));
        Ok(())
    }

    /// What a Hard Reset does to the protocol state: a new start as DFP with Rp
    /// or UFP with Rd, without modes or a waiting command (§§7.1.3, 8.7.3).
    pub async fn hard_reset(&mut self) -> Result<(), Fault<P::Error>> {
        self.link.hard_reset();
        *self.svid_page = 0;
        self.end_modes(&|_| true);
        if let Some(command) = self.queued.take() {
            self.failed(&command);
        }
        if self.link.restore_data_role().await? {
            self.host.notify(Notice::DataRole(self.link.data_role()));
        }
        Ok(())
    }

    /// Is this query meaningful now? Checks discovery order, retry times and
    /// the cable's abilities, not whether an AMS may start.
    pub fn can_ask(&self, query: Query) -> bool {
        let Some(target) = query.target() else {
            return true;
        };
        // In PD 2.0 only a DFP discovers (Type-C PD 2.0 Table 6-41).
        if self.link.revision() == SpecRevision::Rev2 && !self.link.is_dfp() {
            return false;
        }
        let discovery = match target {
            Target::Partner => &self.link.discovery,
            Target::Cable => {
                let Some(cable) = &self.link.cable else {
                    return false;
                };
                if !self.link.can_discover() {
                    return false;
                }
                // Messages of PD 3.x, which a PD 2.0 partner rules out for the
                // plug as well (Table 6.1).
                let modern = matches!(
                    query,
                    Query::CableRevision | Query::CableManufacturerInfo | Query::CableStatus(_)
                );
                if modern && self.link.revision() == SpecRevision::Rev2 {
                    return false;
                }
                match query {
                    Query::CableRevision => {
                        return cable.revision == Some(SpecRevision::Rev3)
                            && matches!(cable.kind, Some(CableKind::Active { .. }));
                    }
                    Query::CableManufacturerInfo => {
                        return cable.revision == Some(SpecRevision::Rev3) && cable.kind.is_some();
                    }
                    Query::CableStatus(plug) => {
                        let Some(CableKind::Active { second_controller }) = cable.kind else {
                            return false;
                        };
                        return cable.revision == Some(SpecRevision::Rev3)
                            && (plug == CablePlug::Near
                                || second_controller == Some(true) && P::SOP_DOUBLE_PRIME);
                    }
                    _ => &cable.discovery,
                }
            }
        };
        Instant::now() >= discovery.retry_at
            && match query {
                Query::Svids(_) => {
                    matches!(discovery.phase, Phase::Svids(_) | Phase::More(_))
                }
                Query::Modes(svid) => discovery.phase == Phase::Modes(svid.generation),
                _ => true,
            }
    }

    /// Ask the partner anything but a structured VDM.
    pub async fn ask(
        &mut self,
        query: Query,
        mode: TxMode,
    ) -> Result<Answer<Reply>, Fault<P::Error>> {
        // Only the expected block may start a multi-chunk response.
        let control = |kind, block| (kind, Some(block));
        let (kind, block) = match query {
            Query::SinkCapabilities => (C::GetSinkCap, None),
            Query::SourceCapabilities => (C::GetSourceCap, None),
            Query::SinkCapabilitiesExtended => {
                control(C::GetSinkCapExtended, X::SinkCapabilitiesExtended)
            }
            Query::SourceCapabilitiesExtended => {
                control(C::GetSourceCapExtended, X::SourceCapabilitiesExtended)
            }
            Query::SourceInfo => (C::GetSourceInfo, None),
            Query::Revision => (C::GetRevision, None),
            Query::Status => control(C::GetStatus, X::Status),
            Query::PpsStatus => control(C::GetPpsStatus, X::PpsStatus),
            Query::CountryCodes => control(C::GetCountryCodes, X::CountryCodes),
            _ => return self.ask_with_data(query, mode).await,
        };
        self.link.control(kind, mode).await?;
        self.reply(query, block).await
    }

    async fn ask_with_data(
        &mut self,
        query: Query,
        mode: TxMode,
    ) -> Result<Answer<Reply>, Fault<P::Error>> {
        // Target 0 = port, reference reserved; target 1 = battery, indexed
        // like Get_Battery_Cap (Table 6.65).
        let block = match query {
            Query::EprSinkCapabilities => {
                self.link
                    .extended_control(ExtendedControl::EprGetSinkCap, mode)
                    .await?;
                Some(X::EprSinkCapabilities)
            }
            Query::EprSourceCapabilities => {
                self.link
                    .extended_control(ExtendedControl::EprGetSourceCap, mode)
                    .await?;
                Some(X::EprSourceCapabilities)
            }
            Query::CountryInfo(code) => {
                self.link
                    .data(D::GetCountryInfo, &[code.request()], mode)
                    .await?;
                Some(X::CountryInfo)
            }
            Query::ManufacturerInfo => {
                self.link
                    .send_extended(X::GetManufacturerInfo, 0, &[0, 0], mode)
                    .await?;
                Some(X::ManufacturerInfo)
            }
            Query::BatteryManufacturerInfo(slot) => {
                self.link
                    .send_extended(X::GetManufacturerInfo, 0, &[1, slot.get()], mode)
                    .await?;
                Some(X::ManufacturerInfo)
            }
            Query::BatteryCapabilities(slot) => {
                self.link
                    .send_extended(X::GetBatteryCap, 0, &[slot.get()], mode)
                    .await?;
                Some(X::BatteryCapabilities)
            }
            Query::BatteryStatus(slot) => {
                self.link
                    .send_extended(X::GetBatteryStatus, 0, &[slot.get()], mode)
                    .await?;
                None
            }
            _ => return Err(Fault::Protocol),
        };
        self.reply(query, block).await
    }

    async fn reply(
        &mut self,
        query: Query,
        block: Option<X>,
    ) -> Result<Answer<Reply>, Fault<P::Error>> {
        let may_reject = match query {
            // PD 2.0 §6.3.4 uses Reject where PD 3.x has Not_Supported.
            Query::SinkCapabilities | Query::SourceCapabilities => {
                self.link.revision() == SpecRevision::Rev2
            }
            // A dual-role port may only support the other role in EPR Mode
            // (§§7.30.8, 7.30.9).
            Query::EprSinkCapabilities | Query::EprSourceCapabilities => true,
            _ => false,
        };
        let packet = match self.answer(Receive::Answer, block, may_reject).await? {
            Answer::Got(packet) => packet,
            Answer::NotSupported => return Ok(Answer::NotSupported),
            Answer::Rejected => return Ok(Answer::Rejected),
            Answer::Timeout(late) => return Ok(Answer::Timeout(late)),
        };
        decode(query, packet, &self.link.words, self.link.block())
            .map(Answer::Got)
            .ok_or(Fault::Protocol)
    }

    /// Structured discovery on SOP (§9.2.22).
    pub async fn ask_partner(
        &mut self,
        query: Query,
        mode: TxMode,
    ) -> Result<Answer<Reply>, Fault<P::Error>> {
        let request = self.link.discovery.request(query);
        self.link.data(D::VendorDefined, &[request.0], mode).await?;
        if request.is_discover_identity() {
            self.link.discovery.phase = Phase::Identity;
        }
        let until = self.link.last_sop + timers::VDM_RESPONSE;
        match self.wait_frame(until, Receive::Answer).await {
            Err(Fault::Timeout) => Ok(Answer::Timeout(None)),
            Ok(Frame::Complete(Packet::Control(C::NotSupported))) => {
                Ok(if self.link.last_sop >= until {
                    Answer::Timeout(None)
                } else {
                    Answer::NotSupported
                })
            }
            Ok(Frame::Complete(Packet::Data(D::VendorDefined)))
                if matches_response(request, self.link.words()) =>
            {
                if self.link.last_sop >= until {
                    return Ok(Answer::Timeout(None));
                }
                let revision = self.link.revision();
                self.link
                    .discovery
                    .response(query, &self.link.words, revision, self.generation)
                    .map(Answer::Got)
                    .ok_or(Fault::Protocol)
            }
            // Too late for an answer, so this starts something new.
            Ok(frame) if self.link.last_sop >= until => {
                Err(Fault::Intervening(self.link.keep(frame)))
            }
            Ok(frame) => Err(self.link.unexpected(frame)),
            Err(e) => Err(e),
        }
    }

    /// Send one message to a plug and collect its answer. None if there is none in
    /// time, or if nobody acknowledged Discover Identity: there may be no plug.
    pub(crate) async fn ask_plug(
        &mut self,
        plug: CablePlug,
        tx: CableTx<'_>,
        mut timeout: Duration,
        mode: TxMode,
    ) -> Result<Option<Packet>, Fault<P::Error>> {
        match self.link.send_cable(plug, tx, mode).await {
            Err(Fault::Timeout) => return Ok(None),
            sent => sent?,
        }
        let vendor = matches!(tx, CableTx::Vdm(header, _) if !header.is_structured());
        if vendor {
            self.mode_event(ModeEvent::VendorMessageSent(ModeTarget::Cable(plug)));
        }
        if matches!(tx, CableTx::Vdm(header, _) if header.is_discover_identity()) {
            let cable = self.link.cable.as_mut().ok_or(Fault::CableProtocol)?;
            cable.kind = None;
            cable.discovery.phase = Phase::Identity;
        }
        let mut number = 0;
        loop {
            let until = self.link.last_cable + timeout;
            match self
                .response_frame(until, Receive::Cable(plug, number))
                .await
            {
                Ok(Frame::Cable(header, packet)) => {
                    let cable = self.link.cable.as_mut().ok_or(Fault::CableProtocol)?;
                    if !vendor && !cable.latch_revision(header) {
                        return Err(Fault::CableProtocol);
                    }
                    return Ok(Some(packet));
                }
                Ok(Frame::CableMore(kind, next))
                    if matches!(
                        (tx, kind),
                        (CableTx::Manufacturer, X::ManufacturerInfo) | (CableTx::Status, X::Status)
                    ) =>
                {
                    number = next;
                    timeout = timers::CHUNK;
                }
                Err(Fault::Timeout) if number == 0 => return Ok(None),
                Ok(Frame::CableMore(..)) | Err(Fault::Timeout) => return Err(Fault::CableProtocol),
                Ok(frame) => return Err(Fault::Intervening(self.link.keep(frame))),
                Err(e) => return Err(e),
            }
            let kind = if let CableTx::Status = tx {
                X::Status
            } else {
                X::ManufacturerInfo
            };
            self.link
                .send_cable(plug, CableTx::ChunkRequest(kind, number), Normal)
                .await?;
        }
    }

    /// Synchronize a plug after taking VCONN by swap or after a protocol error
    /// (§7.1.1). The inner error is final: what follows depends on the data
    /// role (§§9.2.26.2.3 and 9.2.26.2.4), but never an SOP Soft_Reset.
    pub async fn sync_cable(
        &mut self,
        plug: CablePlug,
        mode: TxMode,
    ) -> Result<Result<(), CableSyncError>, Fault<P::Error>> {
        let failed = |this: &mut Self, error| {
            this.host.notify(Notice::CableSyncFailed(plug, error));
            Ok(Err(error))
        };
        match self.link.send_cable(plug, CableTx::Reset, mode).await {
            Err(Fault::CableProtocol) => return failed(self, CableSyncError::NoGoodCrc),
            result => result?,
        }
        let timeout =
            if self.link.cable.as_ref().and_then(|c| c.revision) == Some(SpecRevision::Rev2) {
                timers::LEGACY_RESPONSE
            } else {
                timers::RESPONSE
            };
        match self
            .response_frame(self.link.last_cable + timeout, Receive::Cable(plug, 0))
            .await
        {
            Ok(Frame::Cable(header, Packet::Control(C::Accept)))
                if self
                    .link
                    .cable
                    .as_mut()
                    .is_some_and(|c| c.accept_reset(plug, header)) =>
            {
                Ok(Ok(()))
            }
            Err(Fault::Timeout) => failed(self, CableSyncError::NoAccept),
            Ok(Frame::Cable(..) | Frame::CableMore(..)) | Err(Fault::CableProtocol) => {
                failed(self, CableSyncError::InvalidResponse)
            }
            Ok(frame) => Err(Fault::Intervening(self.link.keep(frame))),
            Err(e) => Err(e),
        }
    }

    /// Power-cycle the plugs' protocol state after a failed Soft_Reset. Only
    /// for a DFP (§9.2.26.2.3); a UFP needs a Hard Reset (§9.2.26.2.4).
    pub async fn reset_cable(&mut self) -> Result<(), Fault<P::Error>> {
        if !self.link.is_dfp() {
            self.link.plug_failed = true;
            return Err(Fault::HardRequired);
        }
        match self.link.phy.transmit_cable_reset().await {
            Ok(()) => {
                self.link.cable = Some(Cable::attached());
                self.end_modes(&|m| m.target != ModeTarget::Partner);
            }
            Err(TxError::HardReset) => return Err(Fault::HardReceived),
            Err(TxError::FastRoleSwap) => return Err(Fault::FastRoleSwap),
            Err(TxError::Phy(e)) => return Err(Fault::Phy(e)),
            // Not available: the plug stays out of step until VCONN cycles.
            Err(_) => {}
        }
        Ok(())
    }

    /// Query a synchronized plug on SOP′ or SOP″.
    pub async fn ask_cable(
        &mut self,
        query: Query,
        mode: TxMode,
    ) -> Result<Answer<Reply>, Fault<P::Error>> {
        let plug = query.plug();
        self.link.limit_cable();
        let cable = self.link.cable.as_mut().ok_or(Fault::CableProtocol)?;
        let tx = match query {
            Query::CableManufacturerInfo => CableTx::Manufacturer,
            Query::CableRevision => CableTx::Revision,
            Query::CableStatus(_) => CableTx::Status,
            _ => CableTx::Vdm(cable.discovery.request(query), Objects::default()),
        };
        let timeout = if matches!(tx, CableTx::Vdm(..)) {
            timers::VDM_RESPONSE
        } else {
            timers::RESPONSE
        };
        let Some(packet) = self.ask_plug(plug, tx, timeout, mode).await? else {
            return Ok(Answer::Timeout(None));
        };
        let reply = match (tx, packet) {
            // Table 7.5 has no Reject response. Legacy structured
            // discovery uses VDM NAK rather than Not_Supported.
            (_, Packet::Control(C::NotSupported)) if self.link.rev3_plug() => {
                return Ok(Answer::NotSupported);
            }
            (CableTx::Vdm(request, _), Packet::Data(D::VendorDefined))
                if matches_response(request, self.link.words()) =>
            {
                let cable = self.link.cable.as_mut().ok_or(Fault::CableProtocol)?;
                let revision = cable.revision.ok_or(Fault::CableProtocol)?;
                let reply = cable
                    .discovery
                    .response(query, &self.link.words, revision, self.generation)
                    .ok_or(Fault::CableProtocol)?;
                if let Reply::CableIdentity(id) = reply {
                    cable.kind = Some(id.kind());
                }
                reply
            }
            (CableTx::Revision, Packet::Data(D::Revision)) => {
                let &[word] = self.link.words() else {
                    return Err(Fault::CableProtocol);
                };
                Reply::CableRevision(Revision(word))
            }
            (CableTx::Status, Packet::Extended(X::Status)) => Reply::CableStatus(
                plug,
                CableStatus::from_block(self.link.block()).ok_or(Fault::CableProtocol)?,
            ),
            (CableTx::Manufacturer, Packet::Extended(X::ManufacturerInfo)) => {
                Reply::CableManufacturerInfo(
                    ManufacturerInfo::from_block(self.link.block()).ok_or(Fault::CableProtocol)?,
                )
            }
            _ => return Err(Fault::CableProtocol),
        };
        Ok(Answer::Got(reply))
    }
}

/// How a failed VCONN switch affects the port.
pub fn vconn_fault<E>(error: TxError<E>) -> Fault<E> {
    match error {
        TxError::HardReset => Fault::HardReceived,
        TxError::FastRoleSwap => Fault::FastRoleSwap,
        TxError::Phy(e) => Fault::Phy(e),
        _ => Fault::HardRequired,
    }
}

impl Query {
    /// The addressee of a structured VDM or cable query.
    pub fn target(self) -> Option<Target> {
        match self {
            Self::Identity => Some(Target::Partner),
            Self::CableIdentity
            | Self::CableRevision
            | Self::CableStatus(_)
            | Self::CableManufacturerInfo => Some(Target::Cable),
            Self::Svids(target) => Some(target),
            Self::Modes(svid) => Some(svid.target()),
            _ => None,
        }
    }

    pub fn plug(self) -> CablePlug {
        match self {
            Self::CableStatus(plug) => plug,
            _ => CablePlug::Near,
        }
    }
}

/// None if the packet does not answer the query, or not validly.
fn decode(query: Query, packet: Packet, words: &Objects, block: &[u8]) -> Option<Reply> {
    Some(match (query, packet) {
        (Query::SinkCapabilities, Packet::Data(D::SinkCapabilities)) => {
            Reply::SinkCapabilities(*words)
        }
        (Query::EprSinkCapabilities, Packet::Extended(X::EprSinkCapabilities)) => {
            Reply::EprSinkCapabilities(epr_pdos(block)?)
        }
        (Query::SourceCapabilities, Packet::Data(D::SourceCapabilities)) => {
            Reply::SourceCapabilities(*words)
        }
        (Query::EprSourceCapabilities, Packet::Extended(X::EprSourceCapabilities)) => {
            Reply::EprSourceCapabilities(epr_pdos(block)?)
        }
        (Query::SinkCapabilitiesExtended, Packet::Extended(X::SinkCapabilitiesExtended)) => {
            Reply::SinkCapabilitiesExtended(PartnerSinkCaps::from_block(block)?)
        }
        // The final EPR PDP byte and status fields were added after PD 3.0.
        (Query::SourceCapabilitiesExtended, Packet::Extended(X::SourceCapabilitiesExtended)) => {
            Reply::SourceCapabilitiesExtended(SourceCapsExtended::from_block(block)?)
        }
        (Query::SourceInfo, Packet::Data(D::SourceInfo)) => {
            let words = words.as_slice();
            Reply::SourceInfo(SourceInfo {
                sido1: *words.first()?,
                sido2: words.get(1).copied(),
            })
        }
        (Query::Revision, Packet::Data(D::Revision)) => Reply::Revision(Revision(single(words)?)),
        (Query::Status, Packet::Extended(X::Status)) => Reply::Status(Status::from_block(block)?),
        (Query::PpsStatus, Packet::Extended(X::PpsStatus)) => {
            Reply::PpsStatus(PpsStatus::from_block(block)?)
        }
        (Query::ManufacturerInfo, Packet::Extended(X::ManufacturerInfo)) => {
            Reply::ManufacturerInfo(ManufacturerInfo::from_block(block)?)
        }
        (Query::CountryCodes, Packet::Extended(X::CountryCodes)) => {
            Reply::CountryCodes(CountryCodes::from_block(block)?)
        }
        (Query::CountryInfo(code), Packet::Extended(X::CountryInfo)) => {
            Reply::CountryInfo(CountryInfo::from_block(block).filter(|info| info.code() == code)?)
        }
        (Query::BatteryManufacturerInfo(slot), Packet::Extended(X::ManufacturerInfo)) => {
            Reply::BatteryManufacturerInfo(slot, ManufacturerInfo::from_block(block)?)
        }
        (Query::BatteryCapabilities(slot), Packet::Extended(X::BatteryCapabilities)) => {
            Reply::BatteryCapabilities(slot, BatteryCapabilities::from_block(block)?)
        }
        (Query::BatteryStatus(slot), Packet::Data(D::BatteryStatus)) => {
            Reply::BatteryStatus(slot, BatteryStatus(single(words)?))
        }
        _ => return None,
    })
}

fn single(words: &Objects) -> Option<u32> {
    match words.as_slice() {
        &[word] => Some(word),
        _ => None,
    }
}

/// Preserve all positions, including padding. Ignore future fields past the
/// eleven defined slots (Table 6.57), but never accept a partial PDO.
pub fn epr_pdos(block: &[u8]) -> Option<[u32; MAX_PDOS]> {
    let known = block.len().min(MAX_PDOS * OBJECT_LEN);
    let (pdos, tail) = block[..known].as_chunks::<OBJECT_LEN>();
    if !tail.is_empty() || pdos.is_empty() {
        return None;
    }
    let mut raw = [0; MAX_PDOS];
    for (slot, bytes) in raw.iter_mut().zip(pdos) {
        *slot = u32::from_le_bytes(*bytes);
    }
    Some(raw)
}

fn matches_response(request: VdmHeader, words: &[u32]) -> bool {
    let header = VdmHeader(words[0]);
    header.is_structured()
        && header.command_type() != CommandType::Req
        && header.svid() == request.svid()
        && header.command() == request.command()
}

impl Discovery {
    fn request(&self, query: Query) -> VdmHeader {
        match query {
            Query::Svids(_) => VdmHeader::structured(
                PD_SID,
                self.version,
                CommandType::Req,
                VdmCommand::DiscoverSvids,
            ),
            Query::Modes(svid) => VdmHeader::structured(
                svid.id(),
                self.version,
                CommandType::Req,
                VdmCommand::DiscoverModes,
            ),
            _ => VdmHeader::discover_identity(self.version),
        }
    }

    fn response(
        &mut self,
        query: Query,
        words: &Objects,
        revision: SpecRevision,
        generation: &mut u32,
    ) -> Option<Reply> {
        let header = VdmHeader(words.as_slice()[0]);
        let target = query.target()?;
        let identity = header.is_discover_identity();
        let version = header.discovery_version()?;
        // A responder can select a lower version during identity discovery,
        // but cannot upgrade the requested layout (§8.5.1). Rev 2 starts at 1.0.
        if version > self.version {
            return None;
        }
        let reply = match header.command_type() {
            CommandType::Ack => match query {
                Query::Svids(_) => {
                    let page = SvidPage::from_ack(*words)?;
                    let generation = match self.phase {
                        Phase::Svids(id) if page.ids().next().is_some() => id,
                        Phase::More(id) => id,
                        _ => return None,
                    };
                    self.phase = if page.more() {
                        Phase::More(generation)
                    } else {
                        Phase::Modes(generation)
                    };
                    Reply::Svids(Svids {
                        target,
                        generation,
                        page,
                    })
                }
                Query::Modes(id) => Reply::Modes(id, Modes::from_ack(*words)?),
                _ => {
                    let (reply, modal) = match target {
                        Target::Partner => {
                            let id = Identity::from_ack(*words)?;
                            (Reply::Identity(id), id.header().alternate_modes())
                        }
                        Target::Cable => {
                            let id = CableIdentity::from_ack(*words, revision)?;
                            (
                                Reply::CableIdentity(id),
                                id.identity().header().alternate_modes(),
                            )
                        }
                    };
                    if modal {
                        *generation = generation.checked_add(1)?;
                        self.phase = Phase::Svids(*generation);
                    }
                    reply
                }
            },
            CommandType::Nak if words.as_slice().len() == 1 => {
                if identity {
                    Reply::IdentityNak
                } else {
                    Reply::DiscoveryNak(target)
                }
            }
            CommandType::Busy if words.as_slice().len() == 1 => {
                self.retry_at = Instant::now() + timers::VDM_BUSY;
                if identity {
                    Reply::IdentityBusy
                } else {
                    Reply::DiscoveryBusy(target)
                }
            }
            _ => return None,
        };
        if identity {
            self.version = version;
        }
        Some(reply)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn epr_offers_need_whole_objects() {
        assert_eq!(epr_pdos(&[]), None);
        assert_eq!(epr_pdos(&[1; 26]), None);
        let mut expected = [0; MAX_PDOS];
        expected[..2].fill(0x0101_0101);
        assert_eq!(epr_pdos(&[1; 8]), Some(expected));
        // Fields after the eleven positions, whole or not, are for the future.
        assert_eq!(epr_pdos(&[1; 46]), Some([0x0101_0101; MAX_PDOS]));
    }
}
