//! The sink's policy and static description, as the shared exchanges see them.

use pd_message::DataRole;
use pd_message::country::CountryInfo;
use pd_message::enter_usb::EnterUsb;
use pd_message::status::{BatterySnapshot, ManufacturerInfo, Status};
use pd_message::vdm::{IDENTITY_OBJECTS, PortIdentity, SvdmVersion, SvidModes, VdmHeader};
use pd_protocol::{
    AltMode, Host, ModeCommand, ModeDecision, ModeTarget, Notice, PayloadAnswer, PayloadKind,
    Promise, Query, Reply, Urgent, UsbDecision, VdmAnswer, VendorAnswer, VendorMessage,
};

use crate::{Command, Config, Event, Policy};

pub(super) struct Local<'a, Dpm> {
    pub policy: &'a mut Dpm,
    pub config: Config<'a>,
    pub manufacturer: ManufacturerInfo,
    pub identity: Option<PortIdentity>,
}

impl<Dpm: Policy> Host for Local<'_, Dpm> {
    type Command = Command;

    fn promise(command: &Command) -> Option<Promise> {
        match *command {
            Command::Mode(ModeCommand::Enter(entry)) => Some(Promise::Mode(entry.mode())),
            Command::SendPayload(target, kind) => Some(Promise::Payload(target, kind)),
            _ => None,
        }
    }

    async fn command(&mut self) -> Command {
        self.policy.command().await
    }

    fn urgent(&self, command: &Command) -> Option<Urgent> {
        matches!(command, Command::HardReset).then_some(Urgent::HardReset)
    }

    fn notify(&mut self, notice: Notice) {
        self.policy.event(match notice {
            Notice::InvalidCommand => Event::InvalidCommand,
            Notice::QueryTimeout => Event::QueryTimeout,
            Notice::NotSupported => Event::NotSupported,
            Notice::StatusSent(status) => Event::StatusSent(status),
            Notice::VconnSource(on) => Event::VconnSource(on),
            Notice::DataRole(role) => Event::DataRole(role),
            Notice::CableSyncFailed(plug, error) => Event::CableSyncFailed(plug, error),
            Notice::Mode(event) => Event::Mode(event),
            Notice::EnterUsb(target, answer) => Event::EnterUsb(target, answer),
            Notice::DataReset(step) => Event::DataReset(step),
            Notice::PayloadSent(target, kind) => Event::PayloadSent(target, kind),
            Notice::PayloadFailed(target, kind) => Event::PayloadFailed(target, kind),
            Notice::Reply(reply) => reply.into(),
        });
    }

    fn accept_data_role(&mut self, role: DataRole) -> bool {
        self.policy.accept_data_role_swap(role)
    }

    fn manufacturer(&self) -> ManufacturerInfo {
        self.manufacturer
    }

    fn battery(&self, index: u8) -> Option<BatterySnapshot> {
        let slot = self
            .config
            .extended
            .batteries()
            .find(|s| s.get() == index)?;
        Some(self.policy.battery(slot))
    }

    fn country_info(&self) -> &[CountryInfo] {
        self.policy.country_info()
    }

    fn status(&self) -> Option<Status> {
        self.policy.status().filter(|s| s.valid_for_sink())
    }

    fn identity(&self, version: SvdmVersion) -> Option<([u32; IDENTITY_OBJECTS], usize)> {
        let ids = &self.config.extended;
        Some(self.identity?.ack(version, ids.vid, ids.pid, ids.xid))
    }

    fn modes(&self) -> &[SvidModes<'_>] {
        self.policy.modes()
    }

    async fn enter_mode(&mut self, mode: AltMode, vdo: Option<u32>) -> ModeDecision {
        self.policy.enter_mode(mode, vdo).await
    }

    async fn pins_safe(&mut self) {
        self.policy.pins_safe().await;
    }

    async fn svid_command(&mut self, request: VdmHeader, vdos: &[u32]) -> VdmAnswer {
        self.policy.svid_command(request, vdos).await
    }

    fn vendor_message(&mut self, message: VendorMessage) -> VendorAnswer {
        self.policy.vendor_message(message)
    }

    fn enter_usb(&mut self, request: EnterUsb) -> UsbDecision {
        self.policy.enter_usb(request)
    }

    fn data_reset(&self) -> bool {
        self.policy.supports_data_reset()
    }

    fn payload(&self, target: ModeTarget, kind: PayloadKind) -> &[u8] {
        self.policy.payload(target, kind)
    }

    fn payload_received(
        &mut self,
        from: ModeTarget,
        kind: PayloadKind,
        data: &[u8],
    ) -> PayloadAnswer {
        self.policy.payload_received(from, kind, data)
    }
}

impl Command {
    /// Commands that only ask for information.
    pub(super) fn query(&self) -> Option<Query> {
        Some(match *self {
            Self::GetStatus => Query::Status,
            Self::GetPpsStatus => Query::PpsStatus,
            Self::GetSourceCapabilitiesExtended => Query::SourceCapabilitiesExtended,
            Self::GetSourceInfo => Query::SourceInfo,
            Self::GetRevision => Query::Revision,
            Self::GetManufacturerInfo => Query::ManufacturerInfo,
            Self::GetCountryCodes => Query::CountryCodes,
            Self::GetCountryInfo(code) => Query::CountryInfo(code),
            Self::GetBatteryManufacturerInfo(slot) => Query::BatteryManufacturerInfo(slot),
            Self::GetBatteryCapabilities(slot) => Query::BatteryCapabilities(slot),
            Self::GetBatteryStatus(slot) => Query::BatteryStatus(slot),
            Self::GetSinkCapabilities => Query::SinkCapabilities,
            Self::GetEprSinkCapabilities => Query::EprSinkCapabilities,
            Self::GetSinkCapabilitiesExtended => Query::SinkCapabilitiesExtended,
            Self::DiscoverIdentity => Query::Identity,
            Self::DiscoverCable => Query::CableIdentity,
            Self::DiscoverSvids(target) => Query::Svids(target),
            Self::DiscoverModes(svid) => Query::Modes(svid),
            Self::GetCableManufacturerInfo => Query::CableManufacturerInfo,
            Self::GetCableRevision => Query::CableRevision,
            Self::GetCableStatus(plug) => Query::CableStatus(plug),
            Self::Request(_)
            | Self::GetSourceCapabilities
            | Self::GetEprOffer
            | Self::GetSprOffer
            | Self::SendAlert(_)
            | Self::SwapVconn
            | Self::SwapDataRole
            | Self::SwapPowerRole
            | Self::Mode(_)
            | Self::SendPayload(..)
            | Self::EnterUsb(..)
            | Self::ResetData
            | Self::EnterEpr
            | Self::ExitEpr
            | Self::HardReset => return None,
        })
    }
}

impl From<Reply> for Event {
    fn from(reply: Reply) -> Self {
        match reply {
            Reply::SinkCapabilities(words) => Self::SinkCapabilities(words),
            Reply::EprSinkCapabilities(words) => Self::EprSinkCapabilities(words),
            // A sink never asks for these.
            Reply::SourceCapabilities(_) | Reply::EprSourceCapabilities(_) => Self::NotSupported,
            Reply::SinkCapabilitiesExtended(caps) => Self::SinkCapabilitiesExtended(caps),
            Reply::SourceCapabilitiesExtended(caps) => Self::SourceCapabilitiesExtended(caps),
            Reply::SourceInfo(info) => Self::SourceInfo(info),
            Reply::Revision(revision) => Self::Revision(revision),
            Reply::Status(status) => Self::Status(status),
            Reply::PpsStatus(status) => Self::PpsStatus(status),
            Reply::ManufacturerInfo(info) => Self::ManufacturerInfo(info),
            Reply::CountryCodes(codes) => Self::CountryCodes(codes),
            Reply::CountryInfo(info) => Self::CountryInfo(info),
            Reply::BatteryManufacturerInfo(slot, info) => Self::BatteryManufacturerInfo(slot, info),
            Reply::BatteryCapabilities(slot, caps) => Self::BatteryCapabilities(slot, caps),
            Reply::BatteryStatus(slot, status) => Self::BatteryStatus(slot, status),
            Reply::Identity(identity) => Self::Identity(identity),
            Reply::IdentityNak => Self::IdentityNak,
            Reply::IdentityBusy => Self::IdentityBusy,
            Reply::CableIdentity(identity) => Self::CableIdentity(identity),
            Reply::Svids(svids) => Self::Svids(svids),
            Reply::Modes(svid, modes) => Self::Modes(svid, modes),
            Reply::DiscoveryNak(target) => Self::DiscoveryNak(target),
            Reply::DiscoveryBusy(target) => Self::DiscoveryBusy(target),
            Reply::CableManufacturerInfo(info) => Self::CableManufacturerInfo(info),
            Reply::CableRevision(revision) => Self::CableRevision(revision),
            Reply::CableStatus(plug, status) => Self::CableStatus(plug, status),
        }
    }
}
