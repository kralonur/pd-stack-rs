//! The source's policy and static description, as the shared exchanges see them.

use pd_message::DataRole;
use pd_message::country::CountryInfo;
use pd_message::enter_usb::EnterUsb;
use pd_message::status::{BatterySnapshot, ManufacturerInfo, STATUS_LEN, Status};
use pd_message::vdm::{IDENTITY_OBJECTS, PortIdentity, SvdmVersion, SvidModes, VdmHeader};
use pd_protocol::{
    AltMode, Host, ModeCommand, ModeDecision, ModeTarget, Notice, PayloadAnswer, PayloadKind,
    Promise, Urgent, UsbDecision, VdmAnswer, VendorAnswer, VendorMessage,
};

use crate::{Command, Config, Event, Policy};

/// Nothing to report from a port powered by an internal source other than a
/// battery (Table 6.60, byte 1). All zero would claim that VBUS powers it.
const NO_EVENTS: Status = {
    let mut bytes = [0; STATUS_LEN];
    bytes[1] = 1 << 4;
    Status::new(bytes)
};

pub(super) struct Local<'a, D> {
    pub policy: &'a mut D,
    pub config: Config,
    pub manufacturer: ManufacturerInfo,
    pub identity: Option<PortIdentity>,
    /// The present offer includes PPS, which makes Get_Status mandatory (§7.14).
    pub pps: bool,
    /// The port can signal a Fast Role Swap.
    pub fast_swap: bool,
}

impl<D: Policy> Host for Local<'_, D> {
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
        match *command {
            Command::HardReset => Some(Urgent::HardReset),
            Command::FastRoleSwap if self.fast_swap => Some(Urgent::FastRoleSwap),
            _ => None,
        }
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
            Notice::Reply(reply) => Event::Reply(reply),
        });
    }

    fn accept_data_role(&mut self, role: DataRole) -> bool {
        self.policy.accept_data_role_swap(role)
    }

    fn manufacturer(&self) -> ManufacturerInfo {
        self.manufacturer
    }

    fn battery(&self, index: u8) -> Option<BatterySnapshot> {
        let slot = (self.config.extended.batteries()).find(|s| s.get() == index)?;
        Some(self.policy.battery(slot))
    }

    fn country_info(&self) -> &[CountryInfo] {
        self.policy.country_info()
    }

    fn status(&self) -> Option<Status> {
        self.policy
            .status()
            .filter(|s| s.valid_for_source())
            .or(self.pps.then_some(NO_EVENTS))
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
