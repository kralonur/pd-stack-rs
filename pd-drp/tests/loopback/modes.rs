//! What both applications do with Alternate Modes and USB modes, and what they
//! believe is active. The rules are those of §§8.5 to 8.7, 7.1.2 and 7.29.

use pd_message::enter_usb::{EnterUsb, UsbMode};
use pd_message::vdm::{ModeKinds, SvidModes, UfpModes};
use pd_source::ModeEvent as E;
use pd_source::{
    AltMode, CablePlug, DataReset, DiscoveredSvid, DiscoveryTarget, ModeCommand, ModeDecision,
    ModeEntry, ModeEvent, ModeTarget, PayloadKind, SvidCommand, UsbAnswer, UsbDecision,
    VendorMessage,
};

use crate::wire::Rng;

/// What either port offers as UFP.
pub const OFFERED: &[SvidModes] = &[
    SvidModes {
        svid: 0x8087,
        vdos: &[1, 2],
    },
    SvidModes {
        svid: 0x1234,
        vdos: &[3],
    },
];

pub const KINDS: UfpModes = UfpModes {
    kinds: ModeKinds {
        other: true,
        ..ModeKinds::NONE
    },
    no_vbus: false,
    vconn: None,
};

/// The one SVID of a cable plug, with one mode.
pub const PLUG_SVID: u16 = 0x0abc;

pub enum Step {
    Identity(DiscoveryTarget),
    Svids(DiscoveryTarget),
    Mode(ModeCommand),
    EnterUsb(ModeTarget, EnterUsb),
    ResetData,
    Payload(ModeTarget, PayloadKind),
}

/// One application's view of the modes.
pub struct ModeApp {
    pub active: Vec<AltMode>,
    known: Vec<DiscoveredSvid>,
    dice: Rng,
    /// Every request for a mode is accepted at once.
    pub obliging: bool,
    /// What the partner and the cable have entered, or this port as UFP.
    pub usb: Option<EnterUsb>,
    pub cable_usb: Option<EnterUsb>,
    pub resetting: bool,
    pub data_resets: usize,
}

impl ModeApp {
    pub fn new(seed: u64) -> Self {
        Self {
            active: Vec::new(),
            known: Vec::new(),
            dice: Rng(seed),
            obliging: true,
            usb: None,
            cable_usb: None,
            resetting: false,
            data_resets: 0,
        }
    }

    pub fn answer_usb(
        &mut self,
        target: ModeTarget,
        answer: UsbAnswer,
        asked: &mut [Option<EnterUsb>; 2],
    ) {
        let request = asked[usize::from(target != ModeTarget::Partner)].take();
        assert!(request.is_some(), "{answer:?} without Enter_USB");
        let entered = request.filter(|_| answer == UsbAnswer::Accepted);
        match target {
            ModeTarget::Partner => self.usb = entered,
            ModeTarget::Cable(_) => self.cable_usb = entered,
        }
    }

    pub fn decide_usb(&mut self, request: EnterUsb) -> UsbDecision {
        match self.dice.below(8) {
            0 if !self.obliging => UsbDecision::Reject,
            1 if !self.obliging => UsbDecision::Wait,
            2 if !self.obliging => UsbDecision::NotSupported,
            _ => {
                self.usb = Some(request);
                UsbDecision::Accept
            }
        }
    }

    /// The USB connection starts again (§§7.1.3.2, 7.12.1).
    pub fn leave_usb(&mut self) {
        self.usb = None;
        self.cable_usb = None;
        self.resetting = false;
    }

    pub fn reset_data(&mut self, step: DataReset) {
        assert_eq!(self.resetting, step == DataReset::Done, "{step:?}");
        assert!(self.active.is_empty(), "still in {:?}", self.active);
        self.leave_usb();
        self.resetting = step == DataReset::Started;
        self.data_resets += usize::from(!self.resetting);
    }

    /// The port has detached, or its engine has failed.
    pub fn forget(&mut self) {
        self.active.clear();
        self.known.clear();
        self.leave_usb();
    }

    pub fn found(&mut self, svids: impl Iterator<Item = DiscoveredSvid>) {
        for svid in svids {
            // Older results are stale.
            self.known
                .retain(|k| k.target() != svid.target() || k.id() != svid.id());
            self.known.push(svid);
        }
    }

    /// What usually comes after a discovery step.
    pub fn follow(&mut self, done: Step) -> Option<Step> {
        if self.obliging {
            return None;
        }
        match done {
            Step::Identity(DiscoveryTarget::Cable) if self.dice.below(3) == 0 => {
                let near = ModeTarget::Cable(CablePlug::Near);
                Some(Step::EnterUsb(near, EnterUsb::host(UsbMode::Usb4)))
            }
            Step::Identity(target) => Some(Step::Svids(target)),
            Step::Svids(target) => {
                let mut fitting = self.known.iter().filter(|known| known.target() == target);
                let svid = *fitting.nth(self.dice.below(2) as usize)?;
                Some(Step::Mode(ModeCommand::Enter(svid.enter(1))))
            }
            Step::Mode(_) | Step::EnterUsb(..) | Step::ResetData | Step::Payload(..) => None,
        }
    }

    pub fn entry(&self, svid: u16, position: u8) -> ModeEntry {
        let known = self.known.iter().find(|known| known.id() == svid);
        known.expect("a discovered SVID").enter(position)
    }

    pub fn see(&mut self, event: ModeEvent) {
        let active = |mode| self.active.contains(&mode);
        match event {
            E::Entered(mode) => {
                assert!(!active(mode), "{mode:?} entered twice");
                self.active.push(mode);
            }
            E::Exited(mode) => self.active.retain(|m| *m != mode),
            E::Failed(mode, _) => assert!(!active(mode), "{mode:?} failed but is active"),
            E::Attention(mode, _) | E::AttentionSent(mode) | E::Answer(mode, ..) => {
                assert!(active(mode), "{event:?} without that mode");
            }
            E::VendorMessage(target, message) => assert!(
                (self.active.iter()).any(|m| m.target == target && m.svid == message.svid()),
                "{event:?} without a mode"
            ),
            E::VendorMessageSent(_) => {}
        }
    }

    pub fn decide(&mut self) -> ModeDecision {
        match self.dice.below(8) {
            0 if !self.obliging => ModeDecision::Nak,
            1 if !self.obliging => ModeDecision::Busy,
            _ => ModeDecision::Entered,
        }
    }

    /// Milliseconds until the pins are in order. tVDMEnterMode is 25 ms.
    pub fn delay(&mut self) -> u64 {
        if self.obliging {
            return 0;
        }
        [0, 0, 3, 40][self.dice.below(4) as usize]
    }

    /// Anything that an application may want at any time.
    pub fn random(&mut self) -> Step {
        let mut pick = |len: usize| self.dice.below(len as u64) as usize;
        let near = ModeTarget::Cable(CablePlug::Near);
        match pick(10) {
            0 => return Step::ResetData,
            1 => {
                let mode = [UsbMode::Usb2, UsbMode::Usb3, UsbMode::Usb4][pick(3)];
                let target = [ModeTarget::Partner, near][pick(2)];
                return Step::EnterUsb(target, EnterUsb::host(mode));
            }
            _ => {}
        }
        let target = [DiscoveryTarget::Partner, DiscoveryTarget::Cable][pick(2)];
        // Most commands need a mode.
        let action = match self.active.len() {
            0 => [0, 0, 0, 1, 2, 2, 2, pick(10)][pick(8)],
            _ => pick(10),
        };
        let mode = match self.active.len() {
            0 => AltMode {
                target: ModeTarget::Partner,
                svid: OFFERED[0].svid,
                position: 1,
            },
            len => self.active[pick(len)],
        };
        Step::Mode(match action {
            0 => return Step::Identity(target),
            1 => return Step::Svids(target),
            2..=4 if self.known.is_empty() => return Step::Identity(target),
            2..=4 => {
                let svid = self.known[pick(self.known.len())];
                ModeCommand::Enter(svid.enter(1 + pick(2) as u8))
            }
            5 => ModeCommand::Exit(mode),
            6 if pick(2) == 0 => ModeCommand::ExitAll(near),
            6 => ModeCommand::ExitAll(mode.target),
            7 => ModeCommand::Attention(mode, Some(5)),
            8 => ModeCommand::Svid(SvidCommand::new(mode, 16, &[6]).unwrap()),
            _ => {
                let message = VendorMessage::new(mode.svid, 7, &[8]).unwrap();
                ModeCommand::Vendor(mode.target, message)
            }
        })
    }
}
