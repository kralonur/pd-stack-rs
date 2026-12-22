//! The USB data connection: Enter_USB (§§7.29, 9.2.17) and Data Reset (§§7.1.2,
//! 7.8, 9.2.6). VBUS and the power contract stay as they are.

use embassy_time::Instant;
use pd_message::SpecRevision;
use pd_message::enter_usb::EnterUsb;
use pd_message::header::{ControlType as C, DataType as D};
use pd_message::vdm::CableKind;
use pd_phy::Phy;
use pd_phy::TxMode::{self, Normal};

use crate::exchange::{Answer, Exchange, Host, Notice, Sent};
use crate::link::{Cable, CableTx, Fault, Frame, Packet, Phase, Receive};
use crate::respond::Response;
use crate::{ModeTarget, timers, vconn_fault};

/// The UFP's answer to Enter_USB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbDecision {
    Accept,
    /// The port cannot enter this mode.
    Reject,
    /// Perhaps later, for example after more power was negotiated. The DFP asks
    /// again after at least 100 ms.
    Wait,
    /// The port does not know Enter_USB. USB4 ports have to.
    NotSupported,
}

/// How the partner or a plug answered Enter_USB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbAnswer {
    Accepted,
    Rejected,
    Wait,
    NotSupported,
    Timeout,
}

/// The steps of a Data Reset that concern the application (§7.1.2). All
/// Alternate Modes have ended before the first one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataReset {
    /// As DFP: disconnect D+ and D−, remove the USB 3.2 receiver terminations
    /// and drive SBTX low.
    Started,
    /// As DFP: reconnect all that. A USB4 host then discovers its partner again
    /// and sends Enter_USB within 500 ms of this event (tEnterUSB). The DFP now
    /// sources VCONN.
    Done,
}

/// Nothing but a Type-C Error Recovery repairs a Data Reset that went wrong. A
/// Fast Role Swap is no way out either: the ports would keep their power, but
/// neither USB nor, perhaps, VCONN.
fn failed<E>(fault: Fault<E>) -> Fault<E> {
    match fault {
        Fault::Phy(_) | Fault::DataRoleConflict | Fault::HardReceived | Fault::HardRequested => {
            fault
        }
        _ => Fault::DataResetFailed,
    }
}

impl<P: Phy, H: Host> Exchange<'_, '_, P, H> {
    /// Only a DFP sends Enter_USB, to its partner or to an active cable (§6.4.7).
    pub fn can_enter_usb(&self, target: ModeTarget) -> bool {
        let cable = || {
            self.link.cable.as_ref().is_some_and(|cable| {
                cable.revision == Some(SpecRevision::Rev3)
                    && matches!(cable.kind, Some(CableKind::Active { .. }))
            })
        };
        self.link.is_dfp()
            && self.link.revision() == SpecRevision::Rev3
            && self.reachable(target)
            && (target == ModeTarget::Partner || cable())
    }

    /// PE_DEU_Send_Enter_USB. A plug has to be synchronized first. False after
    /// a refusal: then no repetition for tAMSRepeat (§7.4.5).
    pub async fn enter_usb(
        &mut self,
        target: ModeTarget,
        request: EnterUsb,
        mode: TxMode,
    ) -> Result<bool, Fault<P::Error>> {
        let refused = |answer| {
            matches!(
                answer,
                UsbAnswer::Rejected | UsbAnswer::Wait | UsbAnswer::NotSupported
            )
        };
        let ModeTarget::Cable(plug) = target else {
            let sent = (self.link).data(D::EnterUsb, &[request.raw()], mode).await;
            let sent = Sent::check(sent)?;
            let (answer, late) = match self.accepted(sent).await? {
                Answer::Got(Packet::Control(C::Accept)) => (UsbAnswer::Accepted, None),
                Answer::Got(Packet::Control(C::Wait)) => (UsbAnswer::Wait, None),
                Answer::Got(_) => return Err(Fault::Protocol),
                Answer::Rejected => (UsbAnswer::Rejected, None),
                Answer::NotSupported => (UsbAnswer::NotSupported, None),
                Answer::Timeout(late) => (UsbAnswer::Timeout, late),
            };
            self.host.notify(Notice::EnterUsb(target, answer));
            return late.map_or(Ok(!refused(answer)), |kept| Err(Fault::Intervening(kept)));
        };
        self.link
            .send_cable(plug, CableTx::EnterUsb(request), mode)
            .await?;
        let until = self.link.last_cable + timers::RESPONSE;
        let answer = match self.response_frame(until, Receive::Cable(plug, 0)).await {
            Ok(Frame::Cable(header, Packet::Control(kind))) => {
                let cable = self.link.cable.as_mut().ok_or(Fault::CableProtocol)?;
                if !cable.latch_revision(header) {
                    return Err(Fault::CableProtocol);
                }
                match kind {
                    C::Accept => UsbAnswer::Accepted,
                    C::Reject => UsbAnswer::Rejected,
                    C::Wait => UsbAnswer::Wait,
                    C::NotSupported => UsbAnswer::NotSupported,
                    _ => return Err(Fault::CableProtocol),
                }
            }
            Ok(Frame::Cable(..) | Frame::CableMore(..)) => return Err(Fault::CableProtocol),
            Err(Fault::Timeout) => UsbAnswer::Timeout,
            Ok(frame) => return Err(Fault::Intervening(self.link.keep(frame))),
            Err(e) => return Err(e),
        };
        self.host.notify(Notice::EnterUsb(target, answer));
        Ok(!refused(answer))
    }

    /// PE_UEU_Enter_USB_Received
    pub(crate) fn incoming_enter_usb(&mut self) -> Result<Response, Fault<P::Error>> {
        let &[raw] = self.link.words() else {
            return Err(Fault::Protocol);
        };
        let answer = match self.host.enter_usb(EnterUsb::from_raw(raw)) {
            UsbDecision::Accept => C::Accept,
            UsbDecision::Reject => C::Reject,
            UsbDecision::Wait => C::Wait,
            UsbDecision::NotSupported => C::NotSupported,
        };
        Ok(Response::Control(answer))
    }

    /// Can this port take part in a Data Reset? A DFP has to be able to become
    /// the VCONN Source.
    pub fn can_reset_data(&self) -> bool {
        self.link.revision() == SpecRevision::Rev3
            && self.host.data_reset()
            && (!self.link.is_dfp() || self.link.vconn || P::VCONN_SWAP)
    }

    /// PE_DDR_Send_Data_Reset and PE_UDR_Send_Data_Reset. False if the partner
    /// does not support it. Otherwise the DFP is the VCONN Source from now on.
    pub async fn reset_data(&mut self, mode: TxMode) -> Result<bool, Fault<P::Error>> {
        self.link.data_reset = true;
        let before = self.link.last_sop;
        let answer = self.request(C::DataReset, mode).await;
        if let Ok(Answer::Got(Packet::Control(C::Accept))) = answer {
            return self.finish_data_reset().await;
        }
        let done = match answer {
            Ok(Answer::NotSupported) => Ok(false),
            Err(fault) if fault.unsent() => Err(fault),
            // The signal cut Data_Reset off, so there is none.
            Err(Fault::FastRoleSwap) if self.link.last_sop == before => Err(Fault::FastRoleSwap),
            Ok(_) => return Err(Fault::DataResetFailed),
            Err(fault) => return Err(failed(fault)),
        };
        self.link.data_reset = false;
        done
    }

    /// PE_DDR_Data_Reset_Received and PE_UDR_Data_Reset_Received, for a port
    /// that [can take part](Self::can_reset_data).
    pub async fn incoming_data_reset(&mut self) -> Result<(), Fault<P::Error>> {
        // A UFP that is the VCONN Source sends PS_RDY next.
        let partner_continues = self.link.is_dfp() && !self.link.vconn;
        self.link.data_reset = true;
        self.accept(partner_continues).await.map_err(failed)?;
        self.finish_data_reset().await.map(drop)
    }

    async fn finish_data_reset(&mut self) -> Result<bool, Fault<P::Error>> {
        self.perform_data_reset().await.map_err(failed)?;
        self.link.data_reset = false;
        Ok(true)
    }

    async fn perform_data_reset(&mut self) -> Result<(), Fault<P::Error>> {
        let accepted = self.link.last_sop;
        self.end_modes(|_| true);
        self.link.discovery.phase = Phase::Identity;
        *self.svid_page = 0;
        self.host.notify(Notice::DataReset(DataReset::Started));
        if self.link.is_dfp() {
            self.restart_cable(accepted).await?;
            self.data_reset_pause(accepted + timers::DATA_RESET).await?;
            if Instant::now() >= accepted + timers::DATA_RESET_FAIL {
                return Err(Fault::DataResetFailed);
            }
            self.host.notify(Notice::DataReset(DataReset::Done));
            return self.link.control(C::DataResetComplete, Normal).await;
        }
        if self.link.vconn {
            if self.link.cable.is_some() {
                self.link.phy.set_vconn(false).await.map_err(vconn_fault)?;
                self.link.cable = None;
            }
            if Instant::now() >= accepted + timers::VCONN_ZERO {
                return Err(Fault::DataResetFailed);
            }
            self.link.control(C::PsRdy, Normal).await?;
            self.link.vconn = false;
            self.host.notify(Notice::VconnSource(false));
        }
        match self
            .control_response(accepted + timers::DATA_RESET_FAIL_UFP)
            .await?
        {
            C::DataResetComplete => {
                self.host.notify(Notice::DataReset(DataReset::Done));
                Ok(())
            }
            _ => Err(Fault::DataResetFailed),
        }
    }

    /// The DFP's VCONN Power Cycle (§4.6). It resets the plugs.
    async fn restart_cable(&mut self, accepted: Instant) -> Result<(), Fault<P::Error>> {
        let vconn = self.link.vconn;
        let failed = self.link.unpowered().is_some();
        let off_at = if !vconn {
            match self
                .control_response(accepted + timers::VCONN_DISCHARGE)
                .await?
            {
                C::PsRdy => self.link.last_sop,
                _ => return Err(Fault::DataResetFailed),
            }
        } else if self.link.cable.is_some() {
            self.link.phy.set_vconn(false).await.map_err(vconn_fault)?;
            let now = Instant::now();
            if now >= accepted + timers::VCONN_ZERO {
                return Err(Fault::DataResetFailed);
            }
            now
        } else if failed {
            // It is off already, because it has failed. Now it has to come on.
            Instant::now()
        } else {
            // A cable without electronics has no VCONN.
            return Ok(());
        };
        self.data_reset_pause(off_at + timers::VCONN_REAPPLIED)
            .await?;
        // Known from here on, so that a Hard Reset turns it off again.
        self.link.cable = Some(Cable::attached());
        self.link.phy.set_vconn(true).await.map_err(vconn_fault)?;
        self.link.cable = Some(Cable::attached());
        self.link.vconn = true;
        if !vconn || failed {
            self.host.notify(Notice::VconnSource(true));
        }
        Ok(())
    }

    /// Nothing is due from the UFP. But §4.6 has it send PS_RDY after its own
    /// request even if it did not source VCONN, unlike Table 7.4 and Figure
    /// 9.22. That does no harm.
    async fn data_reset_pause(&mut self, until: Instant) -> Result<(), Fault<P::Error>> {
        loop {
            match self.wait_frame(until, Receive::Sop).await {
                Err(Fault::Timeout) => return Ok(()),
                Ok(Frame::Complete(Packet::Control(C::PsRdy))) => {}
                Ok(_) => return Err(Fault::DataResetFailed),
                Err(e) => return Err(e),
            }
        }
    }
}
