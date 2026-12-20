//! Local information responders (§§7.20–7.26). Replies belong to the
//! partner's AMS: no collision avoidance.

use pd_message::SpecRevision;
use pd_message::country::{CountryCodes, CountryInfo};
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::message::Objects;
use pd_message::status::{
    Alert, BatteryCapabilities, BatterySnapshot, BatteryStatus, ManufacturerInfo, Revision, Status,
};
use pd_message::vdm::{Command, CommandType, SvdmVersion, VdmHeader};
use pd_phy::{Phy, TxMode::Normal};

use crate::exchange::{Exchange, Host, Notice};
use crate::link::{Fault, Frame, Packet, Receive};
use crate::payload::PayloadKind;

impl<P: Phy, H: Host> Exchange<'_, P, H> {
    /// Answer a request that does not depend on the power role. Returns the
    /// packet if it is not one of those.
    pub async fn respond(&mut self, packet: Packet) -> Result<Option<Packet>, Fault<P::Error>> {
        let rev3 = self.link.revision() == SpecRevision::Rev3;
        match packet {
            // New data and extended types are not PD 2.0 AMSs (§6.7.1).
            Packet::Data(D::Alert | D::EprMode | D::GetCountryInfo, _) | Packet::Extended(_)
                if !rev3 =>
            {
                self.unsupported().await?
            }
            Packet::Control(C::GetRevision) if rev3 => {
                self.link
                    .data(D::Revision, &[Revision::R3_3_V1_0.0], Normal)
                    .await?
            }
            Packet::Control(C::GetStatus) if rev3 => self.give_status().await?,
            Packet::Control(C::GetCountryCodes) if rev3 => self.give_country_codes().await?,
            Packet::Data(D::GetCountryInfo, words) => {
                let &[request] = words.as_slice() else {
                    return Err(Fault::Protocol);
                };
                self.give_country_info(request).await?
            }
            Packet::Extended(kind @ (X::GetBatteryCap | X::GetBatteryStatus)) => {
                self.give_battery(kind).await?
            }
            Packet::Extended(X::GetManufacturerInfo) => self.give_manufacturer().await?,
            Packet::Data(D::VendorDefined, words) => self.incoming_vdm(words).await?,
            Packet::Extended(message) => match PayloadKind::from_type(message) {
                Some(kind) => self.incoming_payload(kind).await?,
                None => return Ok(Some(packet)),
            },
            // A DFP never receives it (Table 7.4).
            Packet::Data(D::EnterUsb, words) if rev3 && !self.link.is_dfp() => {
                self.incoming_enter_usb(words).await?
            }
            other => return Ok(Some(other)),
        }
        Ok(None)
    }

    pub async fn unsupported(&mut self) -> Result<(), Fault<P::Error>> {
        if self.link.too_late() {
            return Ok(());
        }
        let response = match self.link.revision() {
            SpecRevision::Rev2 => C::Reject,
            SpecRevision::Rev3 => C::NotSupported,
        };
        self.link.control(response, Normal).await
    }

    /// The policy's snapshot, unless it contradicts the advertised batteries.
    fn local_status(&self) -> Option<Status> {
        let status = self.host.status()?;
        // Table 6.60 uses BatteryRef order, unlike the Alert slot flags.
        let mut inputs = status.present_battery_input();
        if status.battery_powered() && inputs == 0 {
            return None;
        }
        while inputs != 0 {
            let slot = inputs.trailing_zeros() as u8;
            if !self.host.battery(slot)?.status().present() {
                return None;
            }
            inputs &= inputs - 1;
        }
        Some(status)
    }

    /// Can the policy back this alert with the data the partner may ask for?
    pub fn can_alert(&self, alert: Alert) -> bool {
        (!alert.wants_status() || self.local_status().is_some())
            && alert
                .changed_batteries()
                .all(|slot| self.host.battery(slot.get()).is_some())
    }

    /// Serve the query that an acknowledged Alert provokes. The partner may
    /// skip it. Do not start another AMS during the response window, or
    /// swallow a different incoming request (§9.2.8). Returns false if the
    /// partner does not support Alert.
    pub async fn alerted(&mut self, alert: Alert) -> Result<bool, Fault<P::Error>> {
        let deadline = self.link.response_deadline();
        match self.wait_frame(deadline, Receive::Sop).await {
            Ok(Frame::Complete(Packet::Control(C::NotSupported)))
                if self.link.last_sop < deadline =>
            {
                return Ok(false);
            }
            Ok(Frame::Complete(Packet::Extended(X::GetBatteryStatus)))
                if alert.battery_status_change() =>
            {
                self.give_battery(X::GetBatteryStatus)
                    .await
                    .map_err(Fault::during_ams)?;
            }
            Ok(Frame::Complete(Packet::Control(C::GetStatus))) => {
                self.give_status().await.map_err(Fault::during_ams)?;
            }
            Err(Fault::Timeout) => {}
            Ok(frame) => return Err(Fault::Intervening(self.link.keep(frame))),
            Err(e) => return Err(e),
        }
        Ok(true)
    }

    async fn give_status(&mut self) -> Result<(), Fault<P::Error>> {
        let Some(status) = self.local_status() else {
            return self.unsupported().await;
        };
        self.extended(X::Status, status.as_bytes()).await?;
        self.host.notify(Notice::StatusSent(status));
        Ok(())
    }

    async fn give_battery(&mut self, kind: X) -> Result<(), Fault<P::Error>> {
        // Ignore appended fields (§6.5), never substitute slot zero for a missing reference.
        let index = *self.link.block().first().ok_or(Fault::Protocol)?;
        let battery = self.host.battery(index);
        if kind == X::GetBatteryStatus {
            let status = battery.map_or(BatteryStatus::INVALID_REFERENCE, BatterySnapshot::status);
            self.link.data(D::BatteryStatus, &[status.0], Normal).await
        } else {
            let block = battery.map_or(
                BatteryCapabilities::INVALID_REFERENCE,
                BatterySnapshot::capabilities,
            );
            self.extended(X::BatteryCapabilities, &block).await
        }
    }

    async fn give_manufacturer(&mut self) -> Result<(), Fault<P::Error>> {
        // Table 6.65: target zero ignores the reference; target one uses a battery slot.
        let info = match self.link.block() {
            [0, _, ..] => Some(self.host.manufacturer()),
            [1, index, ..] => self
                .host
                .battery(*index)
                .and_then(BatterySnapshot::manufacturer),
            [_, _, ..] => None,
            _ => return Err(Fault::Protocol),
        };
        if let Some(info) = info {
            let (block, len) = info.to_block();
            self.extended(X::ManufacturerInfo, &block[..len]).await
        } else {
            self.extended(X::ManufacturerInfo, ManufacturerInfo::NOT_SUPPORTED)
                .await
        }
    }

    async fn give_country_codes(&mut self) -> Result<(), Fault<P::Error>> {
        let Some(codes) = CountryCodes::new(self.host.country_info()) else {
            return self.unsupported().await;
        };
        self.extended(X::CountryCodes, codes.as_bytes()).await
    }

    async fn give_country_info(&mut self, request: u32) -> Result<(), Fault<P::Error>> {
        let countries = self.host.country_info();
        if countries.is_empty() {
            return self.unsupported().await;
        }
        // CCDO B15…0 are reserved (Table 6.26).
        let code = &request.to_be_bytes()[..2];
        if let Some(info) = countries
            .iter()
            .find(|info| info.code().bytes() == code)
            .copied()
        {
            self.extended(X::CountryInfo, info.as_bytes()).await
        } else {
            self.extended(X::CountryInfo, &CountryInfo::unsupported(request))
                .await
        }
    }

    async fn incoming_vdm(&mut self, objects: Objects) -> Result<(), Fault<P::Error>> {
        let words = objects.as_slice();
        let header = VdmHeader(words[0]);
        if !header.is_structured() {
            return self.incoming_vendor(objects).await;
        }
        if header.command_type() != CommandType::Req {
            return Ok(());
        }
        if header.command() == Command::Attention {
            self.incoming_attention(header, &words[1..]);
            return Ok(());
        }
        let version = if self.link.revision() == SpecRevision::Rev2 {
            SvdmVersion::V1_0
        } else {
            header.version()
        };
        // Only a Discover Identity REQ negotiates the version for future
        // initiations. A version that is still unknown gets the highest known
        // one (§8.5.1). Never echo reserved bits or extra VDOs.
        if header.is_discover_identity() && words.len() == 1 {
            self.link.discovery.version = self.link.discovery.version.min(version);
            // The list of SVIDs starts again (§8.6.2).
            self.svid_page = 0;
            // PD 2.0 Table 6-41: a DFP never acknowledges.
            let answers = self.link.revision() != SpecRevision::Rev2 || !self.link.is_dfp();
            if answers && let Some((ack, len)) = self.host.identity(version) {
                return self.link.data(D::VendorDefined, &ack[..len], Normal).await;
            }
        }
        self.incoming_mode(header, &words[1..], version).await
    }
}
