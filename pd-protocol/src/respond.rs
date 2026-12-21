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
use crate::modes::{AltMode, ModeEvent};
use crate::payload::PayloadKind;
use crate::query::EprBlock;

/// What a port says to a message. [`Exchange::answer_with`] sends them all: every
/// other place that sends something would cost a lot of code.
#[derive(Debug)]
pub enum Response {
    /// There is nothing to say, or it has been said.
    None,
    /// A Reject in PD 2.0.
    Unsupported,
    Control(C),
    Data(D, Objects),
    Extended(X, EprBlock),
    /// The policy learns that the partner has got it.
    Status(Status),
    /// A page of SVIDs, and where the next one starts.
    Svids(Objects, usize),
    /// The ACK for a mode that this port has entered.
    Entered(Objects, AltMode),
}

impl Response {
    /// Up to seven objects.
    pub fn data(kind: D, words: &[u32]) -> Self {
        Self::Data(kind, Objects::new(words).unwrap_or_default())
    }

    /// Up to 44 bytes.
    pub fn extended(kind: X, data: &[u8]) -> Self {
        let mut block = [0; _];
        let len = data.len().min(block.len());
        block[..len].copy_from_slice(&data[..len]);
        Self::Extended(kind, (block, len))
    }
}

impl<P: Phy, H: Host> Exchange<'_, '_, P, H> {
    /// Answer a request that does not depend on the power role. Returns the
    /// packet if it is not one of those.
    pub async fn respond(&mut self, packet: Packet) -> Result<Option<Packet>, Fault<P::Error>> {
        let rev3 = self.link.revision() == SpecRevision::Rev3;
        let response = match packet {
            // New data and extended types are not PD 2.0 AMSs (§6.7.1).
            Packet::Data(D::Alert | D::EprMode | D::GetCountryInfo) | Packet::Extended(_)
                if !rev3 =>
            {
                Response::Unsupported
            }
            Packet::Control(C::GetRevision) if rev3 => {
                Response::data(D::Revision, &[Revision::R3_3_V1_0.0])
            }
            Packet::Control(C::GetStatus) if rev3 => self.give_status(),
            Packet::Control(C::GetCountryCodes) if rev3 => self.give_country_codes(),
            Packet::Data(D::GetCountryInfo) => {
                let &[request] = self.link.words() else {
                    return Err(Fault::Protocol);
                };
                self.give_country_info(request)
            }
            Packet::Extended(kind @ (X::GetBatteryCap | X::GetBatteryStatus)) => {
                self.give_battery(kind)?
            }
            Packet::Extended(X::GetManufacturerInfo) => self.give_manufacturer()?,
            Packet::Data(D::VendorDefined) => self.incoming_vdm().await?,
            Packet::Extended(message) => match PayloadKind::from_type(message) {
                Some(kind) => self.incoming_payload(kind).await?,
                None => return Ok(Some(packet)),
            },
            // A DFP never receives it (Table 7.4).
            Packet::Data(D::EnterUsb) if rev3 && !self.link.is_dfp() => {
                self.incoming_enter_usb()?
            }
            other => return Ok(Some(other)),
        };
        self.answer_with(response).await?;
        Ok(None)
    }

    pub async fn answer_with(&mut self, response: Response) -> Result<(), Fault<P::Error>> {
        let sent = match &response {
            Response::None => return Ok(()),
            Response::Unsupported if self.link.too_late() => return Ok(()),
            Response::Unsupported | Response::Control(_) => {
                let kind = match (&response, self.link.revision()) {
                    (Response::Control(kind), _) => *kind,
                    (_, SpecRevision::Rev2) => C::Reject,
                    (_, SpecRevision::Rev3) => C::NotSupported,
                };
                self.link.control(kind, Normal).await
            }
            Response::Data(_, words) | Response::Svids(words, _) | Response::Entered(words, _) => {
                let kind = match response {
                    Response::Data(kind, _) => kind,
                    _ => D::VendorDefined,
                };
                self.link.data(kind, words.as_slice(), Normal).await
            }
            Response::Extended(..) | Response::Status(_) => {
                let (kind, block) = match &response {
                    Response::Extended(kind, (block, len)) => (*kind, &block[..*len]),
                    Response::Status(status) => (X::Status, status.as_bytes()),
                    _ => return Ok(()),
                };
                self.extended(kind, block).await
            }
        };
        match response {
            Response::Status(status) if sent.is_ok() => {
                self.host.notify(Notice::StatusSent(status));
            }
            Response::Svids(_, next) if sent.is_ok() => *self.svid_page = next,
            // A lost GoodCRC does not undo it: the DFP has most likely seen the
            // ACK, and if not, it may enter or exit the mode again.
            Response::Entered(_, mode) => {
                self.modes.insert(mode);
                self.mode_event(ModeEvent::Entered(mode));
            }
            _ => {}
        }
        sent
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
        let response = match self.wait_frame(deadline, Receive::Sop).await {
            Ok(Frame::Complete(Packet::Control(C::NotSupported)))
                if self.link.last_sop < deadline =>
            {
                return Ok(false);
            }
            Ok(Frame::Complete(Packet::Extended(X::GetBatteryStatus)))
                if alert.battery_status_change() =>
            {
                self.give_battery(X::GetBatteryStatus)?
            }
            Ok(Frame::Complete(Packet::Control(C::GetStatus))) => self.give_status(),
            Err(Fault::Timeout) => Response::None,
            Ok(frame) => return Err(Fault::Intervening(self.link.keep(frame))),
            Err(e) => return Err(e),
        };
        (self.answer_with(response).await).map_err(Fault::during_ams)?;
        Ok(true)
    }

    fn give_status(&self) -> Response {
        self.local_status()
            .map_or(Response::Unsupported, Response::Status)
    }

    fn give_battery(&self, kind: X) -> Result<Response, Fault<P::Error>> {
        // Ignore appended fields (§6.5), never substitute slot zero for a missing reference.
        let index = *self.link.block().first().ok_or(Fault::Protocol)?;
        let battery = self.host.battery(index);
        Ok(if kind == X::GetBatteryStatus {
            let status = battery.map_or(BatteryStatus::INVALID_REFERENCE, BatterySnapshot::status);
            Response::data(D::BatteryStatus, &[status.0])
        } else {
            let block = battery.map_or(
                BatteryCapabilities::INVALID_REFERENCE,
                BatterySnapshot::capabilities,
            );
            Response::extended(X::BatteryCapabilities, &block)
        })
    }

    fn give_manufacturer(&self) -> Result<Response, Fault<P::Error>> {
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
        let block = info.map(ManufacturerInfo::to_block);
        let block = match &block {
            Some((block, len)) => &block[..*len],
            None => ManufacturerInfo::NOT_SUPPORTED,
        };
        Ok(Response::extended(X::ManufacturerInfo, block))
    }

    fn give_country_codes(&self) -> Response {
        match CountryCodes::new(self.host.country_info()) {
            Some(codes) => Response::extended(X::CountryCodes, codes.as_bytes()),
            None => Response::Unsupported,
        }
    }

    fn give_country_info(&self, request: u32) -> Response {
        let countries = self.host.country_info();
        if countries.is_empty() {
            return Response::Unsupported;
        }
        // CCDO B15…0 are reserved (Table 6.26).
        let code = &request.to_be_bytes()[..2];
        match countries.iter().find(|info| info.code().bytes() == code) {
            Some(info) => Response::extended(X::CountryInfo, info.as_bytes()),
            None => Response::extended(X::CountryInfo, &CountryInfo::unsupported(request)),
        }
    }

    async fn incoming_vdm(&mut self) -> Result<Response, Fault<P::Error>> {
        let objects = self.link.words;
        let words = objects.as_slice();
        let header = VdmHeader(words[0]);
        if !header.is_structured() {
            return Ok(self.incoming_vendor(objects));
        }
        if header.command_type() != CommandType::Req {
            return Ok(Response::None);
        }
        if header.command() == Command::Attention {
            self.incoming_attention(header, &words[1..]);
            return Ok(Response::None);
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
            *self.svid_page = 0;
            // PD 2.0 Table 6-41: a DFP never acknowledges.
            let answers = self.link.revision() != SpecRevision::Rev2 || !self.link.is_dfp();
            if answers && let Some((ack, len)) = self.host.identity(version) {
                return Ok(Response::data(D::VendorDefined, &ack[..len]));
            }
        }
        self.incoming_mode(header, &words[1..], version).await
    }
}
