//! A minimal source written directly against the wire. It exercises the
//! simulator and the sink without `pd_source::run`: contracts, EPR Mode,
//! VCONN_Swap and resets, but no queries, alerts or cable discovery.

use embassy_futures::select::{Either, select};
use embassy_time::{Instant, Timer, with_timeout};
use pd_message::epr_mode::{EnterFailure, EprModeAction as Action, EprModeObject};
use pd_message::extended::ExtendedControl as Ec;
use pd_message::header::{ControlType as C, DataType as D, ExtendedType as X};
use pd_message::message::{encode_chunk, encode_control, encode_data};
use pd_message::pdo::SourcePdo;
use pd_message::{
    Body, DataRole, Header, MAX_FRAME_LEN, Message, MessageType, PowerRole, SpecRevision,
};
use pd_phy::{Phy, Rp, RxError, Sop, SourcePhy, TxError, TxMode};
use pd_source::Command;

use crate::bench::{Port, ms};
use crate::plug::Marker;

/// Why the normal flow stopped.
enum Stop {
    SoftReset,
    Protocol,
    /// Received if true, otherwise still to be sent.
    HardReset(bool),
}

type Flow<T> = Result<T, Stop>;

struct Script {
    port: Port,
    spr: Vec<u32>,
    epr: Vec<u32>,
    marker: Option<Marker>,
    id: u8,
    heard: Option<u8>,
    epr_mode: bool,
    contract: bool,
    vconn: bool,
}

pub async fn source(
    port: Port,
    spr: Vec<SourcePdo>,
    epr: Vec<SourcePdo>,
    marker: Option<Marker>,
) -> String {
    let words = |pdos: Vec<SourcePdo>| pdos.iter().map(|pdo| pdo.raw()).collect::<Vec<_>>();
    let (mut spr, epr) = (words(spr), words(epr));
    // EPR Capable (Table 6.8, bit 23).
    spr[0] |= u32::from(!epr.is_empty()) << 23;
    let mut script = Script {
        port,
        spr,
        epr,
        marker,
        id: 0,
        heard: None,
        epr_mode: false,
        contract: false,
        vconn: marker.is_some(),
    };
    loop {
        script.port.set_rp(Rp::TypeC).await.unwrap();
        script.port.vbus_on().await;
        if marker.is_some() {
            script.port.set_vconn(true).await.unwrap();
        }
        let received = script.session().await;
        if !received {
            // A Hard Reset from the sink that comes first is as good.
            let _ = script.port.transmit_hard_reset().await;
        }
        let recover = if script.epr_mode { 1_200 } else { 800 };
        script.reset_ids();
        script.contract = false;
        script.epr_mode = false;
        Timer::after(ms(30)).await;
        if script.vconn {
            script.port.set_vconn(false).await.unwrap();
        }
        script.vconn = marker.is_some();
        script.port.vbus_off().await;
        Timer::after(ms(recover)).await;
    }
}

impl Script {
    fn reset_ids(&mut self) {
        self.id = 0;
        self.heard = None;
    }

    /// Runs until a Hard Reset. True if it was received.
    async fn session(&mut self) -> bool {
        let mut offer = true;
        loop {
            let result = if offer {
                self.negotiate().await
            } else {
                self.serve().await
            };
            let recovered = match result {
                Ok(again) => {
                    offer = again;
                    continue;
                }
                Err(Stop::HardReset(received)) => return received,
                Err(Stop::SoftReset) => {
                    self.reset_ids();
                    self.control(C::Accept).await
                }
                Err(Stop::Protocol) => self.soft_reset().await,
            };
            match recovered {
                Ok(()) => offer = true,
                Err(Stop::HardReset(received)) => return received,
                Err(_) => return false,
            }
        }
    }

    async fn soft_reset(&mut self) -> Flow<()> {
        self.reset_ids();
        self.control(C::SoftReset).await?;
        match self.message(40).await? {
            Some((MessageType::Control(C::Accept), _)) => Ok(()),
            _ => Err(Stop::Protocol),
        }
    }

    // Sending.

    async fn transmit(&mut self, frame: &[u8]) -> Flow<()> {
        self.id = (self.id + 1) % 8;
        match self.port.transmit(Sop::Sop, frame, TxMode::Normal).await {
            // Displaced: the partner has moved on, and its message says where to.
            Ok(_) | Err(TxError::Discarded) => Ok(()),
            Err(TxError::HardReset) => Err(Stop::HardReset(true)),
            Err(_) => Err(Stop::Protocol),
        }
    }

    fn header(&self, kind: MessageType) -> Header {
        Header::new(
            kind,
            self.id,
            PowerRole::Source,
            DataRole::Dfp,
            SpecRevision::Rev3,
        )
    }

    async fn control(&mut self, kind: C) -> Flow<()> {
        let mut buf = [0; 2];
        encode_control(self.header(MessageType::Control(kind)), &mut buf).unwrap();
        self.transmit(&buf).await
    }

    async fn data(&mut self, kind: D, objects: &[u32]) -> Flow<()> {
        let mut buf = [0; 30];
        let len = encode_data(self.header(MessageType::Data(kind)), objects, &mut buf).unwrap();
        self.transmit(&buf[..len]).await
    }

    async fn chunk(&mut self, kind: X, number: u8, block: &[u8]) -> Flow<()> {
        let mut buf = [0; 30];
        let header = self.header(MessageType::Extended(kind));
        let len = encode_chunk(header, number, block, &mut buf).unwrap();
        self.transmit(&buf[..len]).await
    }

    async fn epr_mode(&mut self, action: Action) -> Flow<()> {
        self.data(D::EprMode, &[EprModeObject::new(action).0]).await
    }

    // Receiving.

    /// The next new message, or `None` after `timeout` ms. Extended messages
    /// return their type and first data byte, or the number of a requested chunk.
    async fn message(&mut self, timeout: u64) -> Flow<Option<(MessageType, Vec<u32>)>> {
        let until = Instant::now() + ms(timeout);
        let mut buf = [0; MAX_FRAME_LEN];
        while Instant::now() < until {
            let received = with_timeout(until - Instant::now(), self.port.receive(&mut buf));
            let len = match received.await {
                Err(_) => return Ok(None),
                Ok(Err(RxError::HardReset | RxError::FastRoleSwap | RxError::Phy(()))) => {
                    return Err(Stop::HardReset(true));
                }
                Ok(Ok(received)) if received.sop != Sop::Sop => continue,
                Ok(Ok(received)) => received.len,
            };
            let message = Message::parse(&buf[..len]).unwrap();
            let kind = message.message_type();
            if kind == MessageType::Control(C::SoftReset) {
                return Err(Stop::SoftReset);
            }
            let id = message.header.message_id();
            if self.heard.replace(id) == Some(id) {
                continue;
            }
            let content = match message.body {
                Body::Extended { header, .. } if header.request_chunk() => {
                    vec![u32::from(header.chunk_number())]
                }
                Body::Extended { payload, .. } => vec![u32::from(payload[0])],
                _ => message.objects().to_vec(),
            };
            return Ok(Some((kind, content)));
        }
        Ok(None)
    }

    /// Next sink message in the ready state, or a command. EPR Mode ends in a
    /// Hard Reset when the sink goes silent.
    async fn idle(&mut self) -> Flow<Option<(MessageType, Vec<u32>)>> {
        let mut quiet = 0;
        loop {
            if let Some(message) = self.message(5).await? {
                return Ok(Some(message));
            }
            quiet += 5;
            if self.epr_mode && quiet > 850 {
                return Err(Stop::HardReset(false));
            }
            match self.port.take_command() {
                Some(Command::HardReset) => return Err(Stop::HardReset(false)),
                Some(Command::UpdateOffer) => return Ok(None),
                Some(other) => panic!("the scripted source does not know {other:?}"),
                None => {}
            }
        }
    }

    // Sequences. Each returns whether a new offer comes next.

    async fn negotiate(&mut self) -> Flow<bool> {
        let sent = if self.epr_mode {
            self.send_epr_offer().await
        } else {
            let words = self.spr.clone();
            self.data(D::SourceCapabilities, &words).await
        };
        match sent {
            // Nobody there yet.
            Err(Stop::Protocol) if !self.contract => {
                self.message(150).await?;
                return Ok(true);
            }
            result => result?,
        }
        match self.message(40).await? {
            Some((MessageType::Data(D::Request | D::EprRequest), _)) => self.accept().await,
            Some(_) => Err(Stop::Protocol),
            None => Err(Stop::HardReset(false)),
        }
    }

    async fn accept(&mut self) -> Flow<bool> {
        self.control(C::Accept).await?;
        let supply = self.port.clone();
        let transition = async {
            if supply.with(|w, _| w.referee.sink_needs_time()) {
                Timer::after(ms(28)).await;
            }
            supply.vbus_move().await;
        };
        // Anything the sink says now is an error (§9.2.3.6).
        match select(transition, self.message(1_000)).await {
            Either::First(()) => {}
            Either::Second(Err(Stop::HardReset(received))) => {
                return Err(Stop::HardReset(received));
            }
            Either::Second(_) => return Err(Stop::HardReset(false)),
        }
        self.control(C::PsRdy).await.map_err(|stop| match stop {
            Stop::HardReset(received) => Stop::HardReset(received),
            _ => Stop::HardReset(false),
        })?;
        self.contract = true;
        self.port.set_rp(Rp::SinkTxOk).await.unwrap();
        Ok(false)
    }

    async fn serve(&mut self) -> Flow<bool> {
        let Some((kind, content)) = self.idle().await? else {
            self.port.set_rp(Rp::SinkTxNg).await.unwrap();
            return match self.message(18).await? {
                None => Ok(true),
                Some((kind, content)) => {
                    // The sink was faster. Its sequence comes first, then the offer.
                    self.respond(kind, content).await?;
                    Ok(true)
                }
            };
        };
        self.respond(kind, content).await
    }

    async fn respond(&mut self, kind: MessageType, content: Vec<u32>) -> Flow<bool> {
        match kind {
            MessageType::Data(D::Request | D::EprRequest) => return self.accept().await,
            MessageType::Control(C::GetSourceCap) if self.epr_mode => {
                let words = self.spr.clone();
                self.data(D::SourceCapabilities, &words).await?;
            }
            MessageType::Control(C::GetSourceCap) => return Ok(true),
            MessageType::Control(C::VconnSwap) => self.swap_vconn().await?,
            MessageType::Control(C::NotSupported) | MessageType::Data(D::Alert) => {}
            MessageType::Data(D::EprMode) => match EprModeObject(content[0]).action() {
                Action::Enter { .. } => {
                    self.epr_mode(Action::EnterAcknowledged).await?;
                    if !self.marker.is_some_and(|marker| marker.epr) {
                        let reason = EnterFailure::CableNotEprCapable;
                        self.epr_mode(Action::EnterFailed(reason)).await?;
                        return Ok(false);
                    }
                    self.epr_mode(Action::EnterSucceeded).await?;
                    self.epr_mode = true;
                    return Ok(true);
                }
                _ => {
                    self.epr_mode = false;
                    return Ok(true);
                }
            },
            MessageType::Extended(X::ExtendedControl) => match Ec::from_type(content[0] as u8) {
                Ec::EprKeepAlive => {
                    let ack = Ec::EprKeepAliveAck.to_bytes();
                    self.chunk(X::ExtendedControl, 0, &ack).await?;
                }
                Ec::EprGetSourceCap if self.epr_mode => return Ok(true),
                Ec::EprGetSourceCap => self.send_epr_offer().await?,
                _ => self.control(C::NotSupported).await?,
            },
            _ => self.control(C::NotSupported).await?,
        }
        Ok(false)
    }

    async fn send_epr_offer(&mut self) -> Flow<()> {
        let mut words = self.spr.clone();
        words.resize(7, 0);
        words.extend(&self.epr);
        let block: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        self.chunk(X::EprSourceCapabilities, 0, &block).await?;
        for number in 1..block.len().div_ceil(26) as u8 {
            match self.message(27).await? {
                Some((MessageType::Extended(X::EprSourceCapabilities), content))
                    if content == [u32::from(number)] => {}
                _ => return Err(Stop::Protocol),
            }
            self.chunk(X::EprSourceCapabilities, number, &block).await?;
        }
        Ok(())
    }

    async fn swap_vconn(&mut self) -> Flow<()> {
        self.control(C::Accept).await?;
        if self.vconn {
            match self.message(100).await? {
                Some((MessageType::Control(C::PsRdy), _)) => {}
                _ => return Err(Stop::HardReset(false)),
            }
            self.port.set_vconn(false).await.unwrap();
        } else {
            self.port.set_vconn(true).await.unwrap();
            self.control(C::PsRdy).await?;
        }
        self.vconn = !self.vconn;
        Ok(())
    }
}
