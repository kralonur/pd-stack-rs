//! Security, firmware update and extended vendor messages: opaque blocks of
//! any size between both applications and an active cable's plug (§§7.27, 7.28
//! and 6.5.20).

use pd_message::header::ExtendedType as X;
use pd_source::PayloadKind::{self, *};
use pd_source::{CablePlug, ModeTarget, PayloadAnswer};

use crate::modes::Step;
use crate::wire::{Node, Rng};

/// Every block is the beginning of this one. A lost, repeated or exchanged
/// chunk shows.
pub static PATTERN: [u8; 260] = {
    let mut pattern = [0; 260];
    let mut i = 0;
    while i < pattern.len() {
        pattern[i] = (i % 251) as u8 + 1;
        i += 1;
    }
    pattern
};

const KINDS: [PayloadKind; 5] = [
    SecurityRequest,
    FirmwareUpdateRequest,
    Vendor,
    SecurityResponse,
    FirmwareUpdateResponse,
];

/// What a plug answers.
pub fn plug_reply(request: X) -> Option<X> {
    Some(match request {
        X::SecurityRequest => X::SecurityResponse,
        X::FirmwareUpdateRequest => X::FirmwareUpdateResponse,
        X::VendorDefinedExtended => X::VendorDefinedExtended,
        _ => return None,
    })
}

pub struct Payloads {
    /// In the order of `KINDS`, the same for both ports.
    lens: [usize; 5],
    dice: Rng,
    /// Every request is answered at once.
    pub obliging: bool,
    /// From the partner and from the plug.
    pub received: [usize; 2],
}

impl Payloads {
    pub fn new(seed: u64) -> Self {
        let mut dice = Rng(seed);
        let lens = [(); 5].map(|()| match dice.below(4) {
            0 => 2 + dice.below(25) as usize,
            1 => 26 * (1 + dice.below(10) as usize),
            _ => 2 + dice.below(259) as usize,
        });
        Self {
            lens,
            dice,
            obliging: true,
            received: [0; 2],
        }
    }

    fn len(&self, kind: PayloadKind) -> usize {
        let index = KINDS.iter().position(|k| *k == kind);
        self.lens[index.expect("a known kind")]
    }

    pub fn data(&self, kind: PayloadKind) -> &'static [u8] {
        &PATTERN[..self.len(kind)]
    }

    /// The answer, and what `by` sends later.
    pub fn receive(
        &mut self,
        by: Node,
        from: ModeTarget,
        kind: PayloadKind,
        data: &[u8],
    ) -> (PayloadAnswer, Option<Step>) {
        let plug = from != ModeTarget::Partner;
        // A plug returns what it has got.
        let sent = match kind {
            SecurityResponse if plug => SecurityRequest,
            FirmwareUpdateResponse if plug => FirmwareUpdateRequest,
            kind => kind,
        };
        assert_eq!(data, self.data(sent), "{kind:?} from {from:?}");
        self.received[usize::from(plug)] += 1;
        let reply = match kind {
            SecurityRequest => SecurityResponse,
            FirmwareUpdateRequest => FirmwareUpdateResponse,
            // One side has to have the last word.
            Vendor if by == Node::Sink => Vendor,
            _ => return (PayloadAnswer::Received, None),
        };
        match self.dice.below(6) {
            0 if !self.obliging => (PayloadAnswer::NotSupported, None),
            1 if !self.obliging => (
                PayloadAnswer::Received,
                Some(Step::Payload(ModeTarget::Partner, reply)),
            ),
            _ => (PayloadAnswer::Reply, None),
        }
    }

    pub fn random(&mut self) -> Step {
        let near = ModeTarget::Cable(CablePlug::Near);
        let target = [ModeTarget::Partner, ModeTarget::Partner, near][self.dice.below(3) as usize];
        Step::Payload(target, KINDS[self.dice.below(5) as usize])
    }
}
