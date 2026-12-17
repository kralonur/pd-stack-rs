//! Country Codes and Country Info (Tables 6.26, 6.68–6.69).
//! Validate the alpha-2 wire format, not membership in the ISO registry.

/// A Country Codes block has two header bytes and up to 12 code pairs.
const MAX_CODES: usize = 12;
/// A Country Info block has four header bytes and 1–22 bytes of agency data.
const MAX_DATA: usize = 22;

/// ISO 3166-1 alpha-2 code. Use uppercase ASCII, e.g. `*b"CN"`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CountryCode([u8; 2]);

impl CountryCode {
    pub const fn new(code: [u8; 2]) -> Option<Self> {
        if code[0].is_ascii_uppercase() && code[1].is_ascii_uppercase() {
            Some(Self(code))
        } else {
            None
        }
    }

    pub const fn bytes(self) -> [u8; 2] {
        self.0
    }

    /// The first character occupies B31…24, unlike the extended replies.
    pub const fn request(self) -> u32 {
        u32::from_be_bytes([self.0[0], self.0[1], 0, 0])
    }
}

/// Ordered list of supported country codes, owned by the recipient.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CountryCodes([u8; 2 + 2 * MAX_CODES]);

impl CountryCodes {
    /// Local lists must be nonempty, unique and fit in one chunk.
    pub fn new(entries: &[CountryInfo]) -> Option<Self> {
        if !(1..=MAX_CODES).contains(&entries.len()) {
            return None;
        }
        let mut block = Self([0; 2 + 2 * MAX_CODES]);
        for entry in entries {
            if block.iter().any(|code| code == entry.code()) {
                return None;
            }
            let start = block.as_bytes().len();
            block.0[start..start + 2].copy_from_slice(&entry.code().bytes());
            block.0[0] += 1;
        }
        Some(block)
    }

    pub fn from_block(data: &[u8]) -> Option<Self> {
        let count = usize::from(*data.first()?);
        if !(1..=MAX_CODES).contains(&count) {
            return None;
        }
        let codes = data.get(2..2 + count * 2)?;
        if !codes.iter().all(u8::is_ascii_uppercase) {
            return None;
        }
        let mut block = Self([0; 2 + 2 * MAX_CODES]);
        block.0[0] = count as u8;
        block.0[2..2 + codes.len()].copy_from_slice(codes);
        Some(block)
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.0[..2 + 2 * usize::from(self.0[0])]
    }

    pub fn iter(&self) -> impl Iterator<Item = CountryCode> {
        self.as_bytes()[2..]
            .as_chunks::<2>()
            .0
            .iter()
            .copied()
            .map(CountryCode)
    }
}

/// Agency-defined data for one country. The payload is binary, not a string.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CountryInfo {
    block: [u8; 4 + MAX_DATA],
    len: u8,
}

impl CountryInfo {
    pub fn new(code: CountryCode, data: &[u8]) -> Option<Self> {
        if !(1..=MAX_DATA).contains(&data.len()) {
            return None;
        }
        let mut block = [0; 4 + MAX_DATA];
        block[..2].copy_from_slice(&code.bytes());
        block[4..4 + data.len()].copy_from_slice(data);
        Some(Self {
            block,
            len: (4 + data.len()) as u8,
        })
    }

    pub fn from_block(data: &[u8]) -> Option<Self> {
        let [a, b, _, _, rest @ ..] = data else {
            return None;
        };
        Self::new(
            CountryCode::new([*a, *b])?,
            &rest[..rest.len().min(MAX_DATA)],
        )
    }

    pub const fn code(&self) -> CountryCode {
        CountryCode([self.block[0], self.block[1]])
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.block[..self.len as usize]
    }

    pub fn data(&self) -> &[u8] {
        &self.as_bytes()[4..]
    }

    /// Table 6.68: echo even an unrecognized CCDO, ignoring its reserved bits.
    pub fn unsupported(request: u32) -> [u8; 21] {
        let mut block = *b"\0\0\0\0Unsupported Code\0";
        block[..2].copy_from_slice(&request.to_be_bytes()[..2]);
        block
    }
}
