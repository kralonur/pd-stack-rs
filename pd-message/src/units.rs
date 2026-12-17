//! Physical quantities carried in PD objects, in SI-derived integer units.

/// Voltage in millivolts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Millivolts(pub u32);

/// Current in milliamperes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Milliamps(pub u32);

/// Power in milliwatts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Milliwatts(pub u32);

impl Millivolts {
    /// Power drawn at `current` for this voltage.
    pub const fn power(self, current: Milliamps) -> Milliwatts {
        Milliwatts((self.0 as u64 * current.0 as u64 / 1000) as u32)
    }
}
