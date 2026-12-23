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
        // In three parts, because the product may not fit and small cores divide
        // 64 bits in software.
        let (volts, rest) = (self.0 / 1000, self.0 % 1000);
        let power = (volts.wrapping_mul(current.0))
            .wrapping_add(rest * (current.0 / 1000))
            .wrapping_add(rest * (current.0 % 1000) / 1000);
        Milliwatts(power)
    }
}
