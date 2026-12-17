//! Bit field helpers shared by the object views.

/// Extracts bits `hi..=lo` of `raw`.
pub(crate) const fn get(raw: u32, hi: u32, lo: u32) -> u32 {
    (raw >> lo) & mask(hi, lo)
}

/// Returns `raw` with bits `hi..=lo` replaced by `value`; excess bits of `value` are dropped.
pub(crate) const fn set(raw: u32, hi: u32, lo: u32, value: u32) -> u32 {
    let m = mask(hi, lo);
    (raw & !(m << lo)) | ((value & m) << lo)
}

/// Returns bit `n` of `raw`.
pub(crate) const fn flag(raw: u32, n: u32) -> bool {
    raw & (1 << n) != 0
}

/// Returns `raw` with bit `n` set to `value`.
pub(crate) const fn set_flag(raw: u32, n: u32, value: bool) -> u32 {
    set(raw, n, n, value as u32)
}

const fn mask(hi: u32, lo: u32) -> u32 {
    u32::MAX >> (31 - (hi - lo))
}
