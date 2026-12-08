use crate::logic::{Quat, QuatError};

#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub struct QuatWord4(pub u8);

impl QuatWord4 {
    #[inline]
    pub const fn from_quats(q0: Quat, q1: Quat, q2: Quat, q3: Quat) -> Self {
        let byte = q0.bits()
            | (q1.bits() << 2)
            | (q2.bits() << 4)
            | (q3.bits() << 6);
        Self(byte)
    }

    #[inline]
    pub const fn get(self, lane: u8) -> Result<Quat, QuatError> {
        if lane > 3 {
            return Err(QuatError::IndexOutOfBounds);
        }
        Ok(Quat::from_bits_masked((self.0 >> (lane * 2)) & 0b11))
    }

    #[inline]
    pub const fn to_u8(self) -> u8 {
        self.0
    }
}

/// Sixteen quaternary digits packed in a single `u32` (little-endian lane `0..=15`).
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub struct QuatWord16(pub u32);

impl QuatWord16 {
    #[inline]
    pub const fn from_word4s(w0: QuatWord4, w1: QuatWord4, w2: QuatWord4, w3: QuatWord4) -> Self {
        let word = (w0.0 as u32)
            | ((w1.0 as u32) << 8)
            | ((w2.0 as u32) << 16)
            | ((w3.0 as u32) << 24);
        Self(word)
    }

    #[inline]
    pub const fn get(self, lane: u8) -> Result<Quat, QuatError> {
        if lane > 15 {
            return Err(QuatError::IndexOutOfBounds);
        }
        Ok(Quat::from_bits_masked(((self.0 >> (lane * 2)) & 0b11) as u8))
    }

    #[inline]
    pub const fn with_set(self, lane: u8, q: Quat) -> Result<Self, QuatError> {
        if lane > 15 {
            return Err(QuatError::IndexOutOfBounds);
        }
        let shift = lane * 2;
        let mask = !(0b11u32 << shift);
        Ok(Self((self.0 & mask) | ((q.bits() as u32) << shift)))
    }

    #[inline]
    pub const fn to_u32(self) -> u32 {
        self.0
    }
}

#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub struct FixedPoint16(pub i16);

impl FixedPoint16 {
    pub const FRAC_BITS: u8 = 8;
    pub const SCALE: i32 = 1 << Self::FRAC_BITS;

    #[inline]
    pub const fn from_int(v: i8) -> Self {
        Self((v as i16) << Self::FRAC_BITS)
    }

    #[inline]
    pub const fn from_quat_scaled(q: Quat, step_q8_8: i16, offset_q8_8: i16) -> Self {
        let prod = (q.bits() as i32) * (step_q8_8 as i32) + (offset_q8_8 as i32);
        Self(prod as i16)
    }

    #[inline]
    pub const fn sat_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    #[inline]
    pub const fn mul_q8_8(self, rhs: Self) -> Self {
        let prod = ((self.0 as i32) * (rhs.0 as i32)) >> Self::FRAC_BITS;
        Self(prod as i16)
    }

    #[inline]
    pub const fn raw(self) -> i16 {
        self.0
    }
}

/// Q16.16 fixed-point number (`raw / 65536`) stored in `i32` for attitude / sensor pipelines.
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub struct FixedPoint32(pub i32);

impl FixedPoint32 {
    pub const FRAC_BITS: u8 = 16;

    #[inline]
    pub const fn from_int(v: i16) -> Self {
        Self((v as i32) << Self::FRAC_BITS)
    }

    #[inline]
    pub const fn from_quat_scaled(q: Quat, step_q16_16: i32, offset_q16_16: i32) -> Self {
        let prod = (q.bits() as i64) * (step_q16_16 as i64) + (offset_q16_16 as i64);
        Self(prod as i32)
    }

    #[inline]
    pub const fn mul_q16_16(self, rhs: Self) -> Self {
        let prod = ((self.0 as i64) * (rhs.0 as i64)) >> Self::FRAC_BITS;
        Self(prod as i32)
    }

    #[inline]
    pub const fn raw(self) -> i32 {
        self.0
    }
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct PrecisionScale {
    pub offset_num: i32,
    pub step_num: i32,
    pub denom: i32,
}

impl PrecisionScale {
    pub const fn new(offset_num: i32, step_num: i32, denom: i32) -> Option<Self> {
        if denom == 0 {
            return None;
        }
        Some(Self {
            offset_num,
            step_num,
            denom,
        })
    }

    #[inline]
    pub const fn eval_scaled(self, q: Quat) -> i64 {
        let level = q.bits() as i64;
        (self.offset_num as i64) + level * (self.step_num as i64)
    }
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct QuantizedSignal {
    pub state: Quat,
    pub precision: PrecisionScale,
}

impl QuantizedSignal {
    #[inline]
    pub const fn new(state: Quat, precision: PrecisionScale) -> Self {
        Self { state, precision }
    }

    #[inline]
    pub const fn value_int(self) -> i64 {
        self.precision.eval_scaled(self.state) / (self.precision.denom as i64)
    }

    #[inline]
    pub const fn value_rem(self) -> i64 {
        self.precision.eval_scaled(self.state) % (self.precision.denom as i64)
    }
}

/// Explicit mapping from a pure quaternary symbol (`00`, `01`, `10`, `11`)
/// to a fixed-point or scaled numeric representation.
/// Keeps `Quat` strictly as a discrete 2-bit symbol rather than an implicit number.
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub struct QuatSymbolMap {
    pub q00: i64,
    pub q01: i64,
    pub q10: i64,
    pub q11: i64,
}

impl QuatSymbolMap {
    #[inline]
    pub const fn new(q00: i64, q01: i64, q10: i64, q11: i64) -> Self {
        Self { q00, q01, q10, q11 }
    }

    #[inline]
    pub const fn value_of(self, sym: Quat) -> i64 {
        match sym {
            Quat::Q00 => self.q00,
            Quat::Q01 => self.q01,
            Quat::Q10 => self.q10,
            Quat::Q11 => self.q11,
        }
    }
}

impl FixedPoint16 {
    #[inline]
    pub fn checked_from_int(v: i16) -> Result<Self, QuatError> {
        let scaled = (v as i32)
            .checked_shl(Self::FRAC_BITS as u32)
            .ok_or(QuatError::NumericOverflow)?;
        let narrowed = i16::try_from(scaled).map_err(|_| {
            if scaled > i16::MAX as i32 {
                QuatError::NumericOverflow
            } else {
                QuatError::NumericUnderflow
            }
        })?;
        Ok(Self(narrowed))
    }

    #[inline]
    pub fn checked_from_quat_mapped(
        sym: Quat,
        map: QuatSymbolMap,
        step_q8_8: i32,
        offset_q8_8: i32,
    ) -> Result<Self, QuatError> {
        let level = map.value_of(sym);
        let scaled_step = level
            .checked_mul(step_q8_8 as i64)
            .ok_or(QuatError::NumericOverflow)?;
        let total = scaled_step
            .checked_add(offset_q8_8 as i64)
            .ok_or(QuatError::NumericOverflow)?;
        let narrowed = i16::try_from(total).map_err(|_| {
            if total > i16::MAX as i64 {
                QuatError::NumericOverflow
            } else {
                QuatError::NumericUnderflow
            }
        })?;
        Ok(Self(narrowed))
    }

    #[inline]
    pub fn checked_add(self, rhs: Self) -> Result<Self, QuatError> {
        let sum = (self.0 as i32) + (rhs.0 as i32);
        if sum > i16::MAX as i32 {
            Err(QuatError::NumericOverflow)
        } else if sum < i16::MIN as i32 {
            Err(QuatError::NumericUnderflow)
        } else {
            Ok(Self(sum as i16))
        }
    }

    #[inline]
    pub fn checked_sub(self, rhs: Self) -> Result<Self, QuatError> {
        let diff = (self.0 as i32) - (rhs.0 as i32);
        if diff > i16::MAX as i32 {
            Err(QuatError::NumericOverflow)
        } else if diff < i16::MIN as i32 {
            Err(QuatError::NumericUnderflow)
        } else {
            Ok(Self(diff as i16))
        }
    }

    #[inline]
    pub fn checked_mul_q8_8(self, rhs: Self) -> Result<Self, QuatError> {
        let prod = (self.0 as i32) * (rhs.0 as i32);
        let shifted = prod >> Self::FRAC_BITS;
        if shifted > i16::MAX as i32 {
            Err(QuatError::NumericOverflow)
        } else if shifted < i16::MIN as i32 {
            Err(QuatError::NumericUnderflow)
        } else {
            Ok(Self(shifted as i16))
        }
    }
}

impl PrecisionScale {
    #[inline]
    pub fn checked_eval_mapped(
        self,
        sym: Quat,
        map: QuatSymbolMap,
    ) -> Result<i64, QuatError> {
        let level = map.value_of(sym);
        let step_part = level
            .checked_mul(self.step_num as i64)
            .ok_or(QuatError::NumericOverflow)?;
        (self.offset_num as i64)
            .checked_add(step_part)
            .ok_or(QuatError::NumericOverflow)
    }

    #[inline]
    pub fn saturating_eval_mapped(self, sym: Quat, map: QuatSymbolMap) -> i64 {
        let level = map.value_of(sym);
        let step_part = level.saturating_mul(self.step_num as i64);
        (self.offset_num as i64).saturating_add(step_part)
    }
}