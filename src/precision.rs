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

/// Rounding policy for fixed-point division and scaling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoundingMode {
    /// Round toward zero (standard integer truncation).
    Trunc,
    /// Round toward negative infinity (`-infinity`).
    Floor,
    /// Round to nearest integer, ties away from zero.
    RoundNearest,
}

#[inline(always)]
const fn div_i128_rounded(num: i128, den: i128, mode: RoundingMode) -> i128 {
    match mode {
        RoundingMode::Trunc => num / den,
        RoundingMode::Floor => {
            let q = num / den;
            let r = num % den;
            let opposite_signs = (r < 0 && den > 0) || (r > 0 && den < 0);
            if r != 0 && opposite_signs {
                q - 1
            } else {
                q
            }
        }
        RoundingMode::RoundNearest => {
            let q = num / den;
            let r = num % den;
            let abs_den = den.unsigned_abs();
            let twice_abs_r = (r.unsigned_abs()) << 1;
            if twice_abs_r >= abs_den {
                if num >= 0 {
                    q + 1
                } else {
                    q - 1
                }
            } else {
                q
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrecisionError {
    DivisionByZero,
    Overflow,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Fixed32(pub i64);

impl Fixed32 {

    pub const FRAC_BITS: u8 = 32;
    pub const ZERO: Self = Self(0);

    #[inline(always)]
    pub const fn clamp_i128(val: i128) -> Self {
        if val > i64::MAX as i128 {
            Self(i64::MAX)
        } else if val < i64::MIN as i128 {
            Self(i64::MIN)
        } else {
            Self(val as i64)
        }
    }

    /// Saturating absolute value (`i64::MIN` saturates to `i64::MAX`).
    #[inline(always)]
    pub const fn abs_sat(self) -> Self {
        if self.0 == i64::MIN {
            Self(i64::MAX)
        } else if self.0 < 0 {
            Self(-self.0)
        } else {
            self
        }
    }

    /// Maps sign and saturation extremes onto a 4-state quaternary symbol (`Quat`):
    /// - `Quat::Zero`  -> `0`
    /// - `Quat::One`   -> positive (`> 0`)
    /// - `Quat::Two`   -> negative (`< 0`, non-extreme)
    /// - `Quat::Three` -> extreme / saturated (`i64::MIN` or `i64::MAX`)
    #[inline(always)]
pub const fn sign_quat(self) -> Quat {
    if self.0 == i64::MAX || self.0 == i64::MIN {
        Quat::Q11
    } else if self.0 > 0 {
        Quat::Q01
    } else if self.0 < 0 {
        Quat::Q10
    } else {
        Quat::Q00
    }
}

    /// Applies a symmetric deadband around zero (`|self| <= band => ZERO`).
    #[inline(always)]
    pub const fn deadband(self, band: Self) -> Self {
        let b = band.abs_sat().0;
        if self.0 > -b && self.0 < b {
            Self::ZERO
        } else {
            self
        }
    }

    /// Limits change from `prev` to `self` by at most `max_step` per tick.
    #[inline(always)]
    pub const fn rate_limit(self, prev: Self, max_step: Self) -> Self {
        let step = max_step.abs_sat();
        let diff = self.0.saturating_sub(prev.0);
        if diff > step.0 {
            Self(prev.0.saturating_add(step.0))
        } else if diff < -step.0 {
            Self(prev.0.saturating_sub(step.0))
        } else {
            self
        }
    }

    /// Q32.32 multiplication with configurable rounding mode and saturation.
    #[inline(always)]
    pub const fn mul_q32_rounded(self, rhs: Self, mode: RoundingMode) -> Self {
        let prod = (self.0 as i128) * (rhs.0 as i128);
        let shift = Self::FRAC_BITS as u32;
        let den = 1i128 << shift;
        let scaled = match mode {
            RoundingMode::Trunc => prod >> shift,
            _ => div_i128_rounded(prod, den, mode),
        };
        Self::clamp_i128(scaled)
    }

    /// Q32.32 division with configurable rounding mode and zero/overflow protection.
    #[inline(always)]
    pub const fn try_div_q32_rounded(
        self,
        rhs: Self,
        mode: RoundingMode,
    ) -> Result<Self, PrecisionError> {
        if rhs.0 == 0 {
            return Err(PrecisionError::DivisionByZero);
        }
        let num = (self.0 as i128) << (Self::FRAC_BITS as u32);
        let q = div_i128_rounded(num, rhs.0 as i128, mode);
        if q > (i64::MAX as i128) || q < (i64::MIN as i128) {
            return Err(PrecisionError::Overflow);
        }
        Ok(Self(q as i64))
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct GearRatio {
    pub input_pulses: i64,
    pub output_units_q32: Fixed32,
}

impl GearRatio {

    #[inline]
    pub const fn new(input_pulses: i64, output_units_q32: Fixed32) -> Self {
        Self {
            input_pulses,
            output_units_q32,
        }
    }

    /// Converts input pulses to `Fixed32` output units with rounding and overflow checks.
    #[inline(always)]
    pub const fn try_pulses_to_output(
        self,
        pulses: i64,
        mode: RoundingMode,
    ) -> Result<Fixed32, PrecisionError> {
        if self.input_pulses == 0 {
            return Err(PrecisionError::DivisionByZero);
        }
        let num = (self.output_units_q32.0 as i128) * (pulses as i128);
        let den = self.input_pulses as i128;
        let out = div_i128_rounded(num, den, mode);
        if out > (i64::MAX as i128) || out < (i64::MIN as i128) {
            return Err(PrecisionError::Overflow);
        }
        Ok(Fixed32(out as i64))
    }

    /// Converts `Fixed32` output units to pulses with rounding and overflow checks.
    #[inline(always)]
    pub const fn try_output_to_pulses(
        self,
        output: Fixed32,
        mode: RoundingMode,
    ) -> Result<i64, PrecisionError> {
        if self.output_units_q32.0 == 0 {
            return Err(PrecisionError::DivisionByZero);
        }
        let num = (output.0 as i128) * (self.input_pulses as i128);
        let den = self.output_units_q32.0 as i128;
        let pulses = div_i128_rounded(num, den, mode);
        if pulses > (i64::MAX as i128) || pulses < (i64::MIN as i128) {
            return Err(PrecisionError::Overflow);
        }
        Ok(pulses as i64)
    }
}

/// Fixed-size sliding window for execution time (`ns`) without heap allocations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JitterWindow<const W: usize> {
    samples: [u64; W],
    idx: usize,
    count: usize,
    sum_ns: u128,
}

impl<const W: usize> JitterWindow<W> {
    pub const fn new() -> Self {
        Self {
            samples: [0; W],
            idx: 0,
            count: 0,
            sum_ns: 0,
        }
    }

    #[inline(always)]
    pub fn push(&mut self, sample_ns: u64) {
        if W == 0 {
            return;
        }
        if self.count == W {
            let evicted = self.samples[self.idx] as u128;
            self.sum_ns = self.sum_ns.saturating_sub(evicted);
        } else {
            self.count += 1;
        }
        self.samples[self.idx] = sample_ns;
        self.sum_ns = self.sum_ns.saturating_add(sample_ns as u128);
        self.idx = (self.idx + 1) % W;
    }

    #[inline(always)]
    pub fn avg_ns(&self) -> u64 {
        if W == 0 || self.count == 0 {
            return 0;
        }
        (self.sum_ns / (self.count as u128)) as u64
    }

    #[inline(always)]
    pub fn window_jitter_ns(&self) -> u64 {
        if W == 0 || self.count == 0 {
            return 0;
        }
        let mut min_v = u64::MAX;
        let mut max_v = 0u64;
        let mut i = 0usize;
        while i < self.count {
            let v = self.samples[i];
            if v < min_v {
                min_v = v;
            }
            if v > max_v {
                max_v = v;
            }
            i += 1;
        }
        max_v.saturating_sub(min_v)
    }
}

impl<const W: usize> Default for JitterWindow<W> {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RtBudget {
    pub period_ns: u64,
}

impl RtBudget {

    #[inline(always)]
    pub const fn new(period_ns: u64) -> Self {
        Self { period_ns }
    }

    #[inline(always)]
    pub const fn record_tick(&mut self, elapsed_ns: u64) -> bool {
        elapsed_ns <= self.period_ns
    }

    /// Returns remaining time budget (`ns`) for a specific execution duration.
    /// Positive means headroom left; negative means deadline overrun.
    #[inline(always)]
    pub const fn headroom_for_ns(&self, exec_ns: u64) -> i128 {
        (self.period_ns as i128) - (exec_ns as i128)
    }

    /// Records a tick while also updating a sliding `JitterWindow` and returning
    /// `true` if `elapsed_ns <= period_ns + grace_ns`.
    #[inline(always)]
    pub fn record_tick_with_grace<const W: usize>(
        &mut self,
        elapsed_ns: u64,
        grace_ns: u64,
        window: &mut JitterWindow<W>,
    ) -> bool {
        window.push(elapsed_ns);
        let on_time = self.record_tick(elapsed_ns);
        if on_time {
            true
        } else {
            let effective_budget = self.period_ns.saturating_add(grace_ns);
            elapsed_ns <= effective_budget
        }
    }
}