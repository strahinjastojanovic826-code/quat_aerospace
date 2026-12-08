use crate::fsm::{FaultReason, FlightMode};
use crate::logic::Quat;
use crate::rad_hard::ScrubReport;

#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub struct SystemHealthReport {
    pub mode: Option<FlightMode>,
    pub fault_streak: u8,
    pub last_fault: Option<FaultReason>,
    pub ring_len: usize,
    pub ring_capacity: usize,
    pub buf_len: usize,
    pub buf_tail_valid: bool,
    pub last_scrub: ScrubReport,
}

impl SystemHealthReport {
    #[inline]
    #[must_use]
    pub const fn has_uncorrectable_scrub_faults(&self) -> bool {
        self.last_scrub.uncorrectable_mismatches > 0
    }

    #[inline]
    #[must_use]
    pub const fn ring_utilization_permille(&self) -> u16 {
        if self.ring_capacity == 0 {
            return 0;
        }
        let num = (self.ring_len as u64) * 1000;
        (num / (self.ring_capacity as u64)) as u16
    }
}

/// Deterministic PRNG (xorshift64*) for reproducible no_std simulation and property tests.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct DeterministicRng {
    state: u64,
}

impl DeterministicRng {
    #[inline]
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 { 0x9E37_79B9_7F4A_7C15 } else { seed },
        }
    }

    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    #[inline]
    pub fn next_quat(&mut self) -> Quat {
        let bits = (self.next_u64() & 0b11) as u8;
        Quat::from_bits_masked(bits)
    }
}