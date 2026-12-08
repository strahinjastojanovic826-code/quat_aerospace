use crate::logic::{Quat, QuatError};

#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub struct ScrubReport {
    pub bytes_checked: usize,
    pub corrected_bytes: usize,
    pub uncorrectable_mismatches: usize,
}

pub fn crc8_atm(data: &[u8]) -> u8 {
    let mut crc: u8 = 0x00;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`) for telemetry frames & NVM blocks.
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Performs per-quat (2-bit lane) TMR majority voting across 3 packed bytes (`a`, `b`, `c`).
#[inline]
pub const fn tmr_vote_quats_in_byte(a: u8, b: u8, c: u8) -> u8 {
    let mut out: u8 = 0;
    let mut shift: u8 = 0;
    while shift < 8 {
        let qa = (a >> shift) & 0b11;
        let qb = (b >> shift) & 0b11;
        let qc = (c >> shift) & 0b11;

        let voted = if qa == qb || qa == qc {
            qa
        } else if qb == qc {
            qb
        } else {
            // Unanimous disagreement in this 2-bit lane: default to lowest/safest state `0b00`.
            0b00
        };
        out |= voted << shift;
        shift += 2;
    }
    out
}

#[inline]
pub const fn majority_byte(a: u8, b: u8, c: u8) -> (u8, bool, bool) {
    let voted = tmr_vote_quats_in_byte(a, b, c);
    let any_diff = (a != b) || (b != c);
    let all_diff = (a != b) && (b != c) && (a != c);
    (voted, any_diff, all_diff)
}

pub fn scrub_tmr_bufs(
    replica_a: &mut [u8],
    replica_b: &mut [u8],
    replica_c: &mut [u8],
) -> Result<ScrubReport, QuatError> {
    if replica_a.len() != replica_b.len() || replica_b.len() != replica_c.len() {
        return Err(QuatError::LengthMismatch);
    }

    let mut report = ScrubReport {
        bytes_checked: replica_a.len(),
        corrected_bytes: 0,
        uncorrectable_mismatches: 0,
    };

    for i in 0..replica_a.len() {
        let (voted, any_diff, all_diff) = majority_byte(replica_a[i], replica_b[i], replica_c[i]);
        if any_diff {
            if all_diff {
                report.uncorrectable_mismatches += 1;
            } else {
                report.corrected_bytes += 1;
            }
            replica_a[i] = voted;
            replica_b[i] = voted;
            replica_c[i] = voted;
        }
    }

    Ok(report)
}

#[inline]
pub const fn tmr_vote_quat(a: Quat, b: Quat, c: Quat, fallback: Quat) -> Quat {
    let ab = a.bits() == b.bits();
    let ac = a.bits() == c.bits();
    let bc = b.bits() == c.bits();

    if ab || ac {
        a
    } else if bc {
        b
    } else {
        fallback
    }
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum VoteStatus {
    Clean,
    Corrected,
    UnanimousConflict,
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct QuatVoteOutcome {
    pub value: Quat,
    pub status: VoteStatus,
}

#[inline]
#[must_use]
pub const fn tmr_vote_quat_detailed(a: Quat, b: Quat, c: Quat, fallback: Quat) -> QuatVoteOutcome {
    let ab = a.bits() == b.bits();
    let ac = a.bits() == c.bits();
    let bc = b.bits() == c.bits();

    if ab && ac {
        QuatVoteOutcome {
            value: a,
            status: VoteStatus::Clean,
        }
    } else if ab || ac {
        QuatVoteOutcome {
            value: a,
            status: VoteStatus::Corrected,
        }
    } else if bc {
        QuatVoteOutcome {
            value: b,
            status: VoteStatus::Corrected,
        }
    } else {
        QuatVoteOutcome {
            value: fallback,
            status: VoteStatus::UnanimousConflict,
        }
    }
}

pub fn scrub_tmr_bufs_step(
    replica_a: &mut [u8],
    replica_b: &mut [u8],
    replica_c: &mut [u8],
    start_idx: usize,
    max_bytes: usize,
) -> Result<(ScrubReport, usize), QuatError> {
    if replica_a.len() != replica_b.len() || replica_b.len() != replica_c.len() {
        return Err(QuatError::LengthMismatch);
    }
    if start_idx > replica_a.len() {
        return Err(QuatError::IndexOutOfBounds);
    }

    let end_idx = start_idx.saturating_add(max_bytes).min(replica_a.len());
    let mut report = ScrubReport {
        bytes_checked: end_idx - start_idx,
        corrected_bytes: 0,
        uncorrectable_mismatches: 0,
    };

    for i in start_idx..end_idx {
        let (voted, any_diff, all_diff) = majority_byte(replica_a[i], replica_b[i], replica_c[i]);
        if any_diff {
            if all_diff {
                report.uncorrectable_mismatches += 1;
            } else {
                report.corrected_bytes += 1;
            }
            replica_a[i] = voted;
            replica_b[i] = voted;
            replica_c[i] = voted;
        }
    }

    Ok((report, end_idx))
}

pub fn append_crc16_ccitt(payload: &[u8], out_frame: &mut [u8]) -> Result<usize, QuatError> {
    let needed = payload.len().checked_add(2).ok_or(QuatError::NumericOverflow)?;
    if out_frame.len() < needed {
        return Err(QuatError::BufferTooSmall);
    }

    out_frame[..payload.len()].copy_from_slice(payload);
    let crc = crc16_ccitt(payload);
    let crc_bytes = crc.to_be_bytes();
    out_frame[payload.len()] = crc_bytes[0];
    out_frame[payload.len() + 1] = crc_bytes[1];
    Ok(needed)
}

#[must_use]
pub fn verify_crc16_ccitt(frame: &[u8]) -> bool {
    if frame.len() < 3 {
        return false;
    }
    let split = frame.len() - 2;
    let payload = &frame[..split];
    let expected = u16::from_be_bytes([frame[split], frame[split + 1]]);
    crc16_ccitt(payload) == expected
}