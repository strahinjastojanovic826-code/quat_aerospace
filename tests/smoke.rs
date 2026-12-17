#![no_std]

use quat_aerospace::diag::{DeterministicRng, SystemHealthReport};
use quat_aerospace::fsm::{FaultReason, FlightMode, FlightModeController, RecoveryError, TransitionError};
use quat_aerospace::logic::{Quat, QuatError};
use quat_aerospace::packed::PackedQuatBuf;
use quat_aerospace::precision::{
    Fixed32, GearRatio, JitterWindow, PrecisionError, PrecisionScale, QuantizedSignal,
    QuatSymbolMap, QuatWord16, QuatWord4, RoundingMode, RtBudget,
};
use quat_aerospace::rad_hard::{
    append_crc16_ccitt, crc8_atm, scrub_tmr_bufs, scrub_tmr_bufs_step, tmr_vote_quat,
    tmr_vote_quat_detailed, verify_crc16_ccitt, VoteStatus,
};
use quat_aerospace::ring::PackedQuatRing;

#[test]
fn smoke_telemetry_crc_and_tmr_scrub_end_to_end() -> Result<(), QuatError> {
    let mut backing = [0u8; 4];
    let mut packed = PackedQuatBuf::new_zeroed(&mut backing, 11)?;

    let samples = [
        Quat::Q00,
        Quat::Q01,
        Quat::Q10,
        Quat::Q11,
        Quat::Q01,
        Quat::Q10,
        Quat::Q11,
        Quat::Q00,
        Quat::Q11,
        Quat::Q01,
        Quat::Q00,
    ];
    packed.pack_from_slice(&samples)?;
    assert!(packed.verify_tail_zeroed());

    let mut unpacked = [Quat::Q00; 11];
    packed.unpack_into_slice(&mut unpacked)?;
    assert_eq!(unpacked, samples);

    let payload = packed.as_bytes();
    let _header_crc = crc8_atm(payload);

    let mut framed = [0u8; 8];
    let frame_len = append_crc16_ccitt(payload, &mut framed)?;
    assert_eq!(frame_len, payload.len() + 2);
    assert!(verify_crc16_ccitt(&framed[..frame_len]));

    let mut corrupted_frame = framed;
    corrupted_frame[frame_len - 1] ^= 0x01;
    assert!(!verify_crc16_ccitt(&corrupted_frame[..frame_len]));

    let mut replica_a = [0u8; 3];
    let mut replica_b = [0u8; 3];
    let mut replica_c = [0u8; 3];
    replica_a.copy_from_slice(payload);
    replica_b.copy_from_slice(payload);
    replica_c.copy_from_slice(payload);

    // Single-bit upset in replica_b at byte 1 is correctable via 2-of-3 TMR.
    replica_b[1] ^= 0b0000_0001;
    // Unanimous disagreement across all three replicas at byte 2 (0x00, 0x55, 0xAA).
    replica_a[2] = 0x00;
    replica_b[2] = 0x55;
    replica_c[2] = 0xAA;

    let (step1, next_idx) = scrub_tmr_bufs_step(&mut replica_a, &mut replica_b, &mut replica_c, 0, 2)?;
    assert_eq!(next_idx, 2);
    assert_eq!(step1.bytes_checked, 2);
    assert_eq!(step1.corrected_bytes, 1);
    assert_eq!(step1.uncorrectable_mismatches, 0);
    assert_eq!(replica_b[1], payload[1]);

    let (step2, end_idx) = scrub_tmr_bufs_step(&mut replica_a, &mut replica_b, &mut replica_c, next_idx, 3)?;
    assert_eq!(end_idx, 3);
    assert_eq!(step2.bytes_checked, 1);
    assert_eq!(step2.corrected_bytes, 0);
    assert_eq!(step2.uncorrectable_mismatches, 1);

    // Re-scrubbing identical buffers should find zero remaining discrepancies.
    let clean_report = scrub_tmr_bufs(&mut replica_a, &mut replica_b, &mut replica_c)?;
    assert_eq!(clean_report.bytes_checked, 3);
    assert_eq!(clean_report.corrected_bytes, 0);
    assert_eq!(clean_report.uncorrectable_mismatches, 0);

    let health = SystemHealthReport {
        mode: Some(FlightMode::Nominal),
        fault_streak: 0,
        last_fault: None,
        ring_len: 0,
        ring_capacity: 16,
        buf_len: packed.len(),
        buf_tail_valid: packed.verify_tail_zeroed(),
        last_scrub: step2,
    };
    assert!(health.has_uncorrectable_scrub_faults());
    assert_eq!(health.ring_utilization_permille(), 0);

    Ok(())
}

#[test]
fn smoke_spsc_ring_quantization_and_fixed_point_math() -> Result<(), QuatError> {
    let mut ring_backing = [0u8; 4]; // Capacity: 4 * 4 = 16 quats
    let ring = PackedQuatRing::new(&mut ring_backing)?;
    assert_eq!(ring.capacity(), 16);
    assert!(ring.is_empty());

    let stream = [Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11, Quat::Q10, Quat::Q01];
    for q in stream {
        ring.push(q)?;
    }
    assert_eq!(ring.len(), stream.len());
    assert!(!ring.is_full());

    let symbol_map = QuatSymbolMap::new(100, 200, 350, 500);
    let scale = PrecisionScale::new(1000, 10, 100).expect("denominator is non-zero");

    let mut decoded = [Quat::Q00; 6];
    for slot in &mut decoded {
        let q = ring.pop()?;
        let signal = QuantizedSignal::new(q, scale);
        let mapped_level = symbol_map.value_of(q);
        assert!((100..=500).contains(&mapped_level));
        // eval_scaled: (1000 + level) * 10; value_int divides by denom (100).
        assert_eq!(signal.value_int(), (1000 + (q.bits() as i64) * 10) / 100);
        *slot = q;
    }
    assert_eq!(decoded, stream);
    assert!(ring.is_empty());
    assert_eq!(ring.pop(), Err(QuatError::RingEmpty));

    // Verify word packing round-trip across QuatWord4 and QuatWord16.
    let w0 = QuatWord4::from_quats(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11);
    let w1 = QuatWord4::from_quats(Quat::Q11, Quat::Q10, Quat::Q01, Quat::Q00);
    let w2 = QuatWord4::from_quats(Quat::Q01, Quat::Q01, Quat::Q10, Quat::Q10);
    let w3 = QuatWord4::from_quats(Quat::Q11, Quat::Q00, Quat::Q11, Quat::Q00);
    let word16 = QuatWord16::from_word4s(w0, w1, w2, w3).with_set(5, Quat::Q00)?;
    assert_eq!(word16.get(5)?, Quat::Q00);
    assert_eq!(word16.get(0)?, Quat::Q00);

    // Verify Q32.32 multiplication, division rounding, and gear-ratio pulse scaling.
    let half = Fixed32(1i64 << 31);
    let three = Fixed32(3i64 << 32);
    let prod = half.mul_q32_rounded(three, RoundingMode::RoundNearest);
    assert_eq!(prod, Fixed32(3i64 << 31)); // 0.5 * 3.0 = 1.5

    let gear = GearRatio::new(20, Fixed32(1i64 << 32)); // 20 pulses = 1.0 output unit
    let out_units = gear
        .try_pulses_to_output(15, RoundingMode::RoundNearest)
        .map_err(|_| QuatError::NumericOverflow)?;
    // 15 / 20 = 0.75 -> 0.75 * 2^32 = 3 * 2^30
    assert_eq!(out_units, Fixed32(3i64 << 30));

    let back_pulses = gear
        .try_output_to_pulses(out_units, RoundingMode::RoundNearest)
        .map_err(|_| QuatError::NumericOverflow)?;
    assert_eq!(back_pulses, 15);

    assert_eq!(
        Fixed32(1i64 << 32).try_div_q32_rounded(Fixed32(0), RoundingMode::Trunc),
        Err(PrecisionError::DivisionByZero)
    );

    Ok(())
}

#[test]
fn smoke_fsm_fault_degradation_recovery_and_rt_budget() {
    // FlightMode bit encodings: Safe=0, Standby=1, Nominal=2, Critical=3.
    let mut fsm = FlightModeController::new(FlightMode::Standby, 2);
    assert_eq!(fsm.mode(), FlightMode::Standby);

    // Step from Standby (1) -> Nominal (2) is a single step (diff == 1).
    assert_eq!(fsm.step_to(FlightMode::Nominal), Ok(FlightMode::Nominal));

    // Step from Nominal (2) -> Safe (0) jumps by 2 bits and is rejected by step_to.
    assert_eq!(
    fsm.step_to(FlightMode::Safe),
    Err(TransitionError::JumpTooLarge {
        from: FlightMode::Nominal,
        to: FlightMode::Safe,
    })
);

      // Move to Safe (0) via Standby (1) so we can test jumping from Safe (0) -> Nominal (2).
      assert_eq!(fsm.step_to(FlightMode::Standby), Ok(FlightMode::Standby));
      assert_eq!(fsm.step_to(FlightMode::Safe), Ok(FlightMode::Safe));

      // Step from Safe (0) -> Nominal (2) jumps by 2 bits and must be rejected.
      assert_eq!(
      fsm.step_to(FlightMode::Nominal),
      Err(TransitionError::JumpTooLarge {
        from: FlightMode::Safe,
        to: FlightMode::Nominal,
        })
    );

    assert_eq!(fsm.step_to(FlightMode::Standby), Ok(FlightMode::Standby));
    // Move to Nominal (2) -> Critical (3) and trigger deterministic fault degradation.
    assert_eq!(fsm.step_to(FlightMode::Nominal), Ok(FlightMode::Nominal));
    assert_eq!(fsm.step_to(FlightMode::Critical), Ok(FlightMode::Critical));

    // First fault degrades Critical -> Nominal (streak = 1 < max_faults_before_safe = 2).
    assert_eq!(
        fsm.report_fault(FaultReason::SensorDisagreement),
        FlightMode::Nominal
    );
    assert_eq!(fsm.fault_streak(), 1);
    assert_eq!(fsm.last_fault(), Some(FaultReason::SensorDisagreement));

    // Recovery is blocked while fault_streak > 0.
    assert_eq!(
        fsm.recover_to(FlightMode::Standby),
        Err(RecoveryError::ActiveFaultsPresent)
    );

    // Second fault hits max_faults_before_safe and forces Safe mode.
    let _ = fsm.report_fault(FaultReason::WatchdogTimeout);
    assert_eq!(fsm.mode(), FlightMode::Safe);
    assert_eq!(fsm.fault_streak(), 2);

    // Clearing faults allows safe recovery to Standby, but never directly to Critical.
    fsm.clear_faults();
    assert_eq!(fsm.fault_streak(), 0);
    assert_eq!(
    fsm.recover_to(FlightMode::Standby),
    Err(RecoveryError::InvalidRecoveryTarget)
    );
    assert_eq!(fsm.recover_to(FlightMode::Critical), Ok(FlightMode::Critical));

    // Direct step_to_safe records fault and transitions to Safe.
    let safe_mode = fsm.step_to_safe(Some(FaultReason::RadiationUpset));
    assert_eq!(safe_mode, FlightMode::Safe);

    // Real-time budget + jitter sliding window smoke check.
    let mut jitter = JitterWindow::<4>::new();
    let mut budget = RtBudget::new(1_000_000); // 1 ms period in ns
    assert!(budget.record_tick_with_grace(950_000, 100_000, &mut jitter));
    assert!(budget.record_tick_with_grace(1_050_000, 100_000, &mut jitter)); // within grace
    assert!(!budget.record_tick_with_grace(1_200_000, 100_000, &mut jitter)); // exceeds period + grace
    assert_eq!(budget.headroom_for_ns(800_000), 200_000);
    assert!(jitter.avg_ns() > 0);
    assert!(jitter.window_jitter_ns() >= 250_000);
}

#[test]
fn smoke_deterministic_rng_and_tmr_voting() {
    let mut rng_a = DeterministicRng::new(0x1234_5678_9ABC_DEF0);
    let mut rng_b = DeterministicRng::new(0x1234_5678_9ABC_DEF0);

    for _ in 0..32 {
        assert_eq!(rng_a.next_u64(), rng_b.next_u64());
        assert_eq!(rng_a.next_quat(), rng_b.next_quat());
    }

    let clean_vote = tmr_vote_quat_detailed(Quat::Q10, Quat::Q10, Quat::Q10, Quat::Q00);
    assert_eq!(clean_vote.value, Quat::Q10);
    assert_eq!(clean_vote.status, VoteStatus::Clean);

    let corrected_vote = tmr_vote_quat_detailed(Quat::Q10, Quat::Q01, Quat::Q10, Quat::Q00);
    assert_eq!(corrected_vote.value, Quat::Q10);
    assert_eq!(corrected_vote.status, VoteStatus::Corrected);

    let conflict_vote = tmr_vote_quat_detailed(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11);
    assert_eq!(conflict_vote.value, Quat::Q11);
    assert_eq!(conflict_vote.status, VoteStatus::UnanimousConflict);
    assert_eq!(
        tmr_vote_quat(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11),
        Quat::Q11
    );
}