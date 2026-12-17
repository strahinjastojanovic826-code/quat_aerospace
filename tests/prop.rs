use proptest::prelude::*;
use std::collections::VecDeque;

use quat_aerospace::fsm::{FaultReason, FlightMode, FlightModeController, TransitionError};
use quat_aerospace::logic::{Quat, QuatError};
use quat_aerospace::packed::PackedQuatBuf;
use quat_aerospace::precision::{FixedPoint16, PrecisionScale, QuatSymbolMap};
use quat_aerospace::rad_hard::{
    append_crc16_ccitt, majority_byte, scrub_tmr_bufs, scrub_tmr_bufs_step, tmr_vote_quat,
    tmr_vote_quat_detailed, verify_crc16_ccitt, VoteStatus,
};
use quat_aerospace::ring::PackedQuatRing;

fn quat_strategy() -> impl Strategy<Value = Quat> {
    (0u8..=3u8).prop_map(Quat::from_bits_masked)
}

fn fault_reason_strategy() -> impl Strategy<Value = FaultReason> {
    prop_oneof![
        Just(FaultReason::WatchdogTimeout),
        Just(FaultReason::SensorDisagreement),
        Just(FaultReason::BusCrcMismatch),
        Just(FaultReason::RadiationUpset),
    ]
}

fn flight_mode_strategy() -> impl Strategy<Value = FlightMode> {
    prop_oneof![
        Just(FlightMode::Safe),
        Just(FlightMode::Standby),
        Just(FlightMode::Nominal),
        Just(FlightMode::Critical),
    ]
}

proptest! {
    #[test]
    fn prop_quat_involution_and_bounds(a in quat_strategy(), b in quat_strategy()) {
        prop_assert_eq!(a.invert().invert(), a);
        prop_assert!(a.q_min(b).bits() <= a.q_max(b).bits());
        prop_assert!(a.sat_add(b).bits() <= 0b11);
        prop_assert!(a.sat_sub(b).bits() <= 0b11);
    }

    #[test]
    fn prop_packed_buf_model_and_tail_invariant(
        len in 1usize..=64usize,
        ops in prop::collection::vec((0usize..64usize, quat_strategy()), 0..200)
    ) {
        let needed = PackedQuatBuf::required_bytes(len);
        let mut backing = vec![0xFFu8; needed + 4];
        let mut buf = PackedQuatBuf::new_zeroed(&mut backing, len).unwrap();
        let mut model = vec![Quat::Q00; len];

        prop_assert!(buf.verify_tail_zeroed());

        for (raw_idx, q) in ops {
            let idx = raw_idx % len;
            buf.set(idx, q).unwrap();
            model[idx] = q;
            prop_assert_eq!(buf.get(idx).unwrap(), model[idx]);
            prop_assert!(buf.verify_tail_zeroed());
        }

        let hist = buf.histogram();
        prop_assert_eq!(hist[0] + hist[1] + hist[2] + hist[3], len);
        for (i, expected_q) in model.iter().enumerate() {
            prop_assert_eq!(buf.get(i).unwrap(), *expected_q);
        }
    }

    #[test]
    fn prop_ring_fifo_order_and_capacity(
        pow2_exp in 0usize..=4usize,
        steps in prop::collection::vec((any::<bool>(), quat_strategy()), 0..500)
    ) {
        let byte_len = 1usize << pow2_exp;
        let mut backing = vec![0u8; byte_len];
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let cap = ring.capacity();
        let mut expected = VecDeque::with_capacity(cap);

        for (is_push, q) in steps {
            if is_push {
                match ring.push(q) {
                    Ok(()) => {
                        prop_assert!(expected.len() < cap);
                        expected.push_back(q);
                    }
                    Err(QuatError::RingFull) => {
                        prop_assert_eq!(expected.len(), cap);
                    }
                    Err(e) => prop_assert!(false, "unexpected push error: {:?}", e),
                }
            } else {
                match ring.pop() {
                    Ok(popped) => {
                        let front = expected.pop_front().unwrap();
                        prop_assert_eq!(popped, front);
                    }
                    Err(QuatError::RingEmpty) => {
                        prop_assert!(expected.is_empty());
                    }
                    Err(e) => prop_assert!(false, "unexpected pop error: {:?}", e),
                }
            }
            prop_assert_eq!(ring.len(), expected.len());
        }
    }

    #[test]
    #[test]
        fn prop_tmr_and_crc_frame_roundtrip(
            a in quat_strategy(),
            b in quat_strategy(),
            c in quat_strategy(),
            fallback in quat_strategy(),
            payload in prop::collection::vec(any::<u8>(), 1usize..=64usize),
            corrupt_idx in any::<usize>(),
            corrupt_mask in 1u8..=255u8
        ) {
        let voted = tmr_vote_quat(a, b, c, fallback);
        let detailed = tmr_vote_quat_detailed(a, b, c, fallback);
        prop_assert_eq!(voted, detailed.value);

        if a == b && b == c {
            prop_assert_eq!(detailed.status, VoteStatus::Clean);
            prop_assert_eq!(voted, a);
        } else if a == b || a == c {
            prop_assert_eq!(detailed.status, VoteStatus::Corrected);
            prop_assert_eq!(voted, a);
        } else if b == c {
            prop_assert_eq!(detailed.status, VoteStatus::Corrected);
            prop_assert_eq!(voted, b);
        } else {
            prop_assert_eq!(detailed.status, VoteStatus::UnanimousConflict);
            prop_assert_eq!(voted, fallback);
        }

        let mut frame = vec![0u8; payload.len() + 2];
        let written = append_crc16_ccitt(&payload, &mut frame).unwrap();
        prop_assert_eq!(written, payload.len() + 2);
        prop_assert!(verify_crc16_ccitt(&frame[..written]));

        if !frame.is_empty() {
            let mut corrupted = frame.clone();
            let idx = corrupt_idx % corrupted.len();
            corrupted[idx] ^= corrupt_mask;
            if corrupted != frame {
                let _ = verify_crc16_ccitt(&corrupted);
            }
        }
    }

    #[test]
    fn prop_scrub_step_matches_full_scrub(
        len in 1usize..=64usize,
        step_size in 1usize..=32usize,
        seed_a in prop::collection::vec(any::<u8>(), 1..=64),
        seed_b in prop::collection::vec(any::<u8>(), 1..=64),
        seed_c in prop::collection::vec(any::<u8>(), 1..=64),
    ) {
        let mut full_a: Vec<u8> = (0..len).map(|i| seed_a[i % seed_a.len()]).collect();
        let mut full_b: Vec<u8> = (0..len).map(|i| seed_b[i % seed_b.len()]).collect();
        let mut full_c: Vec<u8> = (0..len).map(|i| seed_c[i % seed_c.len()]).collect();

        let mut step_a = full_a.clone();
        let mut step_b = full_b.clone();
        let mut step_c = full_c.clone();

        let full_rep = scrub_tmr_bufs(&mut full_a, &mut full_b, &mut full_c).unwrap();

        let mut cursor = 0usize;
        let mut acc_checked = 0usize;
        let mut acc_corrected = 0usize;
        let mut acc_uncorr = 0usize;
        while cursor < len {
            let (rep, next_cursor) =
                scrub_tmr_bufs_step(&mut step_a, &mut step_b, &mut step_c, cursor, step_size)
                    .unwrap();
            prop_assert!(next_cursor > cursor);
            acc_checked += rep.bytes_checked;
            acc_corrected += rep.corrected_bytes;
            acc_uncorr += rep.uncorrectable_mismatches;
            cursor = next_cursor;
        }

        prop_assert_eq!(acc_checked, full_rep.bytes_checked);
        prop_assert_eq!(acc_corrected, full_rep.corrected_bytes);
        prop_assert_eq!(acc_uncorr, full_rep.uncorrectable_mismatches);
        prop_assert_eq!(step_a, full_a.clone());
        prop_assert_eq!(step_b, full_b.clone());
        prop_assert_eq!(step_c, full_c.clone());

        let (v0, any0, all0) = majority_byte(full_a[0], full_b[0], full_c[0]);
        prop_assert_eq!(v0, full_a[0]);
        prop_assert!(!any0);
        prop_assert!(!all0);
    }

    #[test]
    fn prop_precision_checked_vs_overflow(
        sym in quat_strategy(),
        map in (any::<i64>(), any::<i64>(), any::<i64>(), any::<i64>())
            .prop_map(|(a, b, c, d)| QuatSymbolMap::new(a, b, c, d)),
        step_num in any::<i32>(),
        offset_num in any::<i32>(),
        fp_a_raw in any::<i16>(),
        fp_b_raw in any::<i16>(),
    ) {
        let scale = PrecisionScale::new(offset_num, step_num, 1).unwrap();
        let sat = scale.saturating_eval_mapped(sym, map);
        if let Ok(checked) = scale.checked_eval_mapped(sym, map) {
            prop_assert_eq!(checked, sat);
        }

        let fp_a = FixedPoint16(fp_a_raw);
        let fp_b = FixedPoint16(fp_b_raw);
        let wide_sum = (fp_a_raw as i32) + (fp_b_raw as i32);
        match fp_a.checked_add(fp_b) {
            Ok(res) => prop_assert_eq!(res.raw() as i32, wide_sum),
            Err(QuatError::NumericOverflow) => prop_assert!(wide_sum > i16::MAX as i32),
            Err(QuatError::NumericUnderflow) => prop_assert!(wide_sum < i16::MIN as i32),
            Err(e) => prop_assert!(false, "unexpected error: {:?}", e),
        }
    }

    #[test]
    fn prop_fsm_safe_and_fault_invariants(
        initial in flight_mode_strategy(),
        max_faults in 0u8..=5u8,
        events in prop::collection::vec((any::<bool>(), flight_mode_strategy(), fault_reason_strategy()), 0..100)
    ) {
        let mut fsm = FlightModeController::new(initial, max_faults);
        let effective_max = if max_faults == 0 { 1 } else { max_faults };

        for (is_fault, target, reason) in events {
            if is_fault {
                let prev_streak = fsm.fault_streak();
                let mode_after = fsm.report_fault(reason);
                prop_assert_eq!(fsm.last_fault(), Some(reason));
                let expected_streak = prev_streak.saturating_add(1);
                prop_assert_eq!(fsm.fault_streak(), expected_streak);
                if expected_streak >= effective_max {
                    prop_assert_eq!(mode_after, FlightMode::Safe);
                }
            } else if matches!(target, FlightMode::Safe) {
              let before = fsm.mode();
              let res = fsm.step_to(FlightMode::Safe);
              let diff = FlightMode::Safe.to_quat().bits().abs_diff(before.to_quat().bits());
                 if diff > 1 {
              assert!(matches!(res, Err(TransitionError::JumpTooLarge { .. })));
                      } else {
              prop_assert_eq!(res, Ok(FlightMode::Safe));
              prop_assert_eq!(fsm.mode(), FlightMode::Safe);
              }
              let _ = fsm.step_to(target);
            }
        }
    }
}