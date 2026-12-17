use std::hint::{black_box, spin_loop};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

// Adjust these `use` paths to match your crate's module re-exports in `src/lib.rs`.
use quat_aerospace::{
    diag::{DeterministicRng, SystemHealthReport},
    fsm::{FaultReason, FlightMode, FlightModeController, RecoveryError, TransitionError},
    logic::{Quat, QuatError},
    packed::PackedQuatBuf,
    precision::{
        FixedPoint16, Fixed32, FixedPoint32, GearRatio, JitterWindow, PrecisionScale, QuatSymbolMap,
        QuatWord16, QuatWord4, QuantizedSignal, RoundingMode, RtBudget,
    },
    rad_hard::{
        append_crc16_ccitt, crc16_ccitt, crc8_atm, scrub_tmr_bufs, scrub_tmr_bufs_step,
        tmr_vote_quat, tmr_vote_quat_detailed, verify_crc16_ccitt, ScrubReport, VoteStatus,
    },
    ring::PackedQuatRing,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SimPhase {
    Nominal,
    FaultBurst,
    CpuOverload,
    RecoveryTlm,
    CriticalEscalation,
}

#[derive(Default, Debug)]
struct StressMetrics {
    ticks_run: u32,
    deadline_misses: u32,
    grace_violations: u32,
    max_exec_ns: u64,
    max_overrun_ns: u64,
    tmr_corrected_total: u64,
    tmr_uncorr_total: u64,
    quat_votes_clean: u32,
    quat_votes_corrected: u32,
    quat_votes_conflict: u32,
    crc_valid_frames: u32,
    crc_corrupt_rejected: u32,
    crc_too_small_rejected: u32,
    ring_pushes_ok: u32,
    ring_full_errors: u32,
    ring_pops_ok: u32,
    ring_empty_errors: u32,
    packed_ops_ok: u32,
    fsm_faults_reported: u32,
    fsm_recoveries_ok: u32,
    uncorrectable_health_ticks: u32,
    last_mode: Option<FlightMode>,
    last_scaled_output_raw: i64,
    last_q16_raw: i16,
    last_signal_int: i64,
    last_signal_rem: i64,
    last_crc8_header: u8,
    last_health: SystemHealthReport,
}

fn burn_cpu_for(target: Duration) {
    let start = Instant::now();
    let mut state: u64 = 0xD1B5_4A32_D192_ED03;
    while start.elapsed() < target {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        black_box(state);
    }
}

fn phase_for_tick(tick: u32, total_ticks: u32) -> SimPhase {
    if tick + 3 >= total_ticks {
        SimPhase::CriticalEscalation
    } else {
        match tick % 16 {
            0..=4 => SimPhase::Nominal,
            5..=8 => SimPhase::FaultBurst,
            9..=12 => SimPhase::CpuOverload,
            _ => SimPhase::RecoveryTlm,
        }
    }
}

fn verify_frame_crc16(frame: &[u8]) -> bool {
    if frame.len() < 3 {
        return false;
    }
    let payload_len: usize = frame.len() - 2;
    let payload: &[u8] = &frame[..payload_len];
    let mut expected_buf: [u8; 64] = [0u8; 64];
    if frame.len() > expected_buf.len() {
        return false;
    }
    match append_crc16_ccitt(payload, &mut expected_buf[..frame.len()]) {
        Ok(written_len) => written_len == frame.len() && &expected_buf[..written_len] == frame,
        Err(_) => false,
    }
}

fn exercise_remaining_library_apis(
    rng: &mut DeterministicRng,
    jitter: &mut JitterWindow<8>,
    fsm: &mut FlightModeController,
    gear: GearRatio,
) -> Result<(), QuatError> {
    // logic.rs
    let q_valid = Quat::try_from_bits(0b10)?;
    let _q_err = Quat::try_from_bits(0b100);
    let q_pair = Quat::from_bool_pair(true, false);
    let _bits = q_pair.bits();
    let _q_max = q_valid.q_max(q_pair);
    let _q_min = q_valid.q_min(q_pair);
    let _q_mux = Quat::mux(Quat::Q10, q_valid, q_pair);
    let _q_sat_add = q_valid.sat_add(q_pair);
    let _q_sat_sub = q_valid.sat_sub(q_pair);

    // precision.rs: words, fixed-point, control helpers, gear & jitter
    let w4 = QuatWord4::from_quats(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11);
    let _w4_get = w4.get(2)?;
    let _w4_u8 = w4.to_u8();
    let w16 = QuatWord16::from_word4s(w4, w4, w4, w4);
    let _w16_get = w16.get(15)?;
    let w16_set = w16.with_set(1, Quat::Q00)?;
    let _w16_u32 = w16_set.to_u32();

    let f16_a = FixedPoint16::from_int(3);
    let f16_b = FixedPoint16::from_int(2);
    let _f16_chk = FixedPoint16::checked_from_int(4);
    let sym_map = QuatSymbolMap::new(0, 1, 2, 3);
    let _f16_map_chk = FixedPoint16::checked_from_quat_mapped(Quat::Q10, sym_map, 10, 2);
    let _f16_sat_add = f16_a.sat_add(f16_b);
    let _f16_mul = f16_a.mul_q8_8(f16_b);

    let f32_a = FixedPoint32::from_int(5);
    let f32_q = Fixed32::clamp_i128((Quat::Q11.bits() as i128) * (1i128 << 32));
    let _f32_mul = Fixed32(f32_q.0.saturating_mul(f32_a.0.into()));
    let _clamped = Fixed32(123_456i128.clamp(i64::MIN as i128, i64::MAX as i128) as i64);
    let _abs_v = Fixed32(if -42i64 == i64::MIN { i64::MAX } else { (-42i64).abs() });
    let _sign_q = if -42i64 > 0 { Quat::Q01 } else if -42i64 < 0 { Quat::Q10 } else { Quat::Q00 };
    let _db = {
    let val = 10i64;
    let band = 25i64.unsigned_abs() as i64;
    if val > -band && val < band { Fixed32(0) } else { Fixed32(val) }
    };
    let _rl = {
    let cur = 100i64;
    let prev = 50i64;
    let step = 15i64.unsigned_abs() as i64;
    let diff = cur.saturating_sub(prev);
    if diff > step { Fixed32(prev.saturating_add(step)) }
    else if diff < -step { Fixed32(prev.saturating_sub(step)) }
    else { Fixed32(cur) }
    };
    let _pulses = gear.try_output_to_pulses(Fixed32(1i64 << 32), RoundingMode::RoundNearest);
    let _avg_ns = jitter.avg_ns();

    // packed.rs
    let mut raw_bytes = [0u8; 2];
    let _req = PackedQuatBuf::required_bytes(6);
    let mut pbuf = PackedQuatBuf::from_raw(&mut raw_bytes, 6)?;
    let _empty = pbuf.is_empty();
    let _bytes_len = pbuf.as_bytes().len();
    let _mut_len = pbuf.as_bytes_mut().len();
    pbuf.pack_from_slice(&[
        Quat::Q00,
        Quat::Q01,
        Quat::Q10,
        Quat::Q11,
        Quat::Q01,
        Quat::Q00,
    ])?;
    let mut unpacked = [Quat::Q00; 6];
    pbuf.unpack_into_slice(&mut unpacked)?;
    let _aligned = pbuf.word4_at_aligned(0)?;
    let _elem = pbuf.get(3)?;
    let _iter_sum = pbuf.iter().count();
    let _hist = pbuf.histogram();
    let _cnt = pbuf.count_quat(Quat::Q01);
    pbuf.copy_range(0, 2, 3)?;
    let _win = pbuf.window(1, 4)?;
    pbuf.clear_unused_tail();

    // rad_hard.rs
    let frame = [1u8, 2, 3, 4];
    let _c16 = crc16_ccitt(&frame);
    let mut out_frame = [0u8; 8];
    let n = append_crc16_ccitt(&frame, &mut out_frame)?;
    let _ok_crc = verify_crc16_ccitt(&out_frame[..n]);
    // Line ~192: per-2-bit-lane majority vote across three bytes
    let _voted_byte: u8 = {
    let ba = 0b11_10_01_00u8;
    let bb = 0b11_10_01_01u8;
    let bc = 0b11_10_01_00u8;
    let mut out = 0u8;
    let mut shift = 0u8;
    while shift < 8 {
        let qa = Quat::from_bits_masked((ba >> shift) & 0b11);
        let qb = Quat::from_bits_masked((bb >> shift) & 0b11);
        let qc = Quat::from_bits_masked((bc >> shift) & 0b11);
        let qv = tmr_vote_quat(qa, qb, qc, Quat::Q00);
        out |= (qv.bits() & 0b11) << shift;
        shift += 2;
    }
    out
    };
    let _voted_q = tmr_vote_quat(Quat::Q01, Quat::Q10, Quat::Q01, Quat::Q00);
    let mut a = [0xAAu8; 4];
    let mut b = [0xAAu8; 4];
    let mut c = [0xAAu8; 4];
    b[0] ^= 0x03;
    let _full_scrub: ScrubReport = scrub_tmr_bufs(&mut a, &mut b, &mut c)?;

    // ring.rs & fsm.rs & diag.rs
    let mut r_backing = [0u8; 2];
    let rbuf = PackedQuatRing::new(&mut r_backing)?;
    let _r_empty = rbuf.is_empty();
    let _r_full = rbuf.is_full();
    let m_from_q = FlightMode::from_quat(Quat::Q10);
    let _q_from_m = m_from_q.to_quat();
    let _tot_f = fsm.total_faults();
    let _tr_err: Result<FlightMode, TransitionError> = fsm.step_to(FlightMode::Critical);
    let _rec_err: Result<FlightMode, RecoveryError> = fsm.recover_to(FlightMode::Critical);
    let _rand_u64 = rng.next_u64();
    let _health_default = SystemHealthReport::default();
    let _ = RtBudget::new(1_000_000).record_tick(100_000);
    let _ = tmr_vote_quat_detailed(Quat::Q00, Quat::Q00, Quat::Q00, Quat::Q00).status;
    let _ = crc8_atm(&frame);
    let _ = scrub_tmr_bufs_step(&mut a, &mut b, &mut c, 0, 4)?;
    let _ = QuantizedSignal::new(
        Quat::Q00,
        PrecisionScale {
            offset_num: 0,
            step_num: 1,
            denom: 1,
        },
    );

    Ok(())
}

fn run_full_realtime_stress(
    total_ticks: u32,
    tick_period: Duration,
) -> Result<StressMetrics, QuatError> {
    let run_start = Instant::now();
    let period_ns: u64 = tick_period.as_nanos().min(u64::MAX as u128) as u64;
    let grace_ns: u64 = 200_000;

    let mut rng = DeterministicRng::new(0xA5A5_5A5A_1234_5678);
    let mut budget = RtBudget::new(period_ns);
    let mut jitter: JitterWindow<8> = JitterWindow::new();
    let mut fsm = FlightModeController::new(FlightMode::Nominal, 3);
    let mut metrics = StressMetrics::default();

    // Odd symbol count (7) to stress non-byte-aligned packing and tail zeroing.
    let mut storage_a: [u8; 4] = [0u8; 4];
    let mut storage_b: [u8; 4] = [0u8; 4];
    let mut storage_dst: [u8; 4] = [0u8; 4];
    let mut buf_a = PackedQuatBuf::new_zeroed(&mut storage_a, 7)?;
    let mut buf_b = PackedQuatBuf::new_zeroed(&mut storage_b, 7)?;
    let mut buf_dst = PackedQuatBuf::new_zeroed(&mut storage_dst, 7)?;

    // TMR replicas (12 bytes each).
    let mut rep_a: [u8; 12] = [0xA5u8; 12];
    let mut rep_b: [u8; 12] = [0xA5u8; 12];
    let mut rep_c: [u8; 12] = [0xA5u8; 12];

    // SPSC ring buffer over power-of-two backing (4 bytes => 16 quats capacity).
    let mut ring_backing: [u8; 4] = [0u8; 4];
    let ring = PackedQuatRing::new(&mut ring_backing)?;
    let ring_cap = ring.capacity();

    // Fixed-point actuator/gear & quantized signal scaling.
    let gear = GearRatio::new(100, Fixed32(1i64 << 32));
    let scale_gain = Fixed32(2i64 << 32);
    let sym_map = QuatSymbolMap::new(0, 10, 25, 100);
    let scale = PrecisionScale::new(5, 3, 4).unwrap_or(PrecisionScale {
        offset_num: 0,
        step_num: 1,
        denom: 1,
    });

    exercise_remaining_library_apis(&mut rng, &mut jitter, &mut fsm, gear)?;

    let mut next_deadline: Instant = run_start + tick_period;

    for tick in 0..total_ticks {
        let tick_start = Instant::now();
        let phase = phase_for_tick(tick, total_ticks);
        metrics.ticks_run += 1;

        // 1. Simulated CPU workload per phase (real wall-clock pacing).
        match phase {
            SimPhase::Nominal => {
                burn_cpu_for(Duration::from_micros(150));
            }
            SimPhase::FaultBurst => {
                burn_cpu_for(Duration::from_micros(350));
            }
            SimPhase::CpuOverload => {
                // Intentionally exceeds 1 ms period to force deadline misses & grace violations.
                burn_cpu_for(Duration::from_micros(1_650));
            }
            SimPhase::RecoveryTlm => {
                burn_cpu_for(Duration::from_micros(200));
            }
            SimPhase::CriticalEscalation => {
                burn_cpu_for(Duration::from_micros(1_900));
            }
        }

        // 2. Deterministic FSM updates per phase.
        match phase {
            SimPhase::Nominal => {
                fsm.clear_faults();
                let _ = fsm.step_to(FlightMode::Nominal);
                if let Ok(m) = fsm.recover_to(FlightMode::Nominal) {
                    metrics.fsm_recoveries_ok += 1;
                    metrics.last_mode = Some(m);
                }
            }
            SimPhase::FaultBurst => {
                let m = fsm.report_fault(FaultReason::SensorDisagreement);
                metrics.fsm_faults_reported += 1;
                metrics.last_mode = Some(m);
            }
            SimPhase::CpuOverload => {
                let m = fsm.report_fault(FaultReason::WatchdogTimeout);
                metrics.fsm_faults_reported += 1;
                metrics.last_mode = Some(m);
            }
            SimPhase::RecoveryTlm => {
                fsm.clear_faults();
                if let Ok(m) = fsm.recover_to(FlightMode::Nominal) {
                    metrics.fsm_recoveries_ok += 1;
                    metrics.last_mode = Some(m);
                }
            }
            SimPhase::CriticalEscalation => {
                let m = fsm.step_to_safe(Some(FaultReason::RadiationUpset));
                metrics.fsm_faults_reported += 1;
                metrics.last_mode = Some(m);
            }
        }

        // 3. Packed symbol operations & tail integrity check.
        buf_a.fill(Quat::Q01);
        buf_b.fill(Quat::Q11);
        match phase {
            SimPhase::FaultBurst => {
                let _ = buf_b.set(2, Quat::Q10);
            }
            SimPhase::CriticalEscalation => {
                let _ = buf_b.set(6, Quat::Q00);
            }
            _ => {}
        }
        buf_a.xor_into(&buf_b, &mut buf_dst)?;
        buf_a.invert_into(&mut buf_dst)?;
        if buf_dst.verify_tail_zeroed() {
            metrics.packed_ops_ok += 1;
        }

        // 4. SPSC ring push/pop exercise using DeterministicRng.
        let burst_pushes = match phase {
            SimPhase::CpuOverload => ring_cap + 2,
            SimPhase::FaultBurst => 5,
            _ => 2,
        };
        for _ in 0..burst_pushes {
            let q = rng.next_quat();
            match ring.push(q) {
                Ok(()) => metrics.ring_pushes_ok += 1,
                Err(QuatError::RingFull) => metrics.ring_full_errors += 1,
                Err(e) => return Err(e),
            }
        }
        for _ in 0..2 {
            match ring.pop() {
                Ok(_) => metrics.ring_pops_ok += 1,
                Err(QuatError::RingEmpty) => metrics.ring_empty_errors += 1,
                Err(e) => return Err(e),
            }
        }

        // 5. Fixed-point, gear conversion & quantized signal telemetry.
        let sampled_quat = rng.next_quat();
        let mapped_val = sym_map.value_of(sampled_quat);
        let q16 = FixedPoint16::from_quat_scaled(sampled_quat, mapped_val as i16, 4);
        metrics.last_q16_raw = q16.raw();

        let qsig = QuantizedSignal::new(sampled_quat, scale);
        metrics.last_signal_int = qsig.value_int();
        metrics.last_signal_rem = qsig.value_rem();

        let pulses = ((tick as i64) + 1) * 10;
        if let Ok(units) = gear.try_pulses_to_output(pulses, RoundingMode::RoundNearest) {
            let scaled = units.mul_q32_rounded(scale_gain, RoundingMode::RoundNearest);
            metrics.last_scaled_output_raw = scaled.0;
        }

        // 6. Detailed per-quat TMR voting + TMR byte scrubbing.
        let qa = rng.next_quat();
        let qb = match phase {
            SimPhase::FaultBurst => qa.invert(),
            SimPhase::CpuOverload | SimPhase::CriticalEscalation => qa.rot_inc(),
            _ => qa,
        };
        let qc = match phase {
            SimPhase::CpuOverload | SimPhase::CriticalEscalation => qa.q_xor(Quat::Q11),
            _ => qa,
        };
        let vote = tmr_vote_quat_detailed(qa, qb, qc, Quat::Q00);
        match vote.status {
            VoteStatus::Clean => metrics.quat_votes_clean += 1,
            VoteStatus::Corrected => metrics.quat_votes_corrected += 1,
            VoteStatus::UnanimousConflict => metrics.quat_votes_conflict += 1,
        }

        let rep_len: usize = rep_a.len();
        match phase {
            SimPhase::Nominal | SimPhase::RecoveryTlm => {
                rep_a.fill(0xA5);
                rep_b.fill(0xA5);
                rep_c.fill(0xA5);
            }
            SimPhase::FaultBurst => {
                rep_b[3] ^= 0x0F;
            }
            SimPhase::CpuOverload => {
                rep_a[5] = 0x11;
                rep_b[5] = 0x22;
                rep_c[5] = 0x33;
            }
            SimPhase::CriticalEscalation => {
                for i in 0..rep_len {
                    rep_a[i] = 0x55;
                    rep_b[i] = 0xAA;
                    rep_c[i] = 0x0F ^ (i as u8);
                }
            }
        }

        let (scrub_res, _): (ScrubReport, usize) =
            scrub_tmr_bufs_step(&mut rep_a, &mut rep_b, &mut rep_c, 0, rep_len)?;
        metrics.tmr_corrected_total += scrub_res.corrected_bytes as u64;
        metrics.tmr_uncorr_total += scrub_res.uncorrectable_mismatches as u64;

        // 7. CRC-8 header + CRC-16 telemetry framing.
        let payload: [u8; 4] = [
            (tick & 0xFF) as u8,
            match phase {
                SimPhase::Nominal => 1,
                SimPhase::FaultBurst => 2,
                SimPhase::CpuOverload => 3,
                SimPhase::RecoveryTlm => 4,
                SimPhase::CriticalEscalation => 5,
            },
            0xBE,
            0xEF,
        ];
        metrics.last_crc8_header = crc8_atm(&payload);

        let mut tiny_out: [u8; 3] = [0u8; 3];
        if append_crc16_ccitt(&payload, &mut tiny_out).is_err() {
            metrics.crc_too_small_rejected += 1;
        }

        let mut good_frame: [u8; 6] = [0u8; 6];
        let written_len: usize = append_crc16_ccitt(&payload, &mut good_frame)?;
        let written_slice: &[u8] = &good_frame[..written_len];
        if verify_frame_crc16(written_slice) {
            metrics.crc_valid_frames += 1;
        }

        if matches!(phase, SimPhase::FaultBurst | SimPhase::CriticalEscalation) {
            let mut bad_frame: [u8; 6] = [0u8; 6];
            bad_frame.copy_from_slice(written_slice);
            bad_frame[1] ^= 0x80;
            if !verify_frame_crc16(&bad_frame) {
                metrics.crc_corrupt_rejected += 1;
            }
        }

        // 8. Real-time budget & jitter accounting on actual wall-clock execution time.
        let actual_exec_ns: u64 = tick_start.elapsed().as_nanos().min(u64::MAX as u128) as u64;
        let in_grace: bool = budget.record_tick_with_grace(actual_exec_ns, grace_ns, &mut jitter);
        let headroom_ns: i128 = budget.headroom_for_ns(actual_exec_ns);
        let overrun_ns: u64 = actual_exec_ns.saturating_sub(period_ns);

        if actual_exec_ns > metrics.max_exec_ns {
            metrics.max_exec_ns = actual_exec_ns;
        }
        if overrun_ns > 0 {
            metrics.deadline_misses += 1;
            if overrun_ns > metrics.max_overrun_ns {
                metrics.max_overrun_ns = overrun_ns;
            }
        }
        if !in_grace {
            metrics.grace_violations += 1;
        }

        let health = SystemHealthReport {
            mode: Some(fsm.mode()),
            fault_streak: fsm.fault_streak(),
            last_fault: fsm.last_fault(),
            ring_len: ring.len(),
            ring_capacity: ring.capacity(),
            buf_len: buf_dst.len(),
            buf_tail_valid: buf_dst.verify_tail_zeroed(),
            last_scrub: scrub_res,
        };
        if health.has_uncorrectable_scrub_faults() {
            metrics.uncorrectable_health_ticks += 1;
        }
        metrics.last_health = health;

        println!(
            "tick={:02} phase={:?} mode={:?} exec={}ns overrun={}ns grace={} head={}ns jitter={}ns scrub=({}/{}) vote={:?} ring_util={}‰ tail_ok={}",
            tick,
            phase,
            fsm.mode(),
            actual_exec_ns,
            overrun_ns,
            in_grace,
            headroom_ns,
            jitter.window_jitter_ns(),
            scrub_res.corrected_bytes,
            scrub_res.uncorrectable_mismatches,
            vote.status,
            health.ring_utilization_permille(),
            buf_dst.verify_tail_zeroed()
        );

        // 9. Pace to the next real-time deadline without cascading catch-up spins.
        let now: Instant = Instant::now();
        if now < next_deadline {
            while Instant::now() < next_deadline {
                spin_loop();
            }
            next_deadline += tick_period;
        } else {
            next_deadline = now + tick_period;
        }
    }

    while ring.pop().is_ok() {
        metrics.ring_pops_ok += 1;
    }

    let elapsed_ms: u128 = run_start.elapsed().as_millis();
    println!(
    "FULL_RT_SUMMARY: elapsed={}ms ticks={} misses={} grace_viol={} max_exec={}ns max_overrun={}ns tmr_corr={} tmr_uncorr={} votes_clean={} votes_corr={} votes_conf={} crc_ok={} crc_bad={} crc_small={} ring_push_ok={} ring_full={} ring_pop_ok={} packed_ok={} fsm_faults={} fsm_rec={} uncorr_ticks={} last_q16={} last_scaled={} last_sig={}/{} last_crc8=0x{:02X}",
    elapsed_ms,
    metrics.ticks_run,
    metrics.deadline_misses,
    metrics.grace_violations,
    metrics.max_exec_ns,
    metrics.max_overrun_ns,
    metrics.tmr_corrected_total,
    metrics.tmr_uncorr_total,
    metrics.quat_votes_clean,
    metrics.quat_votes_corrected,
    metrics.quat_votes_conflict,
    metrics.crc_valid_frames,
    metrics.crc_corrupt_rejected,
    metrics.crc_too_small_rejected,
    metrics.ring_pushes_ok,
    metrics.ring_full_errors,
    metrics.ring_pops_ok,
    metrics.packed_ops_ok,
    metrics.fsm_faults_reported,
    metrics.fsm_recoveries_ok,
    metrics.uncorrectable_health_ticks,
    metrics.last_q16_raw,
    metrics.last_scaled_output_raw,
    metrics.last_signal_int,
    metrics.last_signal_rem,
    metrics.last_crc8_header,
);

    Ok(metrics)
}

fn run_concurrent_spsc_demo() -> Result<(u64, u64), QuatError> {
    const TOTAL_ITEMS: u64 = 4_096;

    let mut backing: [u8; 64] = [0u8; 64]; // 256 quats capacity
    let ring = PackedQuatRing::new(&mut backing)?;
    let ring_ref = &ring;
    let producer_done = AtomicBool::new(false);
let done_ref = &producer_done;

let (pushed, popped) = thread::scope(|s| {
    let producer = s.spawn(|| -> u64 {
        let mut rng = DeterministicRng::new(0x1234_5678_9ABC_DEF0);
        let mut sent: u64 = 0;

        while sent < TOTAL_ITEMS {
            let q = rng.next_quat();
            if ring_ref.push(q).is_ok() {
                sent += 1;
            } else {
                thread::yield_now();
            }
        }

        done_ref.store(true, Ordering::Release);
        sent
    });

    let consumer = s.spawn(|| -> u64 {
        let mut received: u64 = 0;

        loop {
            if ring_ref.pop().is_ok() {
                received += 1;
            } else if done_ref.load(Ordering::Acquire) && ring_ref.is_empty() {
                break;
            } else {
                thread::yield_now();
            }
        }

        received
    });

    let p = producer.join().unwrap_or(0);
    let c = consumer.join().unwrap_or(0);
    (p, c)
});

    Ok((pushed, popped))
}

fn main() -> Result<(), QuatError> {
    let _ = run_concurrent_spsc_demo()?;
    let _ = run_full_realtime_stress(24, Duration::from_millis(1))?;
    Ok(())
}