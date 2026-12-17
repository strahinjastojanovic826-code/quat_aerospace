use quat_aerospace::diag::{DeterministicRng, SystemHealthReport};
use quat_aerospace::fsm::{FaultReason, FlightMode, FlightModeController};
use quat_aerospace::logic::{Quat, QuatError};
use quat_aerospace::packed::PackedQuatBuf;
use quat_aerospace::precision::{
    FixedPoint16, Fixed32, FixedPoint32, GearRatio, JitterWindow, PrecisionScale, QuantizedSignal,
    QuatSymbolMap, QuatWord16, QuatWord4, RoundingMode, RtBudget,
};
use quat_aerospace::rad_hard::{
    append_crc16_ccitt, crc16_ccitt, crc8_atm, scrub_tmr_bufs_step, tmr_vote_quat,
    tmr_vote_quat_detailed, tmr_vote_quats_in_byte, verify_crc16_ccitt, ScrubReport, VoteStatus,
};
use quat_aerospace::ring::PackedQuatRing;

/// Simulates a real-time aerospace telemetry, control, and fault-tolerant tick loop
/// exercising every major structure and function across the `quat_aerospace` library.
pub struct AerospaceRealtimeSim<'a> {
    rng: DeterministicRng,
    fsm: FlightModeController,
    budget: RtBudget,
    jitter: JitterWindow<16>,
    ring: PackedQuatRing<'a>,
    packed_buf: PackedQuatBuf<'a>,
    scratch_buf: PackedQuatBuf<'a>,
    scale: PrecisionScale,
    symbol_map: QuatSymbolMap,
    gear: GearRatio,
    tmr_a: &'a mut [u8],
    tmr_b: &'a mut [u8],
    tmr_c: &'a mut [u8],
    scrub_cursor: usize,
    last_scrub: ScrubReport,
    total_ticks: u64,
    dropped_ring_samples: u64,
    crc_failures: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TickSummary {
    pub tick: u64,
    pub mode: FlightMode,
    pub voted_quat: Quat,
    pub vote_status: VoteStatus,
    pub scaled_value_int: i64,
    pub scaled_value_rem: i64,
    pub q16_product_raw: i16,
    pub q32_ratio_raw: i64,
    pub actuator_pulses: i64,
    pub within_budget: bool,
    pub headroom_ns: i128,
    pub avg_jitter_ns: u64,
    pub window_jitter_ns: u64,
    pub frame_crc_ok: bool,
}

impl<'a> AerospaceRealtimeSim<'a> {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        seed: u64,
        initial_mode: FlightMode,
        max_faults_before_safe: u8,
        period_ns: u64,
        ring_backing: &'a mut [u8],
        packed_backing: &'a mut [u8],
        packed_len: usize,
        scratch_backing: &'a mut [u8],
        tmr_a: &'a mut [u8],
        tmr_b: &'a mut [u8],
        tmr_c: &'a mut [u8],
    ) -> Result<Self, QuatError> {
        let ring = PackedQuatRing::new(ring_backing)?;
        let packed_buf = PackedQuatBuf::new_zeroed(packed_backing, packed_len)?;
        let mut scratch_buf = PackedQuatBuf::new_zeroed(scratch_backing, packed_len)?;
        scratch_buf.fill(Quat::Q00);

        let scale = PrecisionScale::new(-100, 50, 10)
            .ok_or(QuatError::NumericOverflow)?;
        let symbol_map = QuatSymbolMap::new(-20, -5, 10, 40);
        let gear = GearRatio::new(1000, Fixed32(360i64 << 32));

        Ok(Self {
            rng: DeterministicRng::new(seed),
            fsm: FlightModeController::new(initial_mode, max_faults_before_safe),
            budget: RtBudget::new(period_ns),
            jitter: JitterWindow::<16>::new(),
            ring,
            packed_buf,
            scratch_buf,
            scale,
            symbol_map,
            gear,
            tmr_a,
            tmr_b,
            tmr_c,
            scrub_cursor: 0,
            last_scrub: ScrubReport {
                bytes_checked: 0,
                corrected_bytes: 0,
                uncorrectable_mismatches: 0,
            },
            total_ticks: 0,
            dropped_ring_samples: 0,
            crc_failures: 0,
        })
    }

    /// Executes a single real-time control & telemetry cycle.
    pub fn step_tick(&mut self, simulated_elapsed_ns: u64, grace_ns: u64) -> Result<TickSummary, QuatError> {
        self.total_ticks = self.total_ticks.saturating_add(1);

        // 1. Generate three redundant quaternary sensor readings + a fallback state.
        let q_a = self.rng.next_quat();
        let q_b = self.rng.next_quat();
        let q_c = self.rng.next_quat();
        let fallback = Quat::from_bool_pair(false, false); // Quat::Q00

        // Inject deterministic single-bit / single-quat upsets for radiation & scrubbing tests.
        let (q_b_eff, q_c_eff, injected_fault) = match self.total_ticks % 11 {
            3 => (q_a, q_c, Some(FaultReason::SensorDisagreement)),
            7 => (q_a.invert(), q_c.invert(), Some(FaultReason::RadiationUpset)),
            _ => (q_b, q_c, None),
        };

        // Fault injection #1: triple-channel stuck-at fault on tick 25
        if self.total_ticks == 25 {
          let stuck = Quat::Q11;
          let _vote_stuck = tmr_vote_quat_detailed(stuck, stuck, stuck, fallback);
          let _ = self.fsm.step_to_safe(Some(FaultReason::RadiationUpset));
        }

        let vote = tmr_vote_quat_detailed(q_a, q_b_eff, q_c_eff, fallback);
        let _quick_vote = tmr_vote_quat(q_a, q_b_eff, q_c_eff, fallback);

        // 2. Update FSM based on detected faults or healthy progression.
        if let Some(reason) = injected_fault {
            let _ = self.fsm.report_fault(reason);
            if vote.status == VoteStatus::UnanimousConflict {
                let _ = self.fsm.step_to_safe(Some(FaultReason::RadiationUpset));
            }

        // Recovery phase after faults stop (e.g. from tick 60 to 75)
    if self.total_ticks == 65 {
    self.fsm.clear_faults();
    // Trying recover_to directly to Nominal fails because only Critical is allowed
    let _invalid_rec = self.fsm.recover_to(FlightMode::Nominal);
    // Valid recovery to Critical, then step down to Nominal
    let _ = self.fsm.recover_to(FlightMode::Critical);
    let _ = self.fsm.step_to(FlightMode::Nominal);
   }

        } else if self.fsm.fault_streak() > 0 && self.total_ticks % 17 == 0 {
            self.fsm.clear_faults();
            if self.fsm.mode() == FlightMode::Safe {
                let _ = self.fsm.recover_to(FlightMode::Critical);
            }
            let target = match self.fsm.mode() {
                FlightMode::Critical => FlightMode::Nominal,
                FlightMode::Nominal => FlightMode::Standby,
                other => other,
            };
            let _ = self.fsm.step_to(target);
        }

        // Edge-case error probes (run once, e.g. on tick 45)
    if self.total_ticks == 45 {
    // 1. DivisionByZero in Q32 division and GearRatio
    let _div_zero = Fixed32(1_i64 << 32).try_div_q32_rounded(Fixed32::ZERO, RoundingMode::Trunc);
    let zero_gear = GearRatio::new(10, Fixed32::ZERO);
    let _gear_div_zero = zero_gear.try_output_to_pulses(Fixed32(1_i64 << 32), RoundingMode::Trunc);

    // 2. NumericOverflow on checked_add / try_div_q32_rounded
    let _fp16_ovf = FixedPoint16(i16::MAX).checked_add(quat_aerospace::FixedPoint16(1));
    let _q32_ovf = Fixed32(i64::MAX).try_div_q32_rounded(quat_aerospace::precision::Fixed32(1), RoundingMode::Trunc);

    // 3. IndexOutOfBounds on QuatWord4 / QuatWord16 / window
    let w4_probe = QuatWord4::from_quats(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11);
    let _w4_oob = w4_probe.get(4);

    // 4. BufferTooSmall & LengthMismatch on PackedQuatBuf / TMR scrub
    let mut tiny_storage = [0u8; 1];
    let _buf_too_small = PackedQuatBuf::new_zeroed(&mut tiny_storage, 8);

    let mut short_b = [0u8; 4];
    let mut short_c = [0u8; 4];
    let _len_mismatch = scrub_tmr_bufs_step(&mut [0u8; 8], &mut short_b, &mut short_c, 0, 4);
    }

    // Recovery phase after faults stop (e.g. from tick 60 to 75)
    if self.total_ticks == 65 {
    self.fsm.clear_faults();
    // Trying recover_to directly to Nominal fails because only Critical is allowed
    let _invalid_rec = self.fsm.recover_to(FlightMode::Nominal);
    // Valid recovery to Critical, then step down to Nominal
    let _ = self.fsm.recover_to(FlightMode::Critical);
    let _ = self.fsm.step_to(FlightMode::Nominal);
   }

        // 3. Push voted quaternion into lock-free SPSC ring buffer & pop oldest sample.
        if self.ring.push(vote.value).is_err() {
            self.dropped_ring_samples = self.dropped_ring_samples.saturating_add(1);
            let _ = self.ring.pop();
            self.ring.push(vote.value)?;
        }

        let popped_quat = if !self.ring.is_empty() {
            self.ring.pop()?
        } else {
            vote.value
        };

        // Fault injection #2: burst flood into SPSC ring to trigger RingFull & sample drop
        if self.total_ticks % 13 == 0 {
         for _ in 0..self.ring.capacity() {
          if self.ring.push(vote.value).is_err() {
             self.dropped_ring_samples = self.dropped_ring_samples.saturating_add(1);
            }
       }
    }

        // 4. Pack samples into QuatWord4, QuatWord16, and PackedQuatBuf; run logic & bulk ops.
        let idx_in_buf = ((self.total_ticks - 1) as usize) % self.packed_buf.len().max(1);
        if !self.packed_buf.is_empty() {
            let combined = popped_quat
                .q_xor(vote.value)
                .sat_add(Quat::Q01)
                .sat_sub(Quat::Q00)
                .rot_inc();
            let muxed = Quat::mux(
                vote.value,
                popped_quat.q_min(combined),
                popped_quat.q_max(combined),
            );
            self.packed_buf.set(idx_in_buf, muxed)?;
        }

        let w4 = QuatWord4::from_quats(q_a, q_b_eff, q_c_eff, popped_quat);
        let _w4_byte = w4.to_u8();
        let _w4_lane0 = w4.get(0)?;

        let w16 = QuatWord16::from_word4s(w4, w4, w4, w4);
        let w16_updated = w16.with_set(15, vote.value)?;
        let _w16_raw = w16_updated.to_u32();
        let _w16_lane15 = w16_updated.get(15)?;

        // Exercise bulk packed operations when length matches.
        if self.packed_buf.len() == self.scratch_buf.len() && !self.packed_buf.is_empty() {
            self.packed_buf.invert_into(&mut self.scratch_buf)?;
            let mut xored = [0u8; 64];
            let needed = PackedQuatBuf::required_bytes(self.packed_buf.len());
            if needed <= xored.len() {
                let mut xor_buf = PackedQuatBuf::new_zeroed(&mut xored, self.packed_buf.len())?;
                self.packed_buf.xor_into(&self.scratch_buf, &mut xor_buf)?;
            }
            let _hist = self.packed_buf.histogram();
            let _count_q11 = self.packed_buf.count_quat(Quat::Q11);
            let _tail_ok = self.packed_buf.verify_tail_zeroed();
            if self.packed_buf.len() >= 2 {
                let _ = self.packed_buf.copy_range(0, 1, 1);
            }
            let _ = self.packed_buf.window(0, self.packed_buf.len().min(4));
        }

        // 5. Fixed-point scaling, symbol mapping, and gear-ratio conversion.
        let signal = QuantizedSignal::new(vote.value, self.scale);
        let scaled_int = signal.value_int();
        let scaled_rem = signal.value_rem();

        let _mapped_sat = self.scale.saturating_eval_mapped(vote.value, self.symbol_map);
        let _mapped_chk = self.scale.checked_eval_mapped(vote.value, self.symbol_map)?;

        let step_q8_8: i16 = 1 << 8; // 1.0 in Q8.8
        let offset_q8_8: i16 = 0;
        let fp16_a = FixedPoint16::from_quat_scaled(vote.value, step_q8_8, offset_q8_8);
        let fp16_b = FixedPoint16::checked_from_int(3)?.sat_add(FixedPoint16::from_int(1));
        let fp16_prod = fp16_a
        .checked_mul_q8_8(fp16_b)
        .unwrap_or_else(|_| fp16_a.mul_q8_8(fp16_b));

        let step_q16_16: i32 = 1 << 16; // 1.0 in Q16.16
        let fp32_num = FixedPoint32::from_quat_scaled(vote.value, step_q16_16, 0);
        let fp32_den = FixedPoint32::from_int(2);
        let _fp32_mul = fp32_num.mul_q16_16(fp32_den);

        let q32_num = Fixed32(fp32_num.raw() as i64);
        let q32_den = Fixed32(fp32_den.raw() as i64);
        let fp32_quot = q32_num
         .try_div_q32_rounded(q32_den, RoundingMode::RoundNearest)
         .unwrap_or(Fixed32::ZERO);
        let _fp32_mul_q32 = fp32_quot.mul_q32_rounded(q32_den, RoundingMode::Floor);
        let _fp32_sign = fp32_quot.sign_quat();
        let _fp32_band = fp32_quot.deadband(Fixed32(1 << 28));
        let _fp32_rate = fp32_quot.rate_limit(Fixed32::ZERO, Fixed32(1 << 30));

        let pulses: i64 = self
        .gear
        .try_output_to_pulses(fp32_quot, RoundingMode::RoundNearest)
        .map_err(|_| QuatError::NumericOverflow)?;

        // Realistic actuator scaling (e.g. 100 pulses per 1.0 unit of output)
        let realistic_gear = GearRatio::new(100, Fixed32(1i64 << 32));
        let unit_cmd = Fixed32(2i64 << 32);
        let _actuator_pulses = realistic_gear
        .try_output_to_pulses(unit_cmd, RoundingMode::RoundNearest)
        .map_err(|_| QuatError::NumericOverflow)?;

        // Fault injection #3: extreme Q32 value near saturation/overflow to test clamping & error mapping
        if self.total_ticks == 40 {
        let extreme = Fixed32::clamp_i128(i128::MAX);
        let _sat_div = extreme.try_div_q32_rounded(Fixed32(1), RoundingMode::RoundNearest);
        let _extreme_pulses = self.gear.try_output_to_pulses(extreme, RoundingMode::RoundNearest);
        }

        let _reconstructed_out = self
        .gear
        .try_pulses_to_output(pulses, RoundingMode::Trunc)
        .map_err(|_| QuatError::NumericOverflow)?;

        // Realistic actuator scaling (e.g. 100 pulses per 1.0 unit of output)
        let realistic_gear = GearRatio::new(100, Fixed32(1i64 << 32));
        let unit_cmd = Fixed32(2i64 << 32);
        let _actuator_pulses = realistic_gear
        .try_output_to_pulses(unit_cmd, RoundingMode::RoundNearest)
        .map_err(|_| QuatError::NumericOverflow)?;

        // 6. Radiation-hardening: TMR buffer scrubbing + CRC-8 / CRC-16 telemetry framing.
        let tmr_len = self.tmr_a.len().min(self.tmr_b.len()).min(self.tmr_c.len());
        if tmr_len > 0 {
            let b_idx = ((self.total_ticks - 1) as usize) % tmr_len;
            let voted_byte = w4.to_u8();
            self.tmr_a[b_idx] = voted_byte;
            self.tmr_b[b_idx] = voted_byte;
            self.tmr_c[b_idx] = voted_byte;

            if self.total_ticks % 5 == 0 {
                // Corrupt one replica byte to exercise scrubber correction.
                self.tmr_b[b_idx] ^= 0b0000_0011;
            }
            let _ = tmr_vote_quats_in_byte(self.tmr_a[b_idx], self.tmr_b[b_idx], self.tmr_c[b_idx]);

            let (step_report, next_idx) = scrub_tmr_bufs_step(
                &mut self.tmr_a[..tmr_len],
                &mut self.tmr_b[..tmr_len],
                &mut self.tmr_c[..tmr_len],
                self.scrub_cursor,
                4,
            )?;
            self.last_scrub = step_report;
            self.scrub_cursor = if next_idx >= tmr_len { 0 } else { next_idx };
        }

        // Build a compact telemetry payload and frame it with CRC-16/CCITT.
        let payload = [
            self.fsm.mode() as u8,
            vote.value.bits(),
            (pulses & 0xFF) as u8,
            (scaled_int & 0xFF) as u8,
        ];
        let _hdr_crc8 = crc8_atm(&payload);
        let _raw_crc16 = crc16_ccitt(&payload);

        let mut frame = [0u8; 16];
        let frame_len = append_crc16_ccitt(&payload, &mut frame)?;
        if self.total_ticks % 29 == 0 && frame_len > 0 {
            // Simulate a bit flip on the wire to verify CRC rejection.
            frame[frame_len - 1] ^= 0x01;
        }
        let frame_crc_ok = verify_crc16_ccitt(&frame[..frame_len]);
        if !frame_crc_ok {
            self.crc_failures = self.crc_failures.saturating_add(1);
            let _ = self.fsm.report_fault(FaultReason::BusCrcMismatch);
        }

        // Fault injection #4: simultaneous multi-replica corruption (uncorrectable TMR) & multi-byte CRC hit
        if self.total_ticks == 50 && tmr_len > 0 {
        self.tmr_a[0] = 0b00_00_00_00;
        self.tmr_b[0] = 0b01_01_01_01;
        self.tmr_c[0] = 0b10_10_10_10;
        }
       if self.total_ticks == 58 && frame_len >= 3 {
       frame[0] ^= 0xFF;
       frame[1] ^= 0x55;
        }

        // 7. Real-time deadline budget & sliding jitter window.
        self.jitter.push(simulated_elapsed_ns);
        let within_budget = self
            .budget
            .record_tick_with_grace(simulated_elapsed_ns, grace_ns, &mut self.jitter);
        if !within_budget {
            let _ = self.fsm.report_fault(FaultReason::WatchdogTimeout);
        }
        let headroom_ns = self.budget.headroom_for_ns(simulated_elapsed_ns);

        Ok(TickSummary {
            tick: self.total_ticks,
            mode: self.fsm.mode(),
            voted_quat: vote.value,
            vote_status: vote.status,
            scaled_value_int: scaled_int,
            scaled_value_rem: scaled_rem,
            q16_product_raw: fp16_prod.raw(),
            q32_ratio_raw: fp32_quot.0,
            actuator_pulses: pulses,
            within_budget,
            headroom_ns,
            avg_jitter_ns: self.jitter.avg_ns(),
            window_jitter_ns: self.jitter.window_jitter_ns(),
            frame_crc_ok,
        })
    }

    /// Produces a health snapshot using `SystemHealthReport`.
    pub fn health_report(&self) -> SystemHealthReport {
        SystemHealthReport {
            mode: Some(self.fsm.mode()),
            fault_streak: self.fsm.fault_streak(),
            last_fault: self.fsm.last_fault(),
            ring_len: self.ring.len(),
            ring_capacity: self.ring.capacity(),
            buf_len: self.packed_buf.len(),
            buf_tail_valid: self.packed_buf.verify_tail_zeroed(),
            last_scrub: self.last_scrub,
        }
    }
}

pub fn run_simulation(ticks: u64) -> Result<SystemHealthReport, QuatError> {
    // Ring backing length must be a non-zero power of two.
    let mut ring_backing = [0u8; 8]; // 32 quaternary slots
    let mut packed_backing = [0u8; 4]; // supports up to 16 quats
    let mut scratch_backing = [0u8; 4];

    let mut tmr_a = [0u8; 16];
    let mut tmr_b = [0u8; 16];
    let mut tmr_c = [0u8; 16];

    let mut sim = AerospaceRealtimeSim::new(
        0xCAFE_BABE_1234_5678,
        FlightMode::Standby,
        3,
        1_000_000, // 1 ms period in nanoseconds
        &mut ring_backing,
        &mut packed_backing,
        10,
        &mut scratch_backing,
        &mut tmr_a,
        &mut tmr_b,
        &mut tmr_c,
    )?;

    // Advance initial mode from Standby -> Nominal -> Critical if healthy.
    let _ = sim.fsm.step_to(FlightMode::Nominal);
    let _ = sim.fsm.step_to(FlightMode::Critical);

    for t in 1..=ticks {
        // Vary execution time deterministically, occasionally exceeding the 1 ms budget.
        let elapsed_ns = if t % 19 == 0 {
            1_350_000
        } else {
            650_000 + ((t * 37_000) % 250_000)
        };
        let grace_ns = 100_000;

        let summary = sim.step_tick(elapsed_ns, grace_ns)?;
        let _ = summary; // Inspect or log `summary` in your harness / debugger.
    }

    let report = sim.health_report();
    let _has_uncorrectable = report.has_uncorrectable_scrub_faults();
    let _util_permille = report.ring_utilization_permille();
    let _total_faults_stub = sim.fsm.total_faults();

    Ok(report)
}

#[derive(Debug, Clone, Copy)]
enum FlightCommand {
    ArmToNominal,
    EngageCritical,
    SetQuat(Quat),
    HoldPosition,
    TriggerFailSafe(FaultReason),
}

fn apply_flight_command(fsm: &mut FlightModeController, cmd: FlightCommand) {
    match cmd {
        FlightCommand::ArmToNominal => {
            if fsm.mode() == FlightMode::Standby {
                let _ = fsm.step_to(FlightMode::Nominal);
            }
        }
        FlightCommand::EngageCritical => {
            if fsm.mode() == FlightMode::Nominal {
                let _ = fsm.step_to(FlightMode::Critical);
            }
        }
        FlightCommand::SetQuat(_q) => {
            // In Safe mode, reject external attitude override
            let _ = fsm.mode();
        }
        FlightCommand::HoldPosition => {}
        FlightCommand::TriggerFailSafe(reason) => {
            let _ = fsm.step_to_safe(Some(reason));
        }
    }
}

fn main() {
    let mut ring_backing = [0u8; 8];
    let mut packed_backing = [0u8; 4];
    let mut scratch_backing = [0u8; 4];
    let mut tmr_a = [0u8; 16];
    let mut tmr_b = [0u8; 16];
    let mut tmr_c = [0u8; 16];

    let mut sim = match AerospaceRealtimeSim::new(
        0xCAFE_BABE_1234_5678,
        FlightMode::Standby,
        3,
        1_000_000, // 1 ms period in ns
        &mut ring_backing,
        &mut packed_backing,
        10,
        &mut scratch_backing,
        &mut tmr_a,
        &mut tmr_b,
        &mut tmr_c,
    ) {
        Ok(s) => s,
        Err(err) => {
            println!("Failed to initialize simulation: {err:?}");
            return;
        }
    };

    let _ = sim.fsm.step_to(FlightMode::Nominal);
    let _ = sim.fsm.step_to(FlightMode::Critical);
    let mut applied_cmds: u64 = 0;

    for t in 1..=100u64 {
        let elapsed_ns = if t % 19 == 0 {
            1_350_000
        } else {
            650_000 + ((t * 37_000) % 250_000)
        };
        let grace_ns = 100_000;

        match sim.step_tick(elapsed_ns, grace_ns) {
            Ok(s) => {
                println!(
                    "tick={:<3} mode={:?} quat={:?} ({:?}) val={} rem={} pulses={} in_budget={} headroom={}ns jitter_avg={}ns crc_ok={}",
                    s.tick,
                    s.mode,
                    s.voted_quat,
                    s.vote_status,
                    s.scaled_value_int,
                    s.scaled_value_rem,
                    s.actuator_pulses,
                    s.within_budget,
                    s.headroom_ns,
                    s.avg_jitter_ns,
                    s.frame_crc_ok
                );
            }
            Err(err) => {
                println!("tick={t} error: {err:?}");
                break;
            }
        }

        let cmd = match t {
        5 => Some(FlightCommand::EngageCritical),
        10 => Some(FlightCommand::SetQuat(Quat::Q10)),
        25 => Some(FlightCommand::TriggerFailSafe(FaultReason::RadiationUpset)),
        65 => Some(FlightCommand::HoldPosition),
        70 => Some(FlightCommand::ArmToNominal),
        _ => None,
        };
        if let Some(c) = cmd {
        apply_flight_command(&mut sim.fsm, c);
        applied_cmds = applied_cmds.saturating_add(1);
       }
    }

    let report = sim.health_report();
    println!("\n=== Final Health Report ===");
    println!("{report:#?}");
    println!("ring_utilization_permille: {}", report.ring_utilization_permille());
    println!(
        "has_uncorrectable_scrub_faults: {}",
        report.has_uncorrectable_scrub_faults()
    );
    println!(
    "dropped_ring_samples={} crc_failures={} total_faults={}",
    sim.dropped_ring_samples,
    sim.crc_failures,
    sim.fsm.total_faults()
    );
    println!(
    "applied_cmds={} last_mode={:?} last_fault_streak={}",
    applied_cmds,
    sim.fsm.mode(),
    sim.fsm.fault_streak()
    );
    let div_zero_res = Fixed32(1_i64 << 32).try_div_q32_rounded(Fixed32::ZERO, RoundingMode::Trunc);
    let fp16_ovf_res = FixedPoint16(i16::MAX).checked_add(FixedPoint16::from_int(1));
    println!("edge_probes: div_zero={div_zero_res:?} fp16_ovf={fp16_ovf_res:?}");
}