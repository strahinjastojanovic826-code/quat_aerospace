use quat_aerospace::diag::{DeterministicRng, SystemHealthReport};
use quat_aerospace::fsm::{FaultReason, FlightMode, FlightModeController, RecoveryError};
use quat_aerospace::logic::{Quat, QuatError};
use quat_aerospace::rad_hard::ScrubReport;
use quat_aerospace::ring::PackedQuatRing;

fn main() {
    println!("=== Example 3: Flight Mode Controller, SPSC Ring & Diagnostics ===");

    let mut fsm = FlightModeController::new(FlightMode::Standby, 2);
    println!("Initial mode: {:?} | fault_streak: {}", fsm.mode(), fsm.fault_streak());

    match fsm.step_to(FlightMode::Nominal) {
        Ok(m) => println!("Stepped to {:?}", m),
        Err(e) => println!("Transition error: {:?}", e),
    }

    // Attempt an invalid jump (Standby -> Critical skips Nominal)
    match fsm.step_to(FlightMode::Critical) {
        Ok(m) => println!("Unexpectedly stepped to {:?}", m),
        Err(e) => println!("Blocked invalid jump as expected: {:?}", e),
    }

    // Step step-by-step into Critical, then trigger faults
    let _ = fsm.step_to(FlightMode::Critical).expect("Nominal -> Critical is 1 step");
    println!("Current mode: {:?}", fsm.mode());

    let m1 = fsm.report_fault(FaultReason::SensorDisagreement);
    println!("After fault #1 -> mode={:?}, streak={}", m1, fsm.fault_streak());

    match fsm.recover_to(FlightMode::Nominal) {
        Err(RecoveryError::ActiveFaultsPresent) => {
            println!("Recovery blocked while active faults exist (expected)");
        }
        other => println!("Unexpected recovery result: {:?}", other),
    }

    let m2 = fsm.report_fault(FaultReason::WatchdogTimeout);
    println!("After fault #2 -> mode={:?}, streak={}", m2, fsm.fault_streak());

    fsm.clear_faults();
    println!("Faults cleared -> streak={}", fsm.fault_streak());

    match fsm.recover_to(FlightMode::Critical) {
        Err(RecoveryError::InvalidRecoveryTarget) => {
            println!("Recovery to Critical rejected (expected)");
        }
        other => println!("Unexpected recovery result: {:?}", other),
    }

    let recovered = fsm.recover_to(FlightMode::Standby).expect("valid recovery target");
    println!("Recovered to {:?}", recovered);

    // SPSC PackedQuatRing demo (4 backing bytes = 16 quaternary slots)
    let mut ring_backing = [0u8; 4];
    let ring = PackedQuatRing::new(&mut ring_backing).expect("4 bytes is power of two");
    let mut rng = DeterministicRng::new(0x1234_5678_9ABC_DEF0);

    println!(
        "Ring initialized -> capacity={} quats, len={}, is_empty={}",
        ring.capacity(),
        ring.len(),
        ring.is_empty()
    );

    for push_idx in 0..18 {
        let q = rng.next_quat();
        match ring.push(q) {
            Ok(()) => println!("  Push #{:02}: {:?} -> len={}", push_idx, q, ring.len()),
            Err(QuatError::RingFull) => {
                println!("  Push #{:02}: {:?} -> RingFull (len={})", push_idx, q, ring.len());
            }
            Err(e) => println!("  Push #{:02}: unexpected error {:?}", push_idx, e),
        }
    }

    let report = SystemHealthReport {
        mode: Some(fsm.mode()),
        fault_streak: fsm.fault_streak(),
        last_fault: fsm.last_fault(),
        ring_len: ring.len(),
        ring_capacity: ring.capacity(),
        buf_len: 10,
        buf_tail_valid: true,
        last_scrub: ScrubReport {
            bytes_checked: 16,
            corrected_bytes: 3,
            uncorrectable_mismatches: 0,
        },
    };

    println!(
        "Health report -> mode={:?}, utilization={}‰, uncorrectable_scrub={}",
        report.mode,
        report.ring_utilization_permille(),
        report.has_uncorrectable_scrub_faults()
    );

    let mut popped_count = 0usize;
    while let Ok(q) = ring.pop() {
        popped_count += 1;
        print!("{:?} ", q);
    }
    println!("\nPopped {} quats | ring is_empty={}", popped_count, ring.is_empty());
}