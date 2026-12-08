use quat_aerospace::logic::Quat;
use quat_aerospace::precision::QuatWord4;
use quat_aerospace::rad_hard::{
    append_crc16_ccitt, crc8_atm, majority_byte, scrub_tmr_bufs_step, tmr_vote_quat_detailed,
    verify_crc16_ccitt,
};

fn main() {
    println!("=== Example 2: Radiation-Hardened TMR Scrubbing & CRC-16 Framing ===");

    // Single quaternary voting with diagnostic status
    let v_clean = tmr_vote_quat_detailed(Quat::Q10, Quat::Q10, Quat::Q10, Quat::Q00);
    let v_corr = tmr_vote_quat_detailed(Quat::Q11, Quat::Q01, Quat::Q11, Quat::Q00);
    let v_conflict = tmr_vote_quat_detailed(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11);

    println!("Vote (clean):    {:?}", v_clean);
    println!("Vote (2-of-3):   {:?}", v_corr);
    println!("Vote (conflict): {:?} (fell back to Q11)", v_conflict);

    // Build 3 identical 16-byte TMR replicas (64 packed quaternaries per replica)
    const BUF_LEN: usize = 16;
    let mut rep_a = [0u8; BUF_LEN];
    let mut rep_b = [0u8; BUF_LEN];
    let mut rep_c = [0u8; BUF_LEN];

    for i in 0..BUF_LEN {
        let word = QuatWord4::from_quats(Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11).to_u8();
        let val = word.wrapping_add(i as u8);
        rep_a[i] = val;
        rep_b[i] = val;
        rep_c[i] = val;
    }

    let mut frame = [0u8; BUF_LEN + 2];
    let frame_len = append_crc16_ccitt(&rep_a, &mut frame).expect("frame fits payload + 2 CRC bytes");
    println!(
        "Golden CRC-8 ATM: {:#04X} | Framed telemetry len: {} | CRC valid before SEU: {}",
        crc8_atm(&rep_a),
        frame_len,
        verify_crc16_ccitt(&frame[..frame_len])
    );

    // Inject simulated Single-Event Upsets (SEUs) across different replicas and 2-bit lanes
    rep_a[1] ^= 0b0000_0001; // lane 0 in replica A
    rep_b[7] ^= 0b0001_0000; // lane 2 in replica B
    rep_c[14] ^= 0b0100_0000; // lane 3 in replica C

    let (voted_b7, any_diff_7, all_diff_7) = majority_byte(rep_a[7], rep_b[7], rep_c[7]);
    println!(
        "Byte 7 before scrub -> A={:#04X}, B={:#04X}, C={:#04X} | voted={:#04X}, any_diff={}, all_diff={}",
        rep_a[7], rep_b[7], rep_c[7], voted_b7, any_diff_7, all_diff_7
    );

    // Incremental step-by-step scrubbing (8 bytes per cycle)
    let mut cursor = 0usize;
    let mut step_num = 0usize;
    while cursor < BUF_LEN {
        let (report, next_cursor) =
            scrub_tmr_bufs_step(&mut rep_a, &mut rep_b, &mut rep_c, cursor, 8)
                .expect("valid step scrub arguments");
        step_num += 1;
        println!(
            "  Scrub step {} [{}..{}] -> checked={}, corrected={}, uncorrectable={}",
            step_num,
            cursor,
            next_cursor,
            report.bytes_checked,
            report.corrected_bytes,
            report.uncorrectable_mismatches
        );
        cursor = next_cursor;
    }

    let replicas_synced = rep_a == rep_b && rep_b == rep_c;
    println!(
        "All 3 replicas identical after scrubbing: {} | Golden CRC-8 ATM match: {}",
        replicas_synced,
        crc8_atm(&rep_a) == crc8_atm(&rep_c)
    );
}