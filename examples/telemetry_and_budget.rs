use quat_aerospace::logic::{Quat, QuatError};
use quat_aerospace::packed::PackedQuatBuf;
use quat_aerospace::precision::{FixedPoint16, PrecisionScale, QuatSymbolMap};

fn main() {
    println!("=== Example 1: Packed Quaternary Telemetry & Safe Precision ===");

    let quat_count: usize = 10;
    let raw_bytes_unpacked = quat_count * core::mem::size_of::<Quat>();
    let required_packed_bytes = PackedQuatBuf::required_bytes(quat_count);
    let saved_pct = 100.0 - ((required_packed_bytes as f64 / raw_bytes_unpacked as f64) * 100.0);

    println!(
        "Quat count: {} | Unpacked bytes: {} | Packed bytes: {} | Memory saved: {:.1}%",
        quat_count, raw_bytes_unpacked, required_packed_bytes, saved_pct
    );

    let mut backing = [0xFFu8; 8];
    let mut buf = PackedQuatBuf::new_zeroed(&mut backing, quat_count)
        .expect("backing buffer should hold 10 quats");

    let samples = [
        Quat::Q00,
        Quat::Q01,
        Quat::Q10,
        Quat::Q11,
        Quat::Q01,
        Quat::Q11,
        Quat::Q00,
        Quat::Q10,
        Quat::Q11,
        Quat::Q01,
    ];

    for (idx, &q) in samples.iter().enumerate() {
        buf.set(idx, q).expect("index within bounds");
    }

    println!("Packed backing bytes used: {:?}", buf.as_bytes());
    println!("Unused tail bits zeroed: {}", buf.verify_tail_zeroed());

    let hist = buf.histogram();
    println!(
        "Histogram [Q00(00), Q01(01), Q10(10), Q11(11)]: {:?} | Count of Q11: {}",
        hist,
        buf.count_quat(Quat::Q11)
    );

    // Decouple pure quaternary symbol from numeric meaning via QuatSymbolMap
    let symbol_map = QuatSymbolMap::new(0, 15, 30, 45);
    let scale = PrecisionScale::new(100, 25, 10).expect("denominator is non-zero");

    for idx in 0..buf.len() {
        let sym = buf.get(idx).expect("valid index");
        let scaled = scale
            .checked_eval_mapped(sym, symbol_map)
            .expect("value fits in i64");
        let whole = scaled / 10;
        let frac = (scaled % 10).abs();
        println!(
            "  Slot {:02} | Quat={:?} (bits={:02b}) | mapped={} | scaled={}.{}",
            idx,
            sym,
            sym.bits(),
            symbol_map.value_of(sym),
            whole,
            frac
        );
    }

    // Demonstrate explicit overflow/underflow handling without silent truncation
    let a = FixedPoint16::checked_from_int(12).expect("12 fits in Q8.8 i16");
    let b = FixedPoint16::checked_from_int(2).expect("2 fits in Q8.8 i16");
    let sum = a.checked_add(b).expect("14 fits in Q8.8 i16");
    let prod = a.checked_mul_q8_8(b).expect("24 fits in Q8.8 i16");
    println!(
        "FixedPoint16 Q8.8 -> a.raw={}, b.raw={}, sum.raw={}, prod(a*b).raw={}",
        a.raw(),
        b.raw(),
        sum.raw(),
        prod.raw()
    );

    let max_fp = FixedPoint16(i16::MAX);
    let one_fp = FixedPoint16(1);
    match max_fp.checked_add(one_fp) {
        Err(QuatError::NumericOverflow) => {
            println!("Overflow check passed: i16::MAX + 1 returned QuatError::NumericOverflow");
        }
        other => println!("Unexpected overflow result: {:?}", other),
    }

    let min_fp = FixedPoint16(i16::MIN);
    match min_fp.checked_sub(one_fp) {
        Err(QuatError::NumericUnderflow) => {
            println!("Underflow check passed: i16::MIN - 1 returned QuatError::NumericUnderflow");
        }
        other => println!("Unexpected underflow result: {:?}", other),
    }
}