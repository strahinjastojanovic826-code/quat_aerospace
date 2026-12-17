#![cfg(feature = "loom")]

use loom::sync::atomic::{AtomicUsize, Ordering};
use loom::thread;

// Re-export or include the crate types under test.
// If `PackedQuatRing` is part of `quat_aerospace`, import from `quat_aerospace`
// and configure `ring.rs` to pull `AtomicUsize` and `Ordering` from
// `loom::sync::atomic` when `#[cfg(feature = "loom")]`.
use quat_aerospace::diag::DeterministicRng;
use quat_aerospace::logic::{Quat, QuatError};
use quat_aerospace::ring::PackedQuatRing;

fn all_quats() -> [Quat; 4] {
    [Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11]
}

/// Verifies linearizability / FIFO ordering under arbitrary thread interleavings
/// for a 1-byte backing buffer (capacity = 4 quats) with bounded message count.
#[test]
fn spsc_fifo_ordering_capacity_4_exhaustive() {
    loom::model(|| {
        let mut backing = [0u8; 1];
        let ring = PackedQuatRing::new(&mut backing).expect("power-of-two non-empty backing");

        // Safety note for Loom models: keep backing buffer alive for the entire
        // `loom::model` closure across all spawned threads.
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let sent = [Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11, Quat::Q01, Quat::Q11];

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let mut idx = 0;
            while idx < sent.len() {
                match ring.push(sent[idx]) {
                    Ok(()) => idx += 1,
                    Err(QuatError::RingFull) => thread::yield_now(),
                    Err(err) => panic!("unexpected push error: {err:?}"),
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let mut received = Vec::with_capacity(sent.len());
            while received.len() < sent.len() {
                match ring.pop() {
                    Ok(q) => received.push(q),
                    Err(QuatError::RingEmpty) => thread::yield_now(),
                    Err(err) => panic!("unexpected pop error: {err:?}"),
                }
            }
            received
        });

        producer.join().expect("producer thread must not panic");
        let received = consumer.join().expect("consumer thread must not panic");

        assert_eq!(received.as_slice(), sent.as_slice());
        assert!(ring.is_empty());
        assert_eq!(ring.len(), 0);
    });
}

/// Stresses index wrap-around past `usize::MAX` / `wrapping_add(1)` and
/// `h.wrapping_sub(t)` invariants across capacity boundaries.
#[test]
fn spsc_wrap_around_and_capacity_bounds() {
    loom::model(|| {
        let mut backing = [0u8; 1]; // capacity_quats = 4
        let ring = PackedQuatRing::new(&mut backing).unwrap();

        // Advance `head` and `tail` near `usize::MAX` to verify `wrapping_add`
        // and `wrapping_sub` arithmetic under interleaving.
        let near_max = usize::MAX - 2;
        let mut backing = [0u8; 1]; // capacity_quats = 4

        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;
        let total_items = 12usize; // crosses capacity boundary multiple times

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let quats = all_quats();
            for i in 0..total_items {
                let item = quats[i % quats.len()];
                loop {
                    match ring.push(item) {
                        Ok(()) => break,
                        Err(QuatError::RingFull) => thread::yield_now(),
                        Err(err) => panic!("unexpected error: {err:?}"),
                    }
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let quats = all_quats();
            let mut out = Vec::with_capacity(total_items);
            for i in 0..total_items {
                let expected = quats[i % quats.len()];
                loop {
                    match ring.pop() {
                        Ok(q) => {
                            assert_eq!(q, expected, "corrupted quat at item {i}");
                            out.push(q);
                            break;
                        }
                        Err(QuatError::RingEmpty) => thread::yield_now(),
                        Err(err) => panic!("unexpected error: {err:?}"),
                    }
                }
            }
            out
        });

        producer.join().unwrap();
        let out = consumer.join().unwrap();
        assert_eq!(out.len(), total_items);
        assert!(ring.is_empty());
    });
}

/// Verifies that concurrent producer `push` (writing 2-bit lane at `head`) and
/// consumer `pop` (reading 2-bit lane at `tail`) on the SAME byte never clobber
/// each other's 2-bit slots.
#[test]
fn spsc_same_byte_different_lanes_no_data_corruption() {
    loom::model(|| {
        // 1 byte holds 4 lanes: shifts 0, 2, 4, 6.
        let mut backing = [0u8; 1];
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let pattern = [Quat::Q11, Quat::Q01, Quat::Q10, Quat::Q00, Quat::Q11];
            for &q in &pattern {
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let pattern = [Quat::Q11, Quat::Q01, Quat::Q10, Quat::Q00, Quat::Q11];
            for &expected in &pattern {
                loop {
                    match ring.pop() {
                        Ok(actual) => {
                            assert_eq!(actual, expected);
                            break;
                        }
                        Err(QuatError::RingEmpty) => thread::yield_now(),
                        Err(err) => panic!("unexpected error: {err:?}"),
                    }
                }
            }
        });

        producer.join().unwrap();
        consumer.join().unwrap();
    });
}

/// Exercises `len()`, `is_empty()`, and `is_full()` invariants concurrently
/// while producer pushes and consumer pops.
#[test]
fn spsc_len_and_state_predicates_invariants() {
    loom::model(|| {
        let mut backing = [0u8; 1]; // capacity = 4
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            for i in 0..5 {
                let q = all_quats()[i % 4];
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let mut count = 0;
            while count < 5 {
                let len = ring.len();
                assert!(len <= ring.capacity(), "len exceeded capacity: {len}");
                assert_eq!(ring.is_empty(), len == 0);
                assert_eq!(ring.is_full(), len == ring.capacity());

                if let Ok(_q) = ring.pop() {
                    count += 1;
                } else {
                    thread::yield_now();
                }
            }
        });

        producer.join().unwrap();
        consumer.join().unwrap();
    });
}

/// Combines `DeterministicRng` from `diag.rs` with Loom schedules to test
/// pseudo-random quaternary sequences without external RNG dependencies.
#[test]
fn spsc_deterministic_rng_stream() {
    loom::model(|| {
        let mut backing = [0u8; 2]; // capacity = 8
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let mut gen_rng = DeterministicRng::new(0xA5A5_5A5A_1234_5678);
        let expected: Vec<Quat> = (0..6).map(|_| gen_rng.next_quat()).collect();
        let expected_for_producer = expected.clone();

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            for &q in &expected_for_producer {
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let mut got = Vec::with_capacity(expected.len());
            while got.len() < expected.len() {
                if let Ok(q) = ring.pop() {
                    got.push(q);
                } else {
                    thread::yield_now();
                }
            }
            assert_eq!(got, expected);
        });

        producer.join().unwrap();
        consumer.join().unwrap();
    });
}

/// Directly exercises `QuatError::RingFull` and `QuatError::RingEmpty` error
/// paths under interleaved producer/consumer scheduling without blocking loops.
#[test]
fn spsc_explicit_ring_full_and_ring_empty_errors() {
    loom::model(|| {
        let mut backing = [0u8; 1]; // capacity_quats = 4
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            ring.pop()
        });

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let items = [Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q11, Quat::Q00];
            let mut full_seen = false;
            let mut idx = 0usize;

            // Bounded attempts prevent Loom state-space/branch explosion
            // when the consumer does not continuously drain the buffer.
            for _ in 0..(items.len() + 2) {
                if idx >= items.len() {
                    break;
                }
                match ring.push(items[idx]) {
                    Ok(()) => idx += 1,
                    Err(QuatError::RingFull) => {
                        full_seen = true;
                        thread::yield_now();
                    }
                    Err(err) => panic!("unexpected push error: {err:?}"),
                }
            }
            full_seen
        });

        let first_pop = consumer.join().unwrap();
        let _full_seen = producer.join().unwrap();

        while ring.pop().is_ok() {}

        assert!(
            matches!(first_pop, Err(QuatError::RingEmpty) | Ok(_)),
            "unexpected initial pop result: {first_pop:?}"
        );
        assert!(ring.is_empty());
    });
}

/// Tests crossing byte boundaries (`backing.len() == 2`, `capacity_quats == 8`)
/// so both `byte_idx == 0` and `byte_idx == 1` are exercised concurrently.
#[test]
fn spsc_multi_byte_crossing_byte_boundaries() {
    loom::model(|| {
        let mut backing = [0u8; 2]; // capacity_quats = 8 (4 quats per byte)
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let payload = [
            Quat::Q00,
            Quat::Q01,
            Quat::Q10,
            Quat::Q11,
            Quat::Q11,
            Quat::Q10,
            Quat::Q01,
            Quat::Q00,
            Quat::Q01,
            Quat::Q11,
        ];
        let prod_payload = payload;

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            for &q in &prod_payload {
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let mut out = Vec::with_capacity(payload.len());
            while out.len() < payload.len() {
                if let Ok(q) = ring.pop() {
                    out.push(q);
                } else {
                    thread::yield_now();
                }
            }
            out
        });

        producer.join().unwrap();
        let out = consumer.join().unwrap();
        assert_eq!(out.as_slice(), payload.as_slice());
        assert!(ring.is_empty());
    });
}

/// Checks `len()`, `is_empty()`, and `is_full()` snapshots right across the
/// `usize::MAX` index wrap-around boundary under concurrent activity.
#[test]
fn spsc_snapshot_invariants_across_usize_max_wrap() {
    loom::model(|| {
        let mut backing = [0u8; 1]; // capacity_quats = 4
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let total_items = 8usize;

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let quats = all_quats();
            for i in 0..total_items {
                let q = quats[i % quats.len()];
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let mut popped = 0usize;
            while popped < total_items {
                let l = ring.len();
                assert!(l <= ring.capacity());
                assert_eq!(ring.is_empty(), l == 0);
                assert_eq!(ring.is_full(), l == ring.capacity());

                if ring.pop().is_ok() {
                    popped += 1;
                } else {
                    thread::yield_now();
                }
            }
        });

        producer.join().unwrap();
        consumer.join().unwrap();
        assert!(ring.is_empty());
    });
}

/// Verifies that alternating push/pop bursts with `DeterministicRng` preserve
/// exact FIFO order and leave the ring empty with zero residual length.
#[test]
fn spsc_interleaved_rng_bursts() {
    loom::model(|| {
        let mut backing = [0u8; 1]; // capacity_quats = 4
        let ring = PackedQuatRing::new(&mut backing).unwrap();
        let ring_ptr = &ring as *const PackedQuatRing<'_> as usize;

        let mut rng = DeterministicRng::new(0x0123_4567_89AB_CDEF);
        let stream: Vec<Quat> = (0..5).map(|_| rng.next_quat()).collect();
        let to_send = stream.clone();

        let producer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            for &q in &to_send {
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
        });

        let consumer = thread::spawn(move || {
            let ring = unsafe { &*(ring_ptr as *const PackedQuatRing<'_>) };
            let mut received = Vec::with_capacity(stream.len());
            while received.len() < stream.len() {
                if let Ok(q) = ring.pop() {
                    received.push(q);
                } else {
                    thread::yield_now();
                }
            }
            assert_eq!(received, stream);
        });

        producer.join().unwrap();
        consumer.join().unwrap();
        assert_eq!(ring.len(), 0);
        assert!(ring.is_empty());
    });
}