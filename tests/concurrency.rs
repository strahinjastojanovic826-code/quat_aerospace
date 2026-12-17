use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Barrier;
use std::thread;
use std::time::{Duration, Instant};

use quat_aerospace::diag::DeterministicRng;
use quat_aerospace::logic::{Quat, QuatError};
use quat_aerospace::ring::PackedQuatRing;

#[inline]
fn quat_from_u8(v: u8) -> Quat {
    Quat::from_bits_masked(v)
}

#[test]
fn spsc_preserves_strict_fifo_order_under_high_contention() {
    const BACKING_BYTES: usize = 64; // 256 quats capacity; forces frequent wrap-around
    const TOTAL_ITEMS: usize = 250_000;

    let mut backing = [0u8; BACKING_BYTES];
    let ring = PackedQuatRing::new(&mut backing).expect("power-of-two backing must succeed");
    assert_eq!(ring.capacity(), BACKING_BYTES * 4);

    let start_barrier = Barrier::new(2);
    let producer_done = AtomicBool::new(false);

    thread::scope(|scope| {
        let producer = scope.spawn(|| {
            start_barrier.wait();
            for i in 0..TOTAL_ITEMS {
                let expected = quat_from_u8((i & 0b11) as u8);
                while let Err(err) = ring.push(expected) {
                    assert_eq!(err, QuatError::RingFull);
                    thread::yield_now();
                }
            }
            producer_done.store(true, Ordering::Release);
        });

        let consumer = scope.spawn(|| {
            start_barrier.wait();
            let mut received = 0usize;

            loop {
                match ring.pop() {
                    Ok(q) => {
                        let expected = quat_from_u8((received & 0b11) as u8);
                        assert_eq!(
                            q, expected,
                            "FIFO mismatch at element {received}: got {q:?}, expected {expected:?}"
                        );
                        received += 1;
                    }
                    Err(QuatError::RingEmpty) => {
                        if producer_done.load(Ordering::Acquire) {
                            // Drain any remaining items published before `producer_done` became true.
                            match ring.pop() {
                                Ok(q) => {
                                    let expected = quat_from_u8((received & 0b11) as u8);
                                    assert_eq!(q, expected);
                                    received += 1;
                                }
                                Err(QuatError::RingEmpty) => break,
                                Err(other) => panic!("unexpected pop error while draining: {other:?}"),
                            }
                        } else {
                            thread::yield_now();
                        }
                    }
                    Err(other) => panic!("unexpected pop error: {other:?}"),
                }
            }

            received
        });

        producer.join().expect("producer thread panicked");
        let received = consumer.join().expect("consumer thread panicked");
        assert_eq!(received, TOTAL_ITEMS);
        assert!(ring.is_empty());
        assert_eq!(ring.len(), 0);
    });
}

#[test]
fn spsc_deterministic_rng_stress_with_variable_pacing() {
    const BACKING_BYTES: usize = 32; // 128 quats capacity
    const TOTAL_ITEMS: usize = 100;
    const SEED: u64 = 0x5EED_CAFE_BABE_1234;

    let mut backing = [0u8; BACKING_BYTES];
    let ring = PackedQuatRing::new(&mut backing).expect("valid power-of-two buffer");
    let barrier = Barrier::new(2);
    let done = AtomicBool::new(false);

    thread::scope(|scope| {
        let producer = scope.spawn(|| {
            let mut rng = DeterministicRng::new(SEED);
            barrier.wait();

            let mut pushed = 0usize;
            while pushed < TOTAL_ITEMS {
                let q = rng.next_quat();
                match ring.push(q) {
                    Ok(()) => pushed += 1,
                    Err(QuatError::RingFull) => thread::yield_now(),
                    Err(e) => panic!("unexpected push error: {e:?}"),
                }
            }
            done.store(true, Ordering::Release);
        });

        let consumer = scope.spawn(|| {
            let mut rng = DeterministicRng::new(SEED);
            barrier.wait();

            let mut popped = 0usize;
            while popped < TOTAL_ITEMS {
                match ring.pop() {
                    Ok(actual) => {
                        let expected = rng.next_quat();
                        assert_eq!(actual, expected, "mismatch at item {popped}");
                        popped += 1;
                    }
                    Err(QuatError::RingEmpty) => {
                        if done.load(Ordering::Acquire) && ring.is_empty() {
                            break;
                        }
                        thread::yield_now();
                    }
                    Err(e) => panic!("unexpected pop error: {e:?}"),
                }
            }
            popped
        });

        producer.join().expect("producer thread panicked");
        let popped = consumer.join().expect("consumer thread panicked");
        assert_eq!(popped, TOTAL_ITEMS);
        assert!(ring.is_empty());
    });
}

#[test]
fn spsc_capacity_boundary_full_and_empty_transitions() {
    const BACKING_BYTES: usize = 4; // 16 quaternaries
    let mut backing = [0u8; BACKING_BYTES];
    let ring = PackedQuatRing::new(&mut backing).expect("valid ring");
    let cap = ring.capacity();
    assert_eq!(cap, 16);

    assert!(ring.is_empty());
    assert!(!ring.is_full());
    assert_eq!(ring.pop(), Err(QuatError::RingEmpty));

    for i in 0..cap {
        assert_eq!(ring.len(), i);
        ring.push(quat_from_u8((i & 0b11) as u8))
            .unwrap_or_else(|e| panic!("push {i} failed: {e:?}"));
    }

    assert_eq!(ring.len(), cap);
    assert!(ring.is_full());
    assert_eq!(ring.push(Quat::Q00), Err(QuatError::RingFull));

    for i in 0..cap {
        let q = ring.pop().unwrap_or_else(|e| panic!("pop {i} failed: {e:?}"));
        assert_eq!(q, quat_from_u8((i & 0b11) as u8));
        assert_eq!(ring.len(), cap - i - 1);
    }

    assert!(ring.is_empty());
    assert_eq!(ring.pop(), Err(QuatError::RingEmpty));
}

#[test]
fn spsc_sustained_bounded_duration_no_hang_or_panic() {
    const BACKING_BYTES: usize = 32; // 128 quats
    const TEST_DURATION: Duration = Duration::from_millis(150);

    let mut backing = [0u8; BACKING_BYTES];
    let ring = PackedQuatRing::new(&mut backing).expect("valid ring");
    let stop = AtomicBool::new(false);
    let start_barrier = Barrier::new(2);

    thread::scope(|scope| {
        scope.spawn(|| {
            start_barrier.wait();
            let mut seq = 0u64;
            while !stop.load(Ordering::Relaxed) {
                let q = quat_from_u8((seq & 0b11) as u8);
                if ring.push(q).is_ok() {
                    seq = seq.wrapping_add(1);
                } else {
                    std::hint::spin_loop();
                }
            }
        });

        scope.spawn(|| {
            start_barrier.wait();
            let mut expected_seq = 0u64;
            let deadline = Instant::now() + TEST_DURATION;

            while Instant::now() < deadline {
                if let Ok(q) = ring.pop() {
                    let expected = quat_from_u8((expected_seq & 0b11) as u8);
                    assert_eq!(q, expected);
                    expected_seq = expected_seq.wrapping_add(1);
                } else {
                    std::hint::spin_loop();
                }
            }

            stop.store(true, Ordering::Release);
            // Drain remaining queued items after producer stops.
            while let Ok(q) = ring.pop() {
                let expected = quat_from_u8((expected_seq & 0b11) as u8);
                assert_eq!(q, expected);
                expected_seq = expected_seq.wrapping_add(1);
            }
        });
    });

    assert!(ring.is_empty());
}

use std::panic;

#[test]
fn spsc_minimum_one_byte_backing_four_slots_under_contention() {
    const TOTAL_ITEMS: usize = 2_000;

    let mut backing = [0u8; 1]; // 1 byte => 4 quaternaries max capacity
    let ring = PackedQuatRing::new(&mut backing).expect("1-byte power-of-two backing is valid");
    assert_eq!(ring.capacity(), 4);

    let barrier = Barrier::new(2);
    let done = AtomicBool::new(false);

    thread::scope(|scope| {
        let producer = scope.spawn(|| {
            barrier.wait();
            for i in 0..TOTAL_ITEMS {
                let q = quat_from_u8((i & 0b11) as u8);
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
            done.store(true, Ordering::Release);
        });

        let consumer = scope.spawn(|| {
            barrier.wait();
            let mut received = 0usize;

            loop {
                match ring.pop() {
                    Ok(q) => {
                        let expected = quat_from_u8((received & 0b11) as u8);
                        assert_eq!(q, expected);
                        received += 1;
                    }
                    Err(QuatError::RingEmpty) => {
                        if done.load(Ordering::Acquire) {
                            while let Ok(q) = ring.pop() {
                                let expected = quat_from_u8((received & 0b11) as u8);
                                assert_eq!(q, expected);
                                received += 1;
                            }
                            break;
                        }
                        thread::yield_now();
                    }
                    Err(e) => panic!("unexpected pop error: {e:?}"),
                }
            }

            received
        });

        producer.join().expect("producer panicked");
        let received = consumer.join().expect("consumer panicked");
        assert_eq!(received, TOTAL_ITEMS);
        assert!(ring.is_empty());
    });
}

#[test]
fn spsc_producer_panic_does_not_corrupt_published_items() {
    const BACKING_BYTES: usize = 8; // 32 quats
    const PANIC_AT: usize = 13;

    let mut backing = [0u8; BACKING_BYTES];
    let ring = PackedQuatRing::new(&mut backing).expect("valid ring");
    let barrier = Barrier::new(2);
    let producer_finished = AtomicBool::new(false);

    thread::scope(|scope| {
        let producer = scope.spawn(|| {
            barrier.wait();
            let res = panic::catch_unwind(panic::AssertUnwindSafe(|| {
                for i in 0..100usize {
                    if i == PANIC_AT {
                        panic!("simulated producer fault");
                    }
                    let q = quat_from_u8((i & 0b11) as u8);
                    while ring.push(q).is_err() {
                        thread::yield_now();
                    }
                }
            }));
            producer_finished.store(true, Ordering::Release);
            assert!(res.is_err(), "producer was expected to panic");
        });

        let consumer = scope.spawn(|| {
            barrier.wait();
            let mut consumed = 0usize;

            loop {
                match ring.pop() {
                    Ok(q) => {
                        let expected = quat_from_u8((consumed & 0b11) as u8);
                        assert_eq!(q, expected);
                        consumed += 1;
                    }
                    Err(QuatError::RingEmpty) => {
                        if producer_finished.load(Ordering::Acquire) {
                            while let Ok(q) = ring.pop() {
                                let expected = quat_from_u8((consumed & 0b11) as u8);
                                assert_eq!(q, expected);
                                consumed += 1;
                            }
                            break;
                        }
                        thread::yield_now();
                    }
                    Err(e) => panic!("unexpected pop error: {e:?}"),
                }
            }

            consumed
        });

        producer.join().expect("outer producer scope should not panic");
        let consumed = consumer.join().expect("consumer should not panic");
        assert_eq!(consumed, PANIC_AT);
        assert!(ring.is_empty());
    });
}

#[test]
fn spsc_len_is_empty_is_full_consistency_under_concurrent_access() {
    const BACKING_BYTES: usize = 32; // 128 quats
    const TOTAL_ITEMS: usize = 2_000;

    let mut backing = [0u8; BACKING_BYTES];
    let ring = PackedQuatRing::new(&mut backing).expect("valid ring");
    let cap = ring.capacity();
    let barrier = Barrier::new(2);
    let done = AtomicBool::new(false);

    thread::scope(|scope| {
        let producer = scope.spawn(|| {
            barrier.wait();
            for i in 0..TOTAL_ITEMS {
                let q = quat_from_u8((i & 0b11) as u8);
                while ring.push(q).is_err() {
                    thread::yield_now();
                }
            }
            done.store(true, Ordering::Release);
        });

        let consumer = scope.spawn(|| {
            barrier.wait();
            let mut count = 0usize;

            loop {
                let len = ring.len();
                assert!(len <= cap, "observed len {len} > capacity {cap}");
                assert_eq!(ring.is_full(), len == cap);

                match ring.pop() {
                    Ok(_) => count += 1,
                    Err(QuatError::RingEmpty) => {
                        if done.load(Ordering::Acquire) {
                            while ring.pop().is_ok() {
                                count += 1;
                            }
                            break;
                        }
                        thread::yield_now();
                    }
                    Err(e) => panic!("unexpected pop error: {e:?}"),
                }
            }

            count
        });

        producer.join().expect("producer panicked");
        let count = consumer.join().expect("consumer panicked");
        assert_eq!(count, TOTAL_ITEMS);
        assert!(ring.is_empty());
        assert_eq!(ring.len(), 0);
        assert!(!ring.is_full());
    });
}