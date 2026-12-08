# `quat_aerospace`

A zero-allocation, `#![no_std]` Rust library providing **2-bit quaternary logic** (`00`, `01`, `10`, `11`) with **75% memory savings** (`4` quaternary states packed per `u8`)

Precision and physical scaling are kept **strictly decoupled** from `Quat` logic:
- **`Quat`** stays a pure 2-bit value (`Q00`, `Q01`, `Q10`, `Q11`) with logic, masking, saturation, and rotation operations.
- **`precision`** (`PrecisionScale`, `QuantizedSignal`, `QuatWord4`, `QuatWord16`, `FixedPoint16`, `FixedPoint32`) is applied only where numeric scaling, fixed-point math, or multi-quat base-4 words are needed.

## Key Features

- **100% `#![no_std]` and Zero-Heap (`no alloc`)**: Deterministic stack and static buffer usage suitable for flight loops and interrupt contexts.
- **75% Memory Reduction**: `PackedQuatBuf` stores `4` quaternaries per byte (`ceil(len / 4)` bytes).
- **Decoupled Precision**: Separate `Quat` logic from `PrecisionScale`, `FixedPoint16` (Q8.8), and `FixedPoint32` (Q16.16).
- **Multi-Quat Words**: `QuatWord4` (`u8`, 4 quats) and `QuatWord16` (`u32`, 16 quats) for compact bit-lane registers.
- **Radiation-Hardened Primitives**: Single-quat and per-lane byte TMR voting (`tmr_vote_quat`, `tmr_vote_quats_in_byte`), in-place TMR buffer scrubbing (`scrub_tmr_bufs`), `crc8_atm`, and `crc16_ccitt`.
- **Deterministic Flight Mode FSM**: `FlightModeController` with step-size transition guards and fault-streak escalation (`FaultReason`).
- **Lock-Free Packed Ring Buffer**: `PackedQuatRing` using `AtomicUsize` indices for producer/consumer decoupling without heap allocation.
- **Overflow & Underflow Protection (`checked_*` / `saturating_*`)**: Explicit `QuatError::NumericOverflow` and `QuatError::NumericUnderflow` checks in `FixedPoint16` and `PrecisionScale` without silent truncation (`as i16` / `as i32`).
  - **Explicit Symbol Mapping (`QuatSymbolMap`)**: Keeps `Quat` (`00`, `01`, `10`, `11`) as a pure discrete 2-bit symbol while mapping to numeric values only when explicitly requested.
  - **Packed Buffer Invariants & Block Ops**: Automatic/verifiable zeroing of unused tail bits (`verify_tail_zeroed`), `histogram`, `count_quat`, `copy_range`, `xor_into`, and `invert_into` in `PackedQuatBuf`.
  - **Stepped Scrubbing & CRC-16 Framing**: Incremental `scrub_tmr_bufs_step` for bounded-work cycles, `tmr_vote_quat_detailed` with `VoteStatus`, and `append_crc16_ccitt` / `verify_crc16_ccitt` frame helpers.
  - **Flight Mode Recovery & Diagnostics (`diag`)**: `recover_to`, `step_to_safe`, `RecoveryError`, `SystemHealthReport`, and deterministic `DeterministicRng` (`xorshift64*`) for reproducible `no_std` testing.

## Examples

Run the runnable examples from the repository root:

```bash
cargo run --example telemetry_and_budget
cargo run --example rad_hard_scrub_and_crc
cargo run --example flight_mode_and_spsc_ring
```

* **`telemetry_and_budget`** (`Example 1: Packed Quaternary Telemetry & Safe Precision`)
  * Packs 10 quaternary values into 3 bytes instead of 10 unpacked bytes (70.0% memory savings) with backing bytes `[228, 141, 7]` and verifies unused tail bits are zeroed (`true`).
  * Computes the histogram `[2, 3, 2, 3]` across `[Q00(00), Q01(01), Q10(10), Q11(11)]` and verifies `Q11` count is `3`.
  * Maps and scales each slot (`00`..`09`) via `QuatSymbolMap` and `PrecisionScale`, printing raw/mapped/scaled values per slot (e.g., `Slot 00 -> Quat=00 (bits=00) | mapped=0 | scaled=10.0`, `Slot 08 -> Quat=11 (bits=11) | mapped=45 | scaled=122.5`).
  * Executes `FixedPoint16` (`Q8.8`) arithmetic (`a.raw=3072`, `b.raw=512`, `sum.raw=3584`, `prod(a*b).raw=6144`) and verifies overflow (`i16::MAX + 1` -> `QuatError::NumericOverflow`) and underflow (`i16::MIN - 1` -> `QuatError::NumericUnderflow`).
* **`rad_hard_scrub_and_crc`** (`Example 2: Radiation-Hardened TMR Scrubbing & CRC-16 Framing`)
  * Evaluates `tmr_vote_quat_detailed` across three scenarios: clean (`value: 10, status: Clean`), 2-of-3 majority correction (`value: 11, status: Corrected`), and conflict fallback (`value: 11, status: UnanimousConflict`, falling back to `Q11`).
  * Computes golden CRC-8 ATM (`0x1D`), builds framed telemetry (length `18`), and verifies CRC validity prior to fault injection (`true`).
  * Injects a single-byte SEU on byte `7` across three replicas (`A=0xEB`, `B=0xFB`, `C=0xEB` -> `voted bytes=0xEB, any_diff=true, all_diff=false`).
  * Runs stepped scrubbing (`scrub_tmr_bufs_step`) over two slices: `[0..8]` (`checked=8, corrected=2, uncorrectable=0`) and `[8..16]` (`checked=8, corrected=1, uncorrectable=0`).
  * Confirms all three replicas match after scrubbing (`true`) and golden CRC-8 ATM still matches (`true`).
* **`flight_mode_and_spsc_ring`** (`Example 3: Flight Mode Controller, SPSC Ring & Diagnostics`)
  * Starts at `Standby` (`fault_streak: 0`), steps to `Nominal`, then steps unexpectedly to `Critical`.
  * Exercises fault handling and escalation: fault #1 (`mode=Nominal, streak=1`), blocked recovery while active faults exist, fault #2 (`mode=Safe, streak=2`), clearing faults (`streak=0`), rejected recovery to `Critical`, and successful recovery back to `Standby`.
  * Initializes `PackedQuatRing` with capacity `16` quats (`len=0, is_empty=true`), pushes 16 values (`#00`..`#15` reaching `len=16`), and verifies `RingFull` (`len=16`) on `#16` and `#17`.
  * Reports diagnostics via `SystemHealthReport` (`mode=Some(Standby), utilization=100%, uncorrectable_scrub=false`), prints all 16 popped quaternaries (`01 00 10 10 01 01 01 00 10 10 00 00 10 01 11 01`), and confirms `ring is_empty=true` after popping all 16 elements.

## Safety & Lock-Free Ring Buffer Usage

`quat_aerospace` uses `unsafe` in `PackedQuatRing` (`src/ring.rs`) to perform volatile reads and writes over a packed byte backing buffer (`Quat` values packed at 2 bits per element, 4 quats per byte) in a single-producer single-consumer (SPSC) ring buffer.

### Caller Responsibilities
- **Single producer / single consumer:** Only one producer may call `push` and only one consumer may call `pop` concurrently; multiple producers or multiple consumers are not supported by the SPSC invariants.
- **Backing buffer lifetime & capacity:** `self.backing` must remain valid and properly sized (`capacity_quats` packed at 2 bits per quat) for the lifetime of the ring buffer, and `capacity_quats` must be a power of two so bitmask indexing (`slot & (capacity_quats - 1)`) stays in bounds.
- **Checked arithmetic & tail invariants:** Prefer `checked_*` / `saturating_*` operations where overflow/underflow is possible, verify unused tail bits (`verify_tail_zeroed`) on partial packed buffers, and bound per-cycle scrubbing work with `scrub_tmr_bufs_step`.

For module-level `unsafe` contracts and invariants, see [SAFETY.md](SAFETY.md).

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_aerospace` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## 📊 Benchmark

| Test Name | Ops | Elapsed | ns/op | What It Verifies |
| :--- | :---: | :---: | :---: | :--- |
| `test_01_quat_bit_construction_and_masking` | 100,000 | 4.5583 ms | 45.58 | 2-bit `Quat` construction (`00`, `01`, `10`, `11`), bit masking, and round-trip bit extraction |
| `test_02_quat_logic_and_saturating_ops` | 100,000 | 6.4052 ms | 64.05 | Quaternary logical operations, involution/identities, and saturating arithmetic bounds |
| `test_03_packed_buf_75_percent_memory_savings` | 25,000 | 2.7998 ms | 111.99 | Packing 4 quaternaries per `u8` (75% memory reduction vs. unpacked byte storage) |
| `test_04_decoupled_precision_scale_and_signal` | 100,000 | 6.6635 ms | 66.64 | Keeping pure `Quat` symbols decoupled from `PrecisionScale` and quantized signal evaluation |
| `test_05_quat_word4_lanes` | 100,000 | 13.5996 ms | 136.00 | Packing and lane-level access across 4 quaternary lanes inside `QuatWord4` (`u8`) |
| `test_06_fixed_point_16_q8_8_math` | 100,000 | 4.6239 ms | 46.24 | Q8.8 `FixedPoint16` arithmetic, scaling, and boundary behavior |
| `test_07_quat_word16_and_fixed_point_32` | 50,000 | 5.5087 ms | 110.17 | Multi-quat `QuatWord16` (`u32`, 16 quats) packing and 32-bit fixed-point operations |
| `test_08_packed_buf_bulk_and_iterator` | 25,000 | 98.2728 ms | 3,930.91 | Bulk buffer operations and iterators over packed quaternaries in `PackedQuatBuf` |
| `test_09_flight_mode_fsm_and_fault_escalation` | 50,000 | 8.6081 ms | 172.16 | `FlightModeController` transitions, step guards, and fault-streak escalation (`FaultReason`) |
| `test_10_crc_and_single_quat_tmr_voting` | 50,000 | 53.5448 ms | 1,070.90 | Single-quat TMR voting (`tmr_vote_quat`), CRC-8 ATM, and CRC-16/CCITT checksums |
| `test_11_stress_lockfree_packed_quat_ring` | 200,000 | 18.6924 ms | 93.46 | High-iteration stress test of `PackedQuatRing` FIFO ordering, capacity, and volatile/atomic ops |
| `test_12_stress_radiation_seu_storm_and_tmr_scrubbing` | 10,000 | 369.25 ms | 36,925.00 | Simulated SEU fault storm across redundant buffers and full `scrub_tmr_bufs` recovery |
| `test_13_checked_math_and_symbol_map` | 100,000 | 24.9938 ms | 249.94 | `checked_*` overflow/underflow error paths and `QuatSymbolMap` discrete-to-value mapping |
| `test_14_packed_buf_tail_histogram_and_block_ops` | 50,000 | 94.9215 ms | 1,898.43 | Tail-bit zeroing (`verify_tail_zeroed`), `histogram`/`count_quat`, and packed block operations |
| `test_15_rad_hard_detailed_vote_step_scrub_and_crc_frame` | 50,000 | 176.2707 ms | 3,525.41 | Detailed vote status (`VoteStatus`), incremental `scrub_tmr_bufs_step`, and CRC-16 framing |
| `test_16_fsm_recovery_and_diag_telemetry_rng` | 100,000 | 9.2033 ms | 92.03 | Flight mode recovery (`recover_to` / `RecoveryError`), `SystemHealthReport`, and `DeterministicRng` |

# With release:

| Test Name | Ops | Elapsed | ns/op | What It Verifies |
| :--- | :---: | :---: | :---: | :--- |
| `test_01_quat_bit_construction_and_masking` | 100,000 | 34.8 µs | 0.35 | 2-bit `Quat` construction (`00`, `01`, `10`, `11`), bit masking, and round-trip bit extraction |
| `test_02_quat_logic_and_saturating_ops` | 100,000 | 234.8 µs | 2.35 | Quaternary logical operations, involution/identities, and saturating arithmetic bounds |
| `test_03_packed_buf_75_percent_memory_savings` | 25,000 | 83.9 µs | 3.36 | Packing 4 quaternaries per `u8` (75% memory reduction vs. unpacked byte storage) |
| `test_04_decoupled_precision_scale_and_signal` | 100,000 | 86.4 µs | 0.86 | Keeping pure `Quat` symbols decoupled from `PrecisionScale` and quantized signal evaluation |
| `test_05_quat_word4_lanes` | 100,000 | 4.4 µs | 0.04 | Packing and lane-level access across 4 quaternary lanes inside `QuatWord4` (`u8`) |
| `test_06_fixed_point_16_q8_8_math` | 100,000 | 76.6 µs | 0.77 | Q8.8 `FixedPoint16` arithmetic, scaling, and boundary behavior |
| `test_07_quat_word16_and_fixed_point_32` | 50,000 | 91.1 µs | 1.82 | Multi-quat `QuatWord16` (`u32`, 16 quats) packing and 32-bit fixed-point operations |
| `test_08_packed_buf_bulk_and_iterator` | 25,000 | 1.2628 ms | 50.51 | Bulk buffer operations and iterators over packed quaternaries in `PackedQuatBuf` |
| `test_09_flight_mode_fsm_and_fault_escalation` | 50,000 | 0 ns | 0.00 | `FlightModeController` transitions, step guards, and fault-streak escalation (`FaultReason`) |
| `test_10_crc_and_single_quat_tmr_voting` | 50,000 | 840 µs | 16.80 | Single-quat TMR voting (`tmr_vote_quat`), CRC-8 ATM, and CRC-16/CCITT checksums |
| `test_11_stress_lockfree_packed_quat_ring` | 200,000 | 863.6 µs | 4.32 | High-iteration stress test of `PackedQuatRing` FIFO ordering, capacity, and volatile/atomic ops |
| `test_12_stress_radiation_seu_storm_and_tmr_scrubbing` | 10,000 | 21.833 ms | 2,183.30 | Simulated SEU fault storm across redundant buffers and full `scrub_tmr_bufs` recovery |
| `test_13_checked_math_and_symbol_map` | 100,000 | 133.3 µs | 1.33 | `checked_*` overflow/underflow error paths and `QuatSymbolMap` discrete-to-value mapping |
| `test_14_packed_buf_tail_histogram_and_block_ops` | 50,000 | 2.635 ms | 52.70 | Tail-bit zeroing (`verify_tail_zeroed`), `histogram`/`count_quat`, and packed block operations |
| `test_15_rad_hard_detailed_vote_step_scrub_and_crc_frame` | 50,000 | 7.7744 ms | 155.49 | Detailed vote status (`VoteStatus`), incremental `scrub_tmr_bufs_step`, and CRC-16 framing |
| `test_16_fsm_recovery_and_diag_telemetry_rng` | 100,000 | 162.8 µs | 1.63 | Flight mode recovery (`recover_to` / `RecoveryError`), `SystemHealthReport`, and `DeterministicRng` |

## Project Structure

```text
quat_aerospace/
├── Cargo.toml
├── README.md
├── Safety.md
├── src/
│   ├── lib.rs
│   ├── logic.rs
│   ├── packed.rs
│   ├── precision.rs
│   ├── rad_hard.rs
│   ├── fsm.rs
│   ├── ring.rs
│   └── diag.rs
├── tests/
│   └── prop_tests.rs
└── examples/
    ├── telemetry_and_budget.rs
    ├── rad_hard_scrub_and_crc.rs
    └── flight_mode_and_spsc_ring.rs
```

### File Responsibilities

* `Cargo.toml` — Crate configuration for `#![no_std]` builds, test/property dependencies, and example targets.
* `README.md` — High-level overview, key features, usage examples, safety summary, and test/benchmark tables.
* `Safety.md` — Detailed safety contracts and invariants, including `PackedQuatRing` SPSC/volatile/`unsafe` guarantees, checked arithmetic, and tail-bit rules.
* `src/lib.rs` — Crate root (`#![no_std]`), public module declarations and re-exports, and unit/benchmark tests (`test_01` through `test_16`).
* `src/logic.rs` — Core 2-bit quaternary state (`Quat`: `Q00`, `Q01`, `Q10`, `Q11`), bitwise/logical operations, and `QuatError` definitions.
* `src/packed.rs` — Packed quaternary storage (`PackedQuatBuf`, 4 quats per byte), tail-bit zero verification (`verify_tail_zeroed`), histograms, counts, and block operations.
* `src/precision.rs` — Decoupled numeric scaling and fixed-point math (`PrecisionScale`, `QuatSymbolMap`, `QuatWord4`, `QuatWord16`, `FixedPoint16`, `FixedPoint32`) with `checked_*` and `saturating_*` overflow/underflow checks.
* `src/rad_hard.rs` — Radiation hardening primitives: single-quat and byte-level TMR voting (`tmr_vote_quat`, `tmr_vote_quat_detailed`), full and stepped scrubbing (`scrub_tmr_bufs`, `scrub_tmr_bufs_step`), and CRC-8 / CRC-16/CCITT checks.
* `src/fsm.rs` — Deterministic flight mode state machine (`FlightModeController`, `FlightMode`, `FaultReason`), transition guards, fault escalation, and recovery (`recover_to`, `RecoveryError`).
* `src/ring.rs` — Lock-free single-producer single-consumer (SPSC) ring buffer (`PackedQuatRing`) over packed bytes using atomic indices and volatile per-lane access.
* `src/diag.rs` — Diagnostics and deterministic testing utilities (`SystemHealthReport`, `DeterministicRng`).
* `tests/prop_tests.rs` — Property-based (`proptest`) suites verifying packing, math, scrubbing, FSM, and ring buffer invariants.
* `examples/telemetry_and_budget.rs` — Practical example covering memory savings, `PackedQuatBuf`, `QuatSymbolMap`, and `checked_*` numeric checks.
* `examples/rad_hard_scrub_and_crc.rs` — Practical example demonstrating TMR voting, SEU fault injection, stepped scrubbing, and CRC-16/CCITT verification.
* `examples/flight_mode_and_spsc_ring.rs` — Practical example showing flight mode transitions/recovery, `PackedQuatRing` usage, and `SystemHealthReport` output.

## Importing and Usage

### Add to `Cargo.toml`

Depending on how you organize your workspace or local crate:

```toml
[dependencies]
quat_aerospace = "0.2.0"
```

### Basic Usage: Packed Storage, TMR Voting, and Decoupled Precision

```rust
use quat_aerospace::{
    crc16_ccitt, scrub_tmr_bufs, tmr_vote_quat, FixedPoint16, FlightMode, FlightModeController,
    PackedQuatBuf, Quat, QuatSymbolMap,
};

pub fn flight_control_tick() {
    // 16 quaternary states fit in 4 bytes (75% less than [u8; 16])
    let mut backing = [0u8; 4];
    let mut states = PackedQuatBuf::new_zeroed(&mut backing, 16).unwrap();
    states.set(0, Quat::Q01).unwrap();
    states.set(1, Quat::Q10).unwrap();
    states.set(2, Quat::Q11).unwrap();
    assert!(states.verify_tail_zeroed());

    // Triple Modular Redundancy (TMR) vote on a single quaternary state
    let voted = tmr_vote_quat(Quat::Q10, Quat::Q10, Quat::Q00, Quat::Q00);

    // Map symbol to numeric step and apply checked fixed-point math
    let map = QuatSymbolMap::new(0, 1, 2, 3);
    let step_val = map.value_of(voted) as i16;
    let scale_q8_8 = FixedPoint16::checked_from_int(step_val).unwrap();
    let gain_q8_8 = FixedPoint16::checked_from_int(2).unwrap();
    let _command = scale_q8_8.checked_mul_q8_8(gain_q8_8).unwrap();

    // Scrub three redundant packed buffers and compute frame CRC-16
    let mut a = *states.as_bytes();
    let mut b = a;
    let mut c = a;
    let _scrub = scrub_tmr_bufs(&mut a, &mut b, &mut c).unwrap();
    let _crc = crc16_ccitt(&a);

    // Deterministic flight mode management
    let mut fsm = FlightModeController::new(FlightMode::Standby, 3);
    let _ = fsm.step_to(FlightMode::Nominal);
}
```

### Lock-Free Packed Ring Buffer (`PackedQuatRing`)

```rust
use quat_aerospace::{PackedQuatRing, Quat};

pub fn telemetry_ring_example() {
    // 8 bytes backing => 32 packed quaternary slots (power-of-two byte length)
    let mut mem = [0u8; 8];
    let ring = PackedQuatRing::new(&mut mem).unwrap();

    ring.push(Quat::Q01).unwrap();
    ring.push(Quat::Q11).unwrap();

    let first = ring.pop().unwrap();
    let second = ring.pop().unwrap();
    assert_eq!(first, Quat::Q01);
    assert_eq!(second, Quat::Q11);
}
```

## Running Tests and Benchmarks

The test suite in `src/lib.rs` includes 12 tests ordered from basic bit operations (`test_01`) to heavy stress tests (`test_11` ring buffer stress and `test_12` radiation SEU storm + TMR scrubbing), each reporting operation count, elapsed time, and `ns_per_op` using `std::time::Instant` and `core::hint::black_box` (no `criterion` dependency required).

Run all tests with benchmark output printed to stdout:

```bash
cargo test -- --nocapture
```

```bash
cargo test 
```

```bash
cargo test --release -- --nocapture
```