## `src/ring.rs` — SPSC Volatile Byte Buffer (`quat_aerospace`)

- **`PackedQuatRing::push` (`unsafe` block with `add`, `read_volatile`, and `write_volatile`):**
  - **What it does:** Computes the target `byte_idx` (`slot >> 2`), bit shift (`((slot & 0b11) as u8) * 2`), and 2-bit clearing mask, then reads the current byte from `self.backing.as_ptr().add(byte_idx) as *mut u8` via `core::ptr::read_volatile`, updates the 2-bit slot with `value.bits() << shift`, writes the byte back via `core::ptr::write_volatile`, and publishes the new `head` with `Ordering::Release`.
  - **Safety invariants:**
    - Only a single SPSC producer may advance `head` and write to `slot`, ensuring no concurrent producer races on the same byte or slot.
    - `self.backing` must be non-null/valid and large enough for `byte_idx` (`capacity_quats` must be a power of two and at least 4 so `slot & (capacity_quats - 1)` is always in bounds).
    - Because the consumer may concurrently read the same byte while `head` advances, `read_volatile` and `write_volatile` are used to prevent compiler elision or tearing of the byte access; synchronization of published slots relies on `head` (`Release`/`Acquire`). Note that if a consumer reads/modifies unrelated 2-bit lanes in the same byte concurrently without a lock, read-modify-write on a shared byte requires careful SPSC lane separation (producer writes only uncommitted/producer-owned slots, consumer reads only committed slots before `head`).

- **`PackedQuatRing::pop` (`unsafe` block with `add` and `read_volatile`):**
  - **What it does:** Loads `tail` (`Relaxed`) and `head` (`Acquire`), checks that the ring is non-empty (`h.wrapping_sub(t) != 0`), computes `slot`, `byte_idx`, and `shift`, reads the byte from `self.backing.as_ptr().add(byte_idx)` via `core::ptr::read_volatile`, extracts the 2-bit field `((raw >> shift) & 0b11)`, advances `tail` with `Ordering::Release`, and decodes `Quat::from_bits_masked(raw)`.
  - **Safety invariants:**
    - Only a single SPSC consumer may advance `tail` and consume slots strictly before the `Acquire`-loaded `head`, ensuring the producer has already written and released those slots.
    - `self.backing` must remain valid and in bounds for `byte_idx` (`capacity_quats` a power of two).
    - Masking with `0b11` guarantees a 2-bit value in `0..=3` before passing `raw` to `Quat::from_bits_masked`.
    - **Other Modules (`logic`, `packed`, `precision`, `rad_hard`, `fsm`, `diag`):**
  - **No `unsafe` usage:** All remaining modules operate in safe `#![no_std]` Rust without pointer arithmetic or `unsafe` blocks.
  - **Checked & saturating arithmetic:** Numeric operations expose explicit `checked_*` and `saturating_*` paths returning `QuatError::NumericOverflow` / `QuatError::NumericUnderflow` instead of silently truncating with `as`.
  - **Buffer & scrubbing invariants:** `PackedQuatBuf` maintains and can verify (`verify_tail_zeroed`) that unused upper bits in partial tail bytes remain zeroed, while `scrub_tmr_bufs_step` bounds work per cycle.