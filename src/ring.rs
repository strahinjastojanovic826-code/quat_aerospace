use core::sync::atomic::{AtomicUsize, Ordering};

use crate::logic::{Quat, QuatError};

/// Lock-free single-producer single-consumer (SPSC) packed quaternary ring buffer.
///
/// Capacity is `4 * backing.len()` quaternary (`00`, `01`, `10`, `11`) elements
/// packed at 2 bits per element.
pub struct PackedQuatRing<'a> {
    backing: &'a mut [u8],
    capacity_quats: usize,
    head: AtomicUsize, // next write quat index (monotonically increasing)
    tail: AtomicUsize, // next read quat index (monotonically increasing)
}

impl<'a> PackedQuatRing<'a> {
    /// Creates a new ring buffer over `backing`.
    /// Requires `backing.len() >= 1` and `backing.len().is_power_of_two()` for fast wrap-around.
    pub fn new(backing: &'a mut [u8]) -> Result<Self, QuatError> {
        if backing.is_empty() || !backing.len().is_power_of_two() {
            return Err(QuatError::BufferTooSmall);
        }
        backing.fill(0);
        let capacity_quats: usize = backing.len() * 4;
        Ok(Self {
            backing,
            capacity_quats,
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        })
    }

    #[inline]
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.capacity_quats
    }

    #[inline]
    #[must_use]
    pub fn len(&self) -> usize {
        let h: usize = self.head.load(Ordering::Acquire);
        let t: usize = self.tail.load(Ordering::Acquire);
        h.wrapping_sub(t).min(self.capacity_quats)
    }

    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    #[inline]
    #[must_use]
    pub fn is_full(&self) -> bool {
        self.len() == self.capacity_quats
    }

    /// Pushes a single quaternary (`00`, `01`, `10`, `11`) from the single producer.
    pub fn push(&self, value: Quat) -> Result<(), QuatError> {
        let h: usize = self.head.load(Ordering::Relaxed);
        let t: usize = self.tail.load(Ordering::Acquire);
        if h.wrapping_sub(t) >= self.capacity_quats {
            return Err(QuatError::RingFull);
        }

        let slot: usize = h & (self.capacity_quats - 1);
        let byte_idx: usize = slot >> 2;
        let shift: u8 = ((slot & 0b11) as u8) * 2;
        let mask: u8 = !(0b11u8 << shift);

        // SAFETY:
        // 1. Single-Producer Single-Consumer (SPSC) contract: only the producer writes
        //    to the 2-bit lane at `slot` corresponding to `head` (`h`), while `h` has
        //    not yet been published via `Ordering::Release`.
        // 2. `new()` guarantees `backing.len()` is a non-zero power of two, so
        //    `capacity_quats == backing.len() * 4` and `byte_idx < self.backing.len()`.
        // 3. `shift` is in `{0, 2, 4, 6}`, so `mask` preserves all other 2-bit lanes in
        //    `self.backing[byte_idx]` without touching lanes owned by the consumer.
        // 4. `read_volatile` / `write_volatile` prevents compiler elision or tearing on
        //    shared `no_std` memory buffers.
        unsafe {
            let ptr: *mut u8 = self.backing.as_ptr().add(byte_idx) as *mut u8;
            let cur: u8 = core::ptr::read_volatile(ptr);
            let next: u8 = (cur & mask) | ((value.bits() & 0b11) << shift);
            core::ptr::write_volatile(ptr, next);
        }

        self.head.store(h.wrapping_add(1), Ordering::Release);
        Ok(())
    }

    /// Pops a single quaternary (`00`, `01`, `10`, `11`) from the single consumer.
    pub fn pop(&self) -> Result<Quat, QuatError> {
        let t: usize = self.tail.load(Ordering::Relaxed);
        let h: usize = self.head.load(Ordering::Acquire);
        if h.wrapping_sub(t) == 0 {
            return Err(QuatError::RingEmpty);
        }

        let slot: usize = t & (self.capacity_quats - 1);
        let byte_idx: usize = slot >> 2;
        let shift: u8 = ((slot & 0b11) as u8) * 2;

        // SAFETY:
        // 1. SPSC contract: `h.wrapping_sub(t) > 0` observed after `head.load(Acquire)`
        //    guarantees that the producer has already written and released the 2-bit
        //    quaternary at `slot` (`t`), and the consumer is the sole reader/advancer of `tail`.
        // 2. `backing.len()` is a non-zero power of two and `capacity_quats == backing.len() * 4`,
        //    so `byte_idx < self.backing.len()` is always in bounds.
        // 3. `shift` is in `{0, 2, 4, 6}`, so `(raw >> shift) & 0b11` isolates strictly
        //    the 2-bit quaternary lane (`0..=3`), making `Quat::from_bits_masked` total.
        // 4. `read_volatile` reads the current byte state without introducing a data race.
        let raw: u8 = unsafe {
            let ptr: *const u8 = self.backing.as_ptr().add(byte_idx);
            (core::ptr::read_volatile(ptr) >> shift) & 0b11
        };

        self.tail.store(t.wrapping_add(1), Ordering::Release);
        Ok(Quat::from_bits_masked(raw))
    }
}

// SAFETY:
// Single-Producer Single-Consumer (SPSC) guarantees only one thread calls `push`
// and only one thread calls `pop`, writing/reading disjoint 2-bit lanes and
// synchronizing via `head` / `tail` `AtomicUsize` acquire/release operations.
unsafe impl<'a> Send for PackedQuatRing<'a> {}
unsafe impl<'a> Sync for PackedQuatRing<'a> {}