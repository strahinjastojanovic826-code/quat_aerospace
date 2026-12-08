use crate::logic::{Quat, QuatError};
use crate::precision::QuatWord4;

pub struct PackedQuatBuf<'a> {
    storage: &'a mut [u8],
    len: usize,
}

impl<'a> PackedQuatBuf<'a> {
    pub fn new_zeroed(storage: &'a mut [u8], len: usize) -> Result<Self, QuatError> {
        let needed_bytes = Self::required_bytes(len);
        if storage.len() < needed_bytes {
            return Err(QuatError::BufferTooSmall);
        }
        storage[..needed_bytes].fill(0);
        Ok(Self { storage, len })
    }

    pub fn from_raw(storage: &'a mut [u8], len: usize) -> Result<Self, QuatError> {
        let needed_bytes = Self::required_bytes(len);
        if storage.len() < needed_bytes {
            return Err(QuatError::BufferTooSmall);
        }
        Ok(Self { storage, len })
    }

    #[inline(always)]
    pub const fn required_bytes(quat_count: usize) -> usize {
        quat_count.div_ceil(4)
    }

    #[inline(always)]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline(always)]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline(always)]
    pub fn as_bytes(&self) -> &[u8] {
        let used = Self::required_bytes(self.len);
        &self.storage[..used]
    }

    #[inline(always)]
    pub fn as_bytes_mut(&mut self) -> &mut [u8] {
        let used = Self::required_bytes(self.len);
        &mut self.storage[..used]
    }

    pub fn fill(&mut self, value: Quat) {
        let b = value.bits();
        let byte_pattern = b | (b << 2) | (b << 4) | (b << 6);
        let used = Self::required_bytes(self.len);
        self.storage[..used].fill(byte_pattern);
    }

    pub fn pack_from_slice(&mut self, src: &[Quat]) -> Result<(), QuatError> {
        if src.len() > self.len {
            return Err(QuatError::BufferTooSmall);
        }
        for (i, &q) in src.iter().enumerate() {
            self.set(i, q)?;
        }
        Ok(())
    }

    pub fn unpack_into_slice(&self, dst: &mut [Quat]) -> Result<(), QuatError> {
        if dst.len() < self.len {
            return Err(QuatError::BufferTooSmall);
        }
        for (i, slot) in dst[..self.len].iter_mut().enumerate() {
            *slot = self.get(i)?;
        }
        Ok(())
    }

    /// Reads 4 consecutive quaternaries starting at byte-aligned `quat_index` (`quat_index % 4 == 0`).
    #[inline]
    pub fn word4_at_aligned(&self, quat_index: usize) -> Result<QuatWord4, QuatError> {
        if quat_index >= self.len || (quat_index & 0b11) != 0 {
            return Err(QuatError::IndexOutOfBounds);
        }
        Ok(QuatWord4(self.storage[quat_index >> 2]))
    }

    #[inline(always)]
    fn byte_and_shift(index: usize) -> (usize, u8) {
        let byte_idx = index >> 2;
        let shift = ((index & 0b11) as u8) * 2;
        (byte_idx, shift)
    }

    #[inline]
    pub fn get(&self, index: usize) -> Result<Quat, QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds);
        }
        let (byte_idx, shift) = Self::byte_and_shift(index);
        let raw = (self.storage[byte_idx] >> shift) & 0b11;
        Ok(Quat::from_bits_masked(raw))
    }

    #[inline]
    pub fn set(&mut self, index: usize, value: Quat) -> Result<(), QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds);
        }
        let (byte_idx, shift) = Self::byte_and_shift(index);
        let mask = !(0b11u8 << shift);
        self.storage[byte_idx] = (self.storage[byte_idx] & mask) | (value.bits() << shift);
        Ok(())
    }

    pub fn iter(&self) -> PackedQuatIter<'_> {
        PackedQuatIter {
            buf: self,
            index: 0,
        }
    }

    #[inline]
    fn clear_unused_tail(&mut self) {
        let rem = self.len & 0b11;
        if rem != 0 {
            let last_idx = self.len >> 2;
            let used_bits_mask: u8 = (1u8 << (rem * 2)) - 1;
            self.storage[last_idx] &= used_bits_mask;
        }
    }

    #[inline]
    #[must_use]
    pub fn verify_tail_zeroed(&self) -> bool {
        let rem = self.len & 0b11;
        if rem == 0 {
            return true;
        }
        let last_idx = self.len >> 2;
        let used_bits_mask: u8 = (1u8 << (rem * 2)) - 1;
        (self.storage[last_idx] & !used_bits_mask) == 0
    }

    #[must_use]
    pub fn histogram(&self) -> [usize; 4] {
        let mut counts = [0usize; 4];
        for i in 0..self.len {
            if let Ok(q) = self.get(i) {
                let idx = (q.bits() & 0b11) as usize;
                counts[idx] += 1;
            }
        }
        counts
    }

}

pub struct PackedQuatIter<'a> {
    buf: &'a PackedQuatBuf<'a>,
    index: usize,
}

impl<'a> Iterator for PackedQuatIter<'a> {
    type Item = Quat;

    fn next(&mut self) -> Option<Self::Item> {
        if self.index >= self.buf.len() {
            return None;
        }
        let val = self.buf.get(self.index).ok()?;
        self.index += 1;
        Some(val)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let rem = self.buf.len().saturating_sub(self.index);
        (rem, Some(rem))
    }
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct PackedQuatWindow {
    pub offset: usize,
    pub len: usize,
}

impl<'a> PackedQuatBuf<'a> {
    #[must_use]
    pub fn count_quat(&self, target: Quat) -> usize {
        let mut count = 0usize;
        for i in 0..self.len {
            if let Ok(q) = self.get(i) {
                if q == target {
                    count += 1;
                }
            }
        }
        count
    }

    pub fn copy_range(&mut self, src_start: usize, dst_start: usize, count: usize) -> Result<(), QuatError> {
        let src_end = src_start.checked_add(count).ok_or(QuatError::IndexOutOfBounds)?;
        let dst_end = dst_start.checked_add(count).ok_or(QuatError::IndexOutOfBounds)?;
        if src_end > self.len || dst_end > self.len {
            return Err(QuatError::IndexOutOfBounds);
        }

        if dst_start <= src_start {
            for offset in 0..count {
                let q = self.get(src_start + offset)?;
                self.set(dst_start + offset, q)?;
            }
        } else {
            for offset in (0..count).rev() {
                let q = self.get(src_start + offset)?;
                self.set(dst_start + offset, q)?;
            }
        }

        self.clear_unused_tail();
        Ok(())
    }

    pub fn xor_into(&self, rhs: &Self, dst: &mut Self) -> Result<(), QuatError> {
        if self.len != rhs.len || self.len != dst.len {
            return Err(QuatError::LengthMismatch);
        }

        for i in 0..self.len {
            let a = self.get(i)?;
            let b = rhs.get(i)?;
            dst.set(i, a.q_xor(b))?;
        }

        dst.clear_unused_tail();
        Ok(())
    }

    pub fn invert_into(&self, dst: &mut Self) -> Result<(), QuatError> {
        if self.len != dst.len {
            return Err(QuatError::LengthMismatch);
        }

        for i in 0..self.len {
            let q = self.get(i)?;
            dst.set(i, q.invert())?;
        }

        dst.clear_unused_tail();
        Ok(())
    }

    #[inline]
    pub fn window(&self, offset: usize, len: usize) -> Result<PackedQuatWindow, QuatError> {
        let end = offset.checked_add(len).ok_or(QuatError::IndexOutOfBounds)?;
        if end > self.len {
            return Err(QuatError::IndexOutOfBounds);
        }
        Ok(PackedQuatWindow { offset, len })
    }
}