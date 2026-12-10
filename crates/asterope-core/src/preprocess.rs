//! What a detector adds to every frame, taken out before the stars are
//! looked for: the dark frame, and the pixels known to be bad.
//!
//! Both are measured on the ground or in flight with the shutter closed and
//! kept beside the camera's other tables. The frame is corrected where it
//! lies, or into a second buffer when the raw one must be kept; no memory
//! is needed beside that.

use crate::error::AsteropeError;

/// A dark frame and a list of bad pixels for one detector.
#[derive(Clone, Copy, Debug)]
pub struct Preprocess<'a> {
    width: usize,
    height: usize,
    dark: Option<&'a [u16]>,
    bad: &'a [u32],
}

impl<'a> Preprocess<'a> {
    /// `dark` is what the detector reads without light, one value for each
    /// pixel in the order of the frame. `bad` holds the positions of the
    /// pixels to replace, `y * width + x`, in ascending order and each
    /// once. Fails with `InvalidFrame` when the dark frame is of another
    /// size and with `InvalidParameter` when the list is out of order or
    /// names a pixel outside the frame.
    pub fn new(
        width: u32,
        height: u32,
        dark: Option<&'a [u16]>,
        bad: &'a [u32],
    ) -> Result<Preprocess<'a>, AsteropeError> {
        let (width, height) = (width as usize, height as usize);
        let pixels = width
            .checked_mul(height)
            .filter(|pixels| *pixels > 0)
            .ok_or(AsteropeError::InvalidFrame)?;
        if dark.is_some_and(|dark| dark.len() != pixels) {
            return Err(AsteropeError::InvalidFrame);
        }
        let ascending = bad.windows(2).all(|pair| match pair {
            [a, b] => a < b,
            _ => true,
        });
        if !ascending || bad.last().is_some_and(|last| *last as usize >= pixels) {
            return Err(AsteropeError::InvalidParameter);
        }
        Ok(Preprocess {
            width,
            height,
            dark,
            bad,
        })
    }

    fn is_bad(&self, position: usize) -> bool {
        u32::try_from(position).is_ok_and(|position| self.bad.binary_search(&position).is_ok())
    }

    /// Corrects a frame where it lies: the dark frame is subtracted, never
    /// below zero, and each bad pixel takes the median of its neighbors
    /// that are not bad themselves. A bad pixel with no good neighbor is
    /// set to zero.
    pub fn apply(&self, pixels: &mut [u16]) -> Result<(), AsteropeError> {
        if pixels.len() != self.width * self.height {
            return Err(AsteropeError::InvalidFrame);
        }
        if let Some(dark) = self.dark {
            for (pixel, level) in pixels.iter_mut().zip(dark) {
                *pixel = pixel.saturating_sub(*level);
            }
        }
        for position in self.bad {
            let position = *position as usize;
            let (x, y) = (position % self.width, position / self.width);
            let mut around = [0u16; 8];
            let mut count = 0;
            for ny in y.saturating_sub(1)..=(y + 1).min(self.height - 1) {
                for nx in x.saturating_sub(1)..=(x + 1).min(self.width - 1) {
                    let neighbor = ny * self.width + nx;
                    if neighbor == position || self.is_bad(neighbor) {
                        continue;
                    }
                    if let (Some(slot), Some(value)) = (around.get_mut(count), pixels.get(neighbor))
                    {
                        *slot = *value;
                        count += 1;
                    }
                }
            }
            let good = around.get_mut(..count).unwrap_or(&mut []);
            good.sort_unstable();
            if let Some(pixel) = pixels.get_mut(position) {
                *pixel = good.get(count / 2).copied().unwrap_or(0);
            }
        }
        Ok(())
    }

    /// Corrects `raw` into `out`, leaving `raw` as it is.
    pub fn apply_into(&self, raw: &[u16], out: &mut [u16]) -> Result<(), AsteropeError> {
        if raw.len() != out.len() {
            return Err(AsteropeError::InvalidFrame);
        }
        out.copy_from_slice(raw);
        self.apply(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dark_is_subtracted_and_bad_pixels_take_their_neighbors_median() {
        let mut frame = [
            10u16, 11, 12, 13, //
            20, 999, 22, 23, //
            30, 31, 999, 33, //
            40, 41, 42, 0,
        ];
        let dark = [1u16; 16];
        let bad = [5u32, 10, 15];
        let fix = Preprocess::new(4, 4, Some(&dark), &bad).unwrap();
        let raw = frame;
        let mut copy = [0u16; 16];
        fix.apply_into(&raw, &mut copy).unwrap();
        fix.apply(&mut frame).unwrap();
        assert_eq!(frame, copy);
        // Neighbors of (1,1) without the bad (2,2): 9 10 11 19 21 29 30.
        assert_eq!(frame[5], 19);
        // Neighbors of (2,2) without (1,1) and (3,3): 21 22 30 32 40 41.
        assert_eq!(frame[10], 32);
        // The corner has three neighbors, one of them bad: 32 and 41.
        assert_eq!(frame[15], 41);
        assert_eq!(frame[0], 9);
        assert_eq!(frame[15 - 1], 41);
    }

    #[test]
    fn bad_input_is_refused() {
        let dark = [0u16; 15];
        assert_eq!(
            Preprocess::new(4, 4, Some(&dark), &[]).unwrap_err(),
            AsteropeError::InvalidFrame
        );
        for bad in [&[3u32, 3][..], &[5, 2], &[16]] {
            assert_eq!(
                Preprocess::new(4, 4, None, bad).unwrap_err(),
                AsteropeError::InvalidParameter
            );
        }
        let fix = Preprocess::new(4, 4, None, &[]).unwrap();
        assert_eq!(fix.apply(&mut [0u16; 15]), Err(AsteropeError::InvalidFrame));
        assert_eq!(
            Preprocess::new(0, 4, None, &[]).unwrap_err(),
            AsteropeError::InvalidFrame
        );
    }
}
