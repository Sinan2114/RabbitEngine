//! Fit the actual viewport aspect without stretching or increasing the
//! original framebuffer pixel budget. Debounce allocation during resize.
use std::time::{Duration, Instant};

#[derive(Default)]
pub(crate) struct ViewportSizing {
    observed: Option<((u32, u32), Instant)>,
    applied: Option<(u32, u32)>,
}
pub(crate) fn target_size(
    points: [f32; 2],
    pixels_per_point: f32,
    budget: (u32, u32),
) -> Option<(u32, u32)> {
    if !points.iter().all(|v| v.is_finite() && *v >= 64.)
        || !pixels_per_point.is_finite()
        || pixels_per_point <= 0.
    {
        return None;
    }
    let w = (points[0] * pixels_per_point).clamp(64., 4096.);
    let h = (points[1] * pixels_per_point).clamp(64., 4096.);
    let max_px = (budget.0.max(64) as f32) * (budget.1.max(64) as f32);
    let scale = (max_px / (w * h)).sqrt().min(1.);
    // Eight-pixel bins prevent one-pixel dock / DPI changes from thrashing.
    let quant = |v: f32| ((v / 8.).floor() * 8.).clamp(64., 4096.) as u32;
    Some((quant(w * scale), quant(h * scale)))
}
impl ViewportSizing {
    pub fn observe(&mut self, points: [f32; 2], ppp: f32, budget: (u32, u32)) {
        if let Some(size) = target_size(points, ppp, budget) {
            if self.observed.is_none_or(|(old, _)| old != size) {
                self.observed = Some((size, Instant::now()));
            }
        }
    }
    pub fn candidate(&self, current: (u32, u32)) -> Option<(u32, u32)> {
        let (size, since) = self.observed?;
        if size == current {
            return None;
        }
        if self.applied.is_none() || since.elapsed() >= Duration::from_millis(115) {
            Some(size)
        } else {
            None
        }
    }
    pub fn pending(&self, current: (u32, u32)) -> bool {
        self.observed.is_some_and(|(size, _)| size != current)
    }
    pub fn applied(&mut self, size: (u32, u32)) {
        self.applied = Some(size);
    }
    pub fn invalidate(&mut self) {
        *self = Self::default();
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wide_and_tall_keep_aspect_and_budget() {
        for p in [[1620., 890.], [460., 900.], [1200., 500.], [400., 700.]] {
            for d in [1., 1.5, 2.] {
                let (w, h) = target_size(p, d, (960, 800)).unwrap();
                assert!(w * h <= 960 * 800);
                assert!(((w as f32 / h as f32) / (p[0] / p[1]) - 1.).abs() < 0.035);
            }
        }
    }
    #[test]
    fn rejects_bad_input_and_small_panel_not_upsampled() {
        assert_eq!(target_size([0., 400.], 1., (960, 800)), None);
        assert_eq!(target_size([500., f32::NAN], 1., (960, 800)), None);
        assert_eq!(target_size([320., 240.], 1., (960, 800)), Some((320, 240)));
    }
}
