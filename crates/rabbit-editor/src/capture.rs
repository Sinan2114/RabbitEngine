use rabbit_render::RgbaImage;
use std::{
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};

/// A caller-requested screenshot must be distinguishable from ordinary interactive
/// captures: an error must survive the UI log drain and run_native's return.
#[derive(Clone, Default)]
pub(crate) struct CaptureReceipt(Arc<Mutex<Receipt>>);

#[derive(Default)]
struct Receipt {
    expected: Option<PathBuf>,
    submitted: bool,
    outcome: Option<Result<(), String>>,
}

impl CaptureReceipt {
    pub(crate) fn new(expected: Option<PathBuf>) -> Self {
        Self(Arc::new(Mutex::new(Receipt {
            expected,
            ..Default::default()
        })))
    }

    pub(crate) fn begin(&self, path: &Path) {
        let Ok(mut r) = self.0.lock() else {
            return;
        };
        if r.expected.as_deref() == Some(path) {
            r.submitted = true;
        }
    }

    pub(crate) fn finish(&self, path: &Path, result: &Result<(), String>) {
        let Ok(mut r) = self.0.lock() else {
            return;
        };
        if r.expected.as_deref() == Some(path) && r.submitted && r.outcome.is_none() {
            r.outcome = Some(result.clone());
        }
    }

    /// The finished bounded run may close once the requested callback has
    /// resolved (success or failure). No requested screenshot means ready.
    pub(crate) fn waiting(&self) -> bool {
        self.0
            .lock()
            .map(|r| r.expected.is_some() && r.outcome.is_none())
            .unwrap_or(false)
    }

    pub(crate) fn timeout(&self) {
        let Ok(mut r) = self.0.lock() else {
            return;
        };
        let Some(path) = &r.expected else {
            return;
        };
        if r.outcome.is_none() {
            let what = if r.submitted {
                "capture callback timed out"
            } else {
                "capture was not requested by this scenario"
            };
            r.outcome = Some(Err(format!(
                "Screenshot not saved: {} ({what})",
                path.display()
            )));
        }
    }

    pub(crate) fn verify(&self) -> Result<(), String> {
        let r = self.0.lock().map_err(|_| "Capture receipt unavailable")?;
        let Some(path) = &r.expected else {
            return Ok(());
        };
        match &r.outcome {
            Some(result) => result.clone(),
            None => Err(format!(
                "Screenshot not saved: {} ({})",
                path.display(),
                if r.submitted {
                    "capture callback did not complete"
                } else {
                    "capture was not requested by this scenario"
                }
            )),
        }
    }
}

pub(crate) fn save_screenshot(image: &RgbaImage, path: &Path) -> Result<(), String> {
    let save = || -> rabbit_render::RenderResult<()> {
        // A native editor screenshot always contains UI chrome, even with no
        // model. A uniform framebuffer is an incomplete readback, not success.
        let expected = (image.width as usize)
            .checked_mul(image.height as usize)
            .and_then(|v| v.checked_mul(4))
            .ok_or("invalid screenshot dimensions")?;
        if expected == 0 || image.rgba.len() != expected {
            return Err("invalid screenshot framebuffer size".into());
        }
        let first = &image.rgba[..3];
        if image.rgba.chunks_exact(4).all(|pixel| &pixel[..3] == first) {
            return Err("blank native framebuffer".into());
        }
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent)?;
        }
        image.save_png(path)
    };
    save().map_err(|e| format!("Capture failed: {}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn caller_observes_callback_failure_after_other_capture() {
        let required = PathBuf::from("wanted.png");
        let receipt = CaptureReceipt::new(Some(required.clone()));
        let manual = PathBuf::from("manual.png");
        receipt.begin(&manual);
        receipt.finish(&manual, &Ok(()));
        assert!(receipt.verify().is_err());
        receipt.begin(&required);
        assert!(receipt.verify().unwrap_err().contains("did not complete"));
        receipt.finish(&required, &Err("write failed".into()));
        assert_eq!(receipt.verify().unwrap_err(), "write failed");
    }

    #[test]
    fn pending_receipt_times_out_and_never_accepts_late_callback() {
        let path = PathBuf::from("wanted.png");
        let receipt = CaptureReceipt::new(Some(path.clone()));
        assert!(receipt.waiting());
        receipt.begin(&path);
        receipt.timeout();
        assert!(!receipt.waiting());
        receipt.finish(&path, &Ok(()));
        assert!(receipt.verify().unwrap_err().contains("timed out"));
        let manual_only = CaptureReceipt::default();
        assert!(!manual_only.waiting());
        assert!(manual_only.verify().is_ok());
    }

    #[test]
    fn creates_parent_and_reports_blocked_parent() {
        let root = std::env::temp_dir().join(format!(
            "rabbit-editor-capture-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let png = root.join("fresh").join("shot.png");
        let image = RgbaImage {
            width: 2,
            height: 1,
            rgba: vec![1, 2, 3, 255, 4, 5, 6, 255],
        };
        let blank = RgbaImage {
            width: 2,
            height: 1,
            rgba: vec![1, 2, 3, 255, 1, 2, 3, 255],
        };
        assert!(save_screenshot(&blank, &png).unwrap_err().contains("blank"));
        assert!(!png.exists());
        save_screenshot(&image, &png).unwrap();
        assert_eq!(&std::fs::read(&png).unwrap()[..8], b"\x89PNG\r\n\x1a\n");
        let blocked = root.join("block");
        std::fs::write(&blocked, "not a directory").unwrap();
        let err = save_screenshot(&image, &blocked.join("shot.png")).unwrap_err();
        assert!(err.contains("block"));
        assert!(!blocked.join("shot.png").exists());
        std::fs::remove_file(blocked).unwrap();
        std::fs::remove_file(png).unwrap();
        std::fs::remove_dir(root.join("fresh")).unwrap();
        std::fs::remove_dir(root).unwrap();
    }
}
