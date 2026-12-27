//! Bounded editor work/interval samples. Resolve a row only when the NEXT UI
//! invocation arrives: its interval belongs to the preceding frame's work.
use crate::{clock, workspace::Timings};
use serde_json::{json, Value};
use std::collections::{BTreeMap, VecDeque};

const CAPACITY: usize = 240;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct RenderCounts {
    pub draws: u64,
    pub captures: u64,
    pub uploads: u64,
    pub rgba_bytes: u64,
    pub cache_hits: u64,
}
impl RenderCounts {
    pub(crate) fn since(self, old: Self) -> Self {
        Self {
            draws: self.draws - old.draws,
            captures: self.captures - old.captures,
            uploads: self.uploads - old.uploads,
            rgba_bytes: self.rgba_bytes - old.rgba_bytes,
            cache_hits: self.cache_hits - old.cache_hits,
        }
    }
    fn add(&mut self, rhs: Self) {
        self.draws += rhs.draws;
        self.captures += rhs.captures;
        self.uploads += rhs.uploads;
        self.rgba_bytes += rhs.rgba_bytes;
        self.cache_hits += rhs.cache_hits;
    }
    pub(crate) fn json(self) -> Value {
        json!({"draws":self.draws,"captures":self.captures,"uploads":self.uploads,
            "captured_rgba_bytes":self.rgba_bytes,"cache_hits":self.cache_hits})
    }
}
#[derive(Clone, Copy, Default)]
pub(crate) struct Sample {
    pub scene: u64,
    pub scene_at_end: u64,
    pub frame: u32,
    pub interval_ms: f64,
    pub actual_ticks: u64,
    pub queue: clock::StepReport,
    pub stages: Timings,
    pub compare_ms: f64,
    pub work_ms: f64,
    pub ui_assembly_ms: f64,
    pub render: RenderCounts,
    pub secondary: RenderCounts,
}
impl Sample {
    fn json(self) -> Value {
        json!({"scene":self.scene,"scene_at_end":self.scene_at_end,"frame":self.frame,"interval_ms":self.interval_ms,
          "actual_ticks":self.actual_ticks,"clock":self.queue.json(),
          "stages_ms":{"sim":self.stages.sim_ms,"visual":self.stages.visual_ms,
            "submit":self.stages.submit_ms,"readback":self.stages.read_ms,
            "gpu_query":self.stages.query_ms,"upload":self.stages.transfer_ms,
            "compare":self.compare_ms,"editor_work":self.work_ms,"ui_assembly":self.ui_assembly_ms},
          "gpu_sample":self.stages.gpu_sample_frame.filter(|f|*f==self.frame)
            .map(|frame|json!({"frame":frame,"passes_ms":self.stages.gpu_ms})),
          "primary":self.render.json(),"secondary":self.secondary.json()})
    }
}
pub(crate) struct Profile {
    rows: VecDeque<Sample>,
    pending: Option<Sample>,
    cold: Option<Sample>,
}
impl Default for Profile {
    fn default() -> Self {
        Self {
            rows: VecDeque::with_capacity(CAPACITY),
            pending: None,
            cold: None,
        }
    }
}
impl Profile {
    pub(crate) fn clear(&mut self) {
        self.rows.clear();
        self.pending = None;
        self.cold = None;
    }
    pub(crate) fn begin(&mut self, dt: f64) {
        if let Some(mut sample) = self.pending.take() {
            sample.interval_ms = dt * 1000.;
            if self.cold.is_none() {
                self.cold = Some(sample);
            }
            if self.rows.len() == CAPACITY {
                self.rows.pop_front();
            }
            self.rows.push_back(sample);
        }
    }
    pub(crate) fn finish(&mut self, sample: Sample) {
        self.pending = Some(sample);
    }
    pub(crate) fn summary(&self) -> Value {
        let n = self.rows.len();
        let stats = |get: fn(&Sample) -> f64| distribution(self.rows.iter().map(get));
        let requested: f64 = self.rows.iter().map(|s| s.queue.requested_s).sum();
        let completed: u64 = self.rows.iter().map(|s| u64::from(s.queue.completed)).sum();
        let actual: u64 = self.rows.iter().map(|s| s.actual_ticks).sum();
        let dropped: f64 = self.rows.iter().map(|s| s.queue.dropped_s).sum();
        let mut tick_groups: BTreeMap<u64, Vec<f64>> = BTreeMap::new();
        let mut primary = RenderCounts::default();
        let mut secondary = RenderCounts::default();
        for row in &self.rows {
            tick_groups
                .entry(row.actual_ticks)
                .or_default()
                .push(row.interval_ms);
            primary.add(row.render);
            secondary.add(row.secondary);
        }
        let groups: Vec<_> = tick_groups
            .into_iter()
            .map(|(ticks, ms)| {
                json!({
                    "ticks":ticks,"interval_ms":distribution(ms.into_iter())
                })
            })
            .collect();
        let gpu: Vec<_> = self
            .rows
            .iter()
            .filter(|s| s.stages.gpu_sample_frame == Some(s.frame))
            .map(|s| json!({"scene":s.scene,"frame":s.frame,"passes_ms":s.stages.gpu_ms}))
            .collect();
        json!({"samples":n,"capacity":CAPACITY,"interval_definition":"start of current UI to start of next UI; work paired to preceding frame; not scanout",
          "first_frame":self.rows.front().map(|s|s.frame),"last_frame":self.rows.back().map(|s|s.frame),
          "interval_ms":stats(|s|s.interval_ms),"over_50ms_fraction":(n>0).then(|| self.rows.iter().filter(|s|s.interval_ms>50.).count() as f64/n as f64),
          "stages_ms":{"sim":stats(|s|s.stages.sim_ms),"visual":stats(|s|s.stages.visual_ms),
              "cpu_submit":stats(|s|s.stages.submit_ms),"capture_wait_copy":stats(|s|s.stages.read_ms),
              "gpu_query":stats(|s|s.stages.query_ms),"texture_upload":stats(|s|s.stages.transfer_ms),
              "compare":stats(|s|s.compare_ms),"editor_work":stats(|s|s.work_ms),"ui_assembly":stats(|s|s.ui_assembly_ms)},
          "clock":{"requested_s":requested,"auto_completed_ticks":completed,"all_completed_ticks":actual,
              "manual_or_explicit_ticks":actual.saturating_sub(completed),"dropped_s":dropped,
              "scheduled_steps":self.rows.iter().map(|s|u64::from(s.queue.scheduled)).sum::<u64>(),
              "failed_frames":self.rows.iter().filter(|s|s.queue.failed).count(),
              "carry_first_s":self.rows.front().map(|s|s.queue.carry_before_s),"carry_last_s":self.rows.back().map(|s|s.queue.carry_after_s),
              "auto_simulated_to_requested":(requested>0.).then(||completed as f64*clock::DT/requested)},
          "tick_groups":groups,"gpu_samples":gpu,"primary":primary.json(),"secondary":secondary.json(),
          "geometry_write_bytes":null,"cloth_stage_breakdown":null,
          "scene_ids":self.rows.iter().map(|s|s.scene).collect::<std::collections::BTreeSet<_>>(),
          "cold_first_frame":self.cold.map(Sample::json)})
    }
    pub(crate) fn export(&self) -> Value {
        let mut result = self.summary();
        result["rows"] = json!(self
            .rows
            .iter()
            .copied()
            .map(Sample::json)
            .collect::<Vec<_>>());
        result
    }
}
fn distribution(values: impl Iterator<Item = f64>) -> Value {
    let mut sorted: Vec<_> = values.filter(|v| v.is_finite()).collect();
    sorted.sort_by(f64::total_cmp);
    let at = |q: f64| {
        sorted
            .get(((sorted.len() as f64 * q).ceil() as usize).saturating_sub(1))
            .copied()
    };
    json!({"n":sorted.len(),"p50":at(0.5),"p95":at(0.95),"p99":at(0.99),"max":sorted.last()})
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pairs_work_with_following_interval_and_bounds_buffer() {
        let mut p = Profile::default();
        for n in 1..=242 {
            p.begin(n as f64 / 1000.);
            p.finish(Sample {
                frame: n,
                actual_ticks: u64::from(n % 3),
                ..Default::default()
            });
        }
        let s = p.summary();
        assert_eq!(s["samples"], 240);
        assert_eq!(s["first_frame"], 2);
        assert_eq!(s["last_frame"], 241);
        assert!((s["interval_ms"]["max"].as_f64().unwrap() - 242.).abs() < 1e-9);
        assert_eq!(s["cold_first_frame"]["frame"], 1);
    }
    #[test]
    fn reports_only_actual_gpu_timestamp_frame_and_counts() {
        let mut p = Profile::default();
        for n in 1..=3 {
            p.begin(0.02);
            p.finish(Sample {
                frame: n,
                stages: Timings {
                    gpu_sample_frame: Some(1),
                    gpu_ms: Some(3.),
                    ..Default::default()
                },
                render: RenderCounts {
                    draws: 1,
                    captures: 1,
                    uploads: 1,
                    rgba_bytes: 64,
                    ..Default::default()
                },
                ..Default::default()
            });
        }
        p.begin(0.06);
        let s = p.summary();
        assert_eq!(s["gpu_samples"].as_array().unwrap().len(), 1);
        assert_eq!(s["primary"]["captures"], 3);
        assert_eq!(s["primary"]["captured_rgba_bytes"], 192);
        assert_eq!(s["over_50ms_fraction"].as_f64().unwrap(), 1. / 3.);
    }
}
