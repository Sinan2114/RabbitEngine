//! Bounded offline calibration harness. Uses real BodyRig trials; no GPU or fabricated curves.
use crate::physics_lab::{self, magnitude, Axis, Config, Preset, ProfileChoice, Trial, DT};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::{
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver},
        Arc,
    },
    time::{Instant, SystemTime, UNIX_EPOCH},
};
const MAX_CANDIDATES: usize = 48;
const MAX_REPLAY_BYTES: u64 = 16 * 1024 * 1024;
const VERSION: &str = "rabbit-sweep-v1";
#[derive(Clone, Debug)]
pub(crate) struct Criteria {
    pub peak_limit_ratio: f64,
    pub max_settle_s: f64,
    pub max_rebound: f64,
    pub solver_p95_ms: f64,
}
impl Default for Criteria {
    fn default() -> Self {
        Self {
            peak_limit_ratio: 1.0,
            max_settle_s: 2.5,
            max_rebound: 1.0,
            solver_p95_ms: 8.333,
        }
    }
}
impl Criteria {
    fn validate(&self) -> RenderResult<()> {
        if !(0.1..=1.0).contains(&self.peak_limit_ratio)
            || !(0.1..=4.0).contains(&self.max_settle_s)
            || !(0.0..=2.0).contains(&self.max_rebound)
            || !(0.1..=50.0).contains(&self.solver_p95_ms)
        {
            return Err("invalid bounded sweep criteria".into());
        }
        Ok(())
    }
    fn json(&self) -> Value {
        json!({"max_peak_ratio":self.peak_limit_ratio,"max_settle_s":self.max_settle_s,"max_rebound_ratio":self.max_rebound,"max_cpu_step_p95_ms":self.solver_p95_ms,"repeat_tol_m":1e-9,"group_endpoint_tol_m":1e-6,"limit_tolerance_m":1e-6})
    }
    fn parse(v: &Value) -> RenderResult<Self> {
        let c = Self {
            peak_limit_ratio: v["max_peak_ratio"]
                .as_f64()
                .ok_or("missing peak criterion")?,
            max_settle_s: v["max_settle_s"]
                .as_f64()
                .ok_or("missing settle criterion")?,
            max_rebound: v["max_rebound_ratio"]
                .as_f64()
                .ok_or("missing rebound criterion")?,
            solver_p95_ms: v["max_cpu_step_p95_ms"]
                .as_f64()
                .ok_or("missing solver budget")?,
        };
        c.validate()?;
        Ok(c)
    }
}
#[derive(Clone, Debug)]
pub(crate) struct Settings {
    pub freq_on: bool,
    pub freq: [f64; 2],
    pub damping_on: bool,
    pub damping: [f64; 2],
    pub amp_on: bool,
    pub amp: [f64; 2],
    pub axes_on: bool,
    pub profiles_on: bool,
    pub other_profile: ProfileChoice,
    pub criteria: Criteria,
}
impl Default for Settings {
    fn default() -> Self {
        Self {
            freq_on: true,
            freq: [3., 5.],
            damping_on: true,
            damping: [0.35, 0.70],
            amp_on: false,
            amp: [6., 18.],
            axes_on: false,
            profiles_on: false,
            other_profile: ProfileChoice::Compact,
            criteria: Criteria::default(),
        }
    }
}
impl Settings {
    pub fn count(&self) -> usize {
        [self.freq_on, self.damping_on, self.amp_on, self.axes_on]
            .into_iter()
            .map(|b| if b { 3 } else { 1 })
            .product::<usize>()
            * if self.profiles_on { 2 } else { 1 }
    }
    pub fn valid_count(&self) -> bool {
        self.count() <= MAX_CANDIDATES
    }
}
#[derive(Clone, Debug)]
pub(crate) struct Plan {
    pub baseline: Config,
    pub candidates: Vec<Config>,
    pub criteria: Criteria,
}
fn spaced(bounds: [f64; 2], lo: f64, hi: f64) -> RenderResult<[f64; 3]> {
    if !bounds.into_iter().all(|v| (lo..=hi).contains(&v)) || bounds[0] >= bounds[1] {
        return Err("sweep range must be ordered within bounds".into());
    }
    Ok([bounds[0], (bounds[0] + bounds[1]) * 0.5, bounds[1]])
}
impl Plan {
    pub fn build(base: Config, s: &Settings) -> RenderResult<Self> {
        base.validate()?;
        s.criteria.validate()?;
        if s.count() > MAX_CANDIDATES {
            return Err(format!(
                "{} combinations exceeds cap {MAX_CANDIDATES}; turn off dimensions",
                s.count()
            )
            .into());
        }
        if (s.amp_on || s.axes_on) && !matches!(base.preset, Preset::Pulse | Preset::Step) {
            return Err("amplitude/axis sweeps require acceleration pulse or step".into());
        }
        let fs: Vec<Option<f64>> = if s.freq_on {
            spaced(s.freq, 2., 8.5)?.into_iter().map(Some).collect()
        } else {
            vec![None]
        };
        let ds: Vec<Option<f64>> = if s.damping_on {
            spaced(s.damping, 0.25, 0.95)?
                .into_iter()
                .map(Some)
                .collect()
        } else {
            vec![None]
        };
        let amps: Vec<f64> = if s.amp_on {
            spaced(s.amp, -30., 30.)?.to_vec()
        } else {
            vec![base.amplitude]
        };
        let axes: Vec<Axis> = if s.axes_on {
            vec![Axis::X, Axis::Y, Axis::Z]
        } else {
            vec![base.axis]
        };
        let mut profiles = vec![base.profile.clone()];
        if s.profiles_on {
            let p = s.other_profile.resolve(&base.profile)?;
            if p.to_json()? == base.profile.to_json()? {
                return Err("other sweep profile is identical; choose another profile or disable profile dimension".into());
            }
            profiles.push(p);
        }
        let mut candidates = Vec::with_capacity(s.count());
        for profile in profiles {
            for &axis in &axes {
                for &amp in &amps {
                    for &f in &fs {
                        for &d in &ds {
                            let mut c = base.clone();
                            c.profile = profile.clone();
                            c.axis = axis;
                            c.amplitude = amp;
                            let z = c.profile.zones[c.target as usize].params;
                            let f0 = if base.override_params {
                                base.frequency
                            } else {
                                z.frequency_hz
                            };
                            let d0 = if base.override_params {
                                base.damping
                            } else {
                                z.damping_ratio
                            };
                            if f.is_some() || d.is_some() {
                                c.override_params = true;
                                c.frequency = f.unwrap_or(f0);
                                c.damping = d.unwrap_or(d0);
                            }
                            c.validate()?;
                            candidates.push(c);
                        }
                    }
                }
            }
        }
        Ok(Self {
            baseline: base,
            candidates,
            criteria: s.criteria.clone(),
        })
    }
    pub fn json(&self) -> Value {
        json!({"baseline":self.baseline.json(),"candidates":self.candidates.iter().map(Config::json).collect::<Vec<_>>(),"criteria":self.criteria.json()})
    }
    pub fn from_json(v: &Value) -> RenderResult<Self> {
        let baseline = Config::from_saved(&v["baseline"])?;
        let c = v["candidates"]
            .as_array()
            .filter(|v| !v.is_empty() && v.len() <= MAX_CANDIDATES)
            .ok_or("invalid saved candidate count")?;
        let mut candidates = Vec::with_capacity(c.len());
        for x in c {
            candidates.push(Config::from_saved(x)?);
        }
        let criteria = Criteria::parse(&v["criteria"])?;
        Ok(Self {
            baseline,
            candidates,
            criteria,
        })
    }
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Point {
    pub t: f64,
    pub d_mm: f64,
    pub speed: f64,
    pub input: f64,
}
#[derive(Clone, Debug)]
pub(crate) struct Metrics {
    pub peak_mm: f64,
    pub peak_usage: f64,
    pub settle: Option<f64>,
    pub rebound: Option<f64>,
    pub peak_lag_s: Option<f64>,
    pub peak_speed: f64,
    pub solver_p95: f64,
    pub peak_contact_force_n: f64,
    pub peak_contact_pressure_pa: f64,
    pub finite: bool,
    pub limits: bool,
    pub input: bool,
    pub repeat_error: f64,
    pub group_error: f64,
    pub curve: Vec<Point>,
}
impl Metrics {
    pub fn pass(&self, c: &Criteria) -> bool {
        self.finite
            && self.limits
            && self.input
            && self.repeat_error <= 1e-9
            && self.group_error <= 1e-6
            && self.peak_usage <= c.peak_limit_ratio + 1e-6
            && self.settle.is_some_and(|s| s <= c.max_settle_s)
            && self.rebound.is_none_or(|r| r <= c.max_rebound)
            && self.solver_p95 <= c.solver_p95_ms
    }
    pub fn failure_reason(&self, c: &Criteria) -> String {
        let mut v = vec![];
        if !self.finite {
            v.push("finite");
        }
        if !self.limits {
            v.push("solver limit");
        }
        if !self.input {
            v.push("applied input");
        }
        if self.repeat_error > 1e-9 {
            v.push("repeatability");
        }
        if self.group_error > 1e-6 {
            v.push("grouping");
        }
        if self.peak_usage > c.peak_limit_ratio + 1e-6 {
            v.push("peak target");
        }
        if !self.settle.is_some_and(|s| s <= c.max_settle_s) {
            v.push("settling target");
        }
        if self.rebound.is_some_and(|r| r > c.max_rebound) {
            v.push("rebound target");
        }
        if self.solver_p95 > c.solver_p95_ms {
            v.push("CPU budget");
        }
        v.join(", ")
    }
    fn json(&self, c: &Criteria) -> Value {
        json!({"peak_mm":self.peak_mm,"peak_limit_ratio":self.peak_usage,"settling_s":self.settle,"opposite_rebound_ratio":self.rebound,"input_onset_to_peak_s":self.peak_lag_s,"peak_speed_m_s":self.peak_speed,"cpu_step_p95_ms":self.solver_p95,"peak_contact_force_n":self.peak_contact_force_n,"peak_contact_pressure_pa":self.peak_contact_pressure_pa,"finite":self.finite,"limits_ok":self.limits,"input_ok":self.input,"repeat_error_m":self.repeat_error,"group_endpoint_error_m":self.group_error,"pass":self.pass(c),"failure_reason":self.failure_reason(c),"curve":self.curve.iter().map(|p|json!([p.t,p.d_mm,p.speed,p.input])).collect::<Vec<_>>()})
    }
}
#[derive(Clone, Debug)]
pub(crate) struct Row {
    pub config: Config,
    pub metrics: Option<Metrics>,
    pub error: Option<String>,
}
impl Row {
    pub fn pass(&self, c: &Criteria) -> bool {
        self.metrics.as_ref().is_some_and(|m| m.pass(c))
    }
    fn json(&self, c: &Criteria) -> Value {
        json!({"config":self.config.json(),"metrics":self.metrics.as_ref().map(|m|m.json(c)),"error":self.error})
    }
}
fn run_trial(config: Config, cancel: &AtomicBool) -> RenderResult<Option<Trial>> {
    let mut rig = config.prepare_rig()?;
    let mut trial = Trial::new(config, "offline batch BodyRig".into())?;
    while let Some(cmd) = trial.command() {
        if cancel.load(Ordering::Relaxed) {
            return Ok(None);
        }
        let start = Instant::now();
        rig.set_base_acceleration_m_s2(cmd.accel)?;
        rig.set_zone_load(trial.config.target, cmd.load)?;
        rig.advance(DT, cmd.motion)?;
        trial.record(rig.body_metrics(), start.elapsed().as_secs_f64() * 1000.);
    }
    Ok(Some(trial))
}
fn evaluate(config: Config, cancel: &AtomicBool) -> RenderResult<Option<Metrics>> {
    let Some(a) = run_trial(config.clone(), cancel)? else {
        return Ok(None);
    };
    let Some(b) = run_trial(config.clone(), cancel)? else {
        return Ok(None);
    };
    if cancel.load(Ordering::Relaxed) {
        return Ok(None);
    }
    let group = physics_lab::group_error(&config)?;
    if cancel.load(Ordering::Relaxed) {
        return Ok(None);
    }
    let z = config.target as usize;
    let st = a.stats(config.target);
    let finite = physics_lab::all_finite(&a.samples) && physics_lab::all_finite(&b.samples);
    let limits = a.samples.iter().chain(&b.samples).all(|s| {
        s.metrics
            .tissues
            .iter()
            .all(|t| magnitude(t.displacement_m) <= t.limit_m + 1e-6)
    });
    let input = a
        .samples
        .iter()
        .chain(&b.samples)
        .all(|s| physics_lab::sample_input_ok(s, config.target));
    let peak_usage = a
        .samples
        .iter()
        .map(|s| {
            let v = s.metrics.tissues[z];
            magnitude(v.displacement_m) / v.limit_m.max(1e-9)
        })
        .fold(0., f64::max);
    let peak_sample = a.samples.iter().filter(|s| s.t > 0.5).max_by(|a, b| {
        magnitude(a.metrics.tissues[z].displacement_m)
            .total_cmp(&magnitude(b.metrics.tissues[z].displacement_m))
            .then_with(|| b.t.total_cmp(&a.t))
    });
    let peak_lag_s = if st.peak_m > 1e-8 {
        peak_sample.map(|s| s.t - 0.5)
    } else {
        None
    };
    let mut times: Vec<_> = a.samples.iter().map(|s| s.solver_ms).collect();
    times.sort_by(f64::total_cmp);
    let solver_p95 = times[((times.len() as f64 * 0.95).ceil() as usize).saturating_sub(1)];
    let curve = a
        .samples
        .iter()
        .map(|s| {
            let t = s.metrics.tissues[z];
            Point {
                t: s.t,
                d_mm: magnitude(t.displacement_m) * 1000.,
                speed: magnitude(t.velocity_m_s),
                input: magnitude(s.metrics.external_acceleration_m_s2),
            }
        })
        .collect();
    Ok(Some(Metrics {
        peak_mm: st.peak_m * 1000.,
        peak_usage,
        settle: st.settling_s,
        rebound: st.rebound_ratio,
        peak_lag_s,
        peak_speed: st.peak_velocity,
        solver_p95,
        peak_contact_force_n: a
            .samples
            .iter()
            .map(|s| s.metrics.contact_loads[z].force_n)
            .fold(0., f64::max),
        peak_contact_pressure_pa: a
            .samples
            .iter()
            .map(|s| s.metrics.contact_loads[z].pressure_pa)
            .fold(0., f64::max),
        finite,
        limits,
        input,
        repeat_error: physics_lab::trajectory_error(&a, &b),
        group_error: group,
        curve,
    }))
}
fn evaluate_row(c: Config, cancel: &AtomicBool) -> Option<Row> {
    match evaluate(c.clone(), cancel) {
        Ok(Some(m)) => Some(Row {
            config: c,
            metrics: Some(m),
            error: None,
        }),
        Ok(None) => None,
        Err(e) => Some(Row {
            config: c,
            metrics: None,
            error: Some(e.to_string()),
        }),
    }
}
#[derive(Clone, Debug)]
pub(crate) struct Batch {
    pub plan: Plan,
    pub baseline: Option<Row>,
    pub rows: Vec<Row>,
    pub cancelled: bool,
}
impl Batch {
    pub fn json(&self) -> Value {
        json!({"format":VERSION,"scope":"offline BodyRig only; no GPU render or medical validation","plan":self.plan.json(),"baseline":self.baseline.as_ref().map(|r|r.json(&self.plan.criteria)),"rows":self.rows.iter().map(|r|r.json(&self.plan.criteria)).collect::<Vec<_>>(),"cancelled":self.cancelled,"completed":self.rows.len(),"requested":self.plan.candidates.len(),"curve_columns":["time_s","displacement_mm","speed_m_s","input_accel_m_s2"]})
    }
    pub fn write(&self, base: &Path) -> RenderResult<()> {
        use std::fmt::Write;
        let mut csv=String::from("index,profile_id,axis,amplitude_m_s2,frequency_hz,damping_ratio,peak_mm,peak_limit_ratio,relative_peak_pct,settling_s,rebound_ratio,phase_peak_lag_s,cpu_step_p95_ms,peak_contact_force_n,peak_contact_pressure_pa,repeat_error_m,group_endpoint_error_m,pass,error\n");
        let baseline = self.baseline.as_ref().and_then(|b| b.metrics.as_ref());
        for (index, r) in self.baseline.iter().chain(&self.rows).enumerate() {
            let cfg = &r.config;
            let p = cfg.profile.zones[cfg.target as usize].params;
            let f = if cfg.override_params {
                cfg.frequency
            } else {
                p.frequency_hz
            };
            let d = if cfg.override_params {
                cfg.damping
            } else {
                p.damping_ratio
            };
            let pass = r.pass(&self.plan.criteria);
            let m = r.metrics.as_ref();
            let opt = |x: Option<f64>| x.map_or(String::new(), |x| format!("{x:.9}"));
            let relative = match (baseline, m) {
                (Some(a), Some(b)) if a.peak_mm > 1e-9 => Some(b.peak_mm / a.peak_mm * 100.),
                _ => None,
            };
            let err = r
                .error
                .as_deref()
                .map(|s| s.replace('"', "\"\""))
                .unwrap_or_default();
            let fields = [
                index.to_string(),
                cfg.profile.id.clone(),
                format!("{:?}", cfg.axis),
                format!("{:.5}", cfg.amplitude),
                format!("{f:.5}"),
                format!("{d:.5}"),
                opt(m.map(|m| m.peak_mm)),
                opt(m.map(|m| m.peak_usage)),
                opt(relative),
                opt(m.and_then(|m| m.settle)),
                opt(m.and_then(|m| m.rebound)),
                opt(m.and_then(|m| m.peak_lag_s)),
                opt(m.map(|m| m.solver_p95)),
                opt(m.map(|m| m.peak_contact_force_n)),
                opt(m.map(|m| m.peak_contact_pressure_pa)),
                opt(m.map(|m| m.repeat_error)),
                opt(m.map(|m| m.group_error)),
                pass.to_string(),
                format!("\"{err}\""),
            ];
            writeln!(&mut csv, "{}", fields.join(","))?;
        }
        std::fs::write(base.with_extension("csv"), csv)?;
        std::fs::write(
            base.with_extension("json"),
            serde_json::to_string_pretty(&self.json())?,
        )?;
        Ok(())
    }
}
pub(crate) fn run_batch(
    plan: Plan,
    cancel: &AtomicBool,
    mut progress: impl FnMut(Row, bool),
) -> Batch {
    let baseline = evaluate_row(plan.baseline.clone(), cancel);
    if let Some(row) = &baseline {
        progress(row.clone(), true);
    }
    let mut rows = Vec::with_capacity(plan.candidates.len());
    if baseline.is_some() {
        for config in &plan.candidates {
            if cancel.load(Ordering::Relaxed) {
                break;
            }
            let Some(row) = evaluate_row(config.clone(), cancel) else {
                break;
            };
            progress(row.clone(), false);
            rows.push(row);
        }
    }
    let cancelled = cancel.load(Ordering::Relaxed) || rows.len() != plan.candidates.len();
    Batch {
        plan,
        baseline,
        rows,
        cancelled,
    }
}
fn output_base() -> RenderResult<PathBuf> {
    let root = PathBuf::from("artifacts/editor");
    std::fs::create_dir_all(&root)?;
    let stamp = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
    Ok(root.join(format!("sweep-{stamp}")))
}
pub(crate) fn save_batch(batch: &Batch) -> RenderResult<PathBuf> {
    let base = output_base()?;
    batch.write(&base)?;
    Ok(base)
}
pub(crate) fn read_plan(path: &Path) -> RenderResult<Plan> {
    let allowed = std::fs::canonicalize("artifacts/editor")?;
    let path = std::fs::canonicalize(path)?;
    if !path.starts_with(&allowed)
        || path.extension().and_then(|v| v.to_str()) != Some("json")
        || !path
            .file_name()
            .and_then(|n| n.to_str())
            .is_some_and(|n| n.starts_with("sweep-"))
    {
        return Err("replay only accepts own sweep-*.json files under artifacts/editor".into());
    }
    if std::fs::metadata(&path)?.len() > MAX_REPLAY_BYTES {
        return Err("saved sweep exceeds 16 MiB".into());
    }
    let v: Value = serde_json::from_slice(&std::fs::read(path)?)?;
    if v["format"] != VERSION {
        return Err("unsupported saved sweep format".into());
    }
    Plan::from_json(&v["plan"])
}
enum Msg {
    Plan(Box<Plan>),
    Row(Box<Row>, bool),
    Done(bool),
    Error(String),
}
#[derive(Default)]
pub(crate) struct Sweep {
    pub settings: Settings,
    pub plan: Option<Plan>,
    pub baseline: Option<Row>,
    pub rows: Vec<Row>,
    pub selected: usize,
    pub only_pass: bool,
    pub error: Option<String>,
    pub cancelled: bool,
    pub running: bool,
    pub replay_path: String,
    pub preview_ms: Vec<f64>,
    rx: Option<Receiver<Msg>>,
    cancel: Option<Arc<AtomicBool>>,
}
impl Sweep {
    pub fn start(&mut self, base: Config) {
        let s = self.settings.clone();
        self.spawn(move || Plan::build(base, &s));
    }
    pub fn replay(&mut self, path: PathBuf) {
        self.spawn(move || read_plan(&path));
    }
    fn spawn(&mut self, plan: impl FnOnce() -> RenderResult<Plan> + Send + 'static) {
        if self.running {
            return;
        }
        self.plan = None;
        self.baseline = None;
        self.rows.clear();
        self.preview_ms.clear();
        self.selected = 0;
        self.error = None;
        self.cancelled = false;
        self.running = true;
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        self.cancel = Some(cancel.clone());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let plan = match plan() {
                Ok(p) => p,
                Err(e) => {
                    let _ = tx.send(Msg::Error(e.to_string()));
                    return;
                }
            };
            let _ = tx.send(Msg::Plan(Box::new(plan.clone())));
            let result = run_batch(plan, &cancel, |r, b| {
                let _ = tx.send(Msg::Row(Box::new(r), b));
            });
            let _ = tx.send(Msg::Done(result.cancelled));
        });
    }
    pub fn cancel(&mut self) {
        if let Some(c) = &self.cancel {
            c.store(true, Ordering::Relaxed);
        }
    }
    pub fn poll(&mut self) {
        let Some(rx) = &self.rx else {
            return;
        };
        loop {
            let m = match rx.try_recv() {
                Ok(m) => m,
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    if self.running {
                        self.running = false;
                        self.error = Some("Sweep worker disconnected before completion".into());
                    }
                    break;
                }
            };
            match m {
                Msg::Plan(p) => self.plan = Some(*p),
                Msg::Row(r, true) => self.baseline = Some(*r),
                Msg::Row(r, false) => self.rows.push(*r),
                Msg::Done(c) => {
                    self.cancelled = c;
                    self.running = false;
                }
                Msg::Error(e) => {
                    self.error = Some(e);
                    self.running = false;
                }
            }
        }
        if !self.running {
            self.rx = None;
            self.cancel = None;
        }
    }
    pub fn export(&self) -> RenderResult<PathBuf> {
        if self.running {
            return Err("wait for sweep completion or cancel before export".into());
        }
        let p = self.plan.clone().ok_or("No sweep plan")?;
        save_batch(&Batch {
            plan: p,
            baseline: self.baseline.clone(),
            rows: self.rows.clone(),
            cancelled: self.cancelled,
        })
    }
}
impl Drop for Sweep {
    fn drop(&mut self) {
        self.cancel();
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cap_and_irrelevant_axes() {
        let c = Config::default();
        let s = Settings {
            amp_on: true,
            axes_on: true,
            profiles_on: true,
            ..Default::default()
        };
        assert!(Plan::build(c.clone(), &s).is_err());
        let c = Config {
            preset: Preset::Walk,
            ..c
        };
        assert!(Plan::build(
            c,
            &Settings {
                axes_on: true,
                ..Default::default()
            }
        )
        .is_err());
    }
    #[test]
    fn saved_plan_roundtrip_and_validation() {
        let b = Config::default();
        let p = Plan::build(b, &Settings::default()).unwrap();
        assert_eq!(p.candidates.len(), 9);
        let parsed = Plan::from_json(&p.json()).unwrap();
        assert_eq!(parsed.candidates[0].json(), p.candidates[0].json());
        assert_eq!(parsed.baseline.profile.id, p.baseline.profile.id);
    }
    #[test]
    fn actual_small_batch_and_cancel() {
        let c = Config {
            duration_s: 0.1,
            settle_s: 0.5,
            ..Config::default()
        };
        let p = Plan::build(
            c,
            &Settings {
                damping_on: false,
                ..Default::default()
            },
        )
        .unwrap();
        let stop = AtomicBool::new(false);
        let r = run_batch(p.clone(), &stop, |_, _| {});
        assert_eq!(r.rows.len(), 3);
        assert!(r.rows.iter().all(|r| r
            .metrics
            .as_ref()
            .is_some_and(|m| m.finite && m.repeat_error <= 1e-9)));
        let stop_during = AtomicBool::new(false);
        let partial = run_batch(p.clone(), &stop_during, |_, baseline| {
            if !baseline {
                stop_during.store(true, Ordering::Relaxed);
            }
        });
        assert!(partial.cancelled && partial.rows.len() == 1);
        stop.store(true, Ordering::Relaxed);
        let r = run_batch(p, &stop, |_, _| {});
        assert!(r.cancelled && r.rows.is_empty());
    }
}
