//! Deterministic experiment driver over the actual BodyRig. No simulated measurements.
use rabbit_body::{
    AnatomyProfile, BodyEquipment, BodyMetrics, BodyMotion, BodyRig, Detail, TissueZone,
    ZoneIndenter, ZoneLoad, ZonePressure, TISSUE_ZONES,
};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::{
    path::Path,
    sync::mpsc::{self, Receiver},
    time::Instant,
};

pub(crate) const DT: f64 = 1. / 120.;
const PRE_TICKS: usize = 60;
const MIN_SETTLE_TICKS: usize = 30;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Preset {
    Pulse,
    Step,
    Walk,
    Jump,
    Pressure,
    Indenter,
}
impl Preset {
    pub fn label(self) -> &'static str {
        match self {
            Self::Pulse => "Acceleration pulse",
            Self::Step => "Step / release",
            Self::Walk => "Walk / stop",
            Self::Jump => "Jump / landing",
            Self::Pressure => "Local pressure / release",
            Self::Indenter => "Modal indenter / release",
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Axis {
    X,
    Y,
    Z,
}
impl Axis {
    fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CouplingMode {
    Profile,
    Off,
    Authored,
}
#[derive(Clone, Debug)]
pub(crate) struct Config {
    pub pressure_pa: f64,
    pub area_m2: f64,
    pub depth_m: f64,
    pub contact_k: f64,
    pub contact_damping: f64,
    pub pressure_cap: f64,
    pub reverse_direction: bool,
    pub coupling: CouplingMode,
    pub preset: Preset,
    pub axis: Axis,
    pub amplitude: f64,
    pub duration_s: f64,
    pub settle_s: f64,
    pub support: BodyEquipment,
    pub target: TissueZone,
    pub override_params: bool,
    pub frequency: f64,
    pub damping: f64,
    pub detail: Detail,
    pub profile: AnatomyProfile,
    pub chest_scale: f64,
    pub glute_scale: f64,
}
/// Presentation of the solver's documented regional scaling relations. Actual
/// integration always calls the BodyRig setter, never this helper.
pub(crate) fn scaled_default(
    mut p: rabbit_body::TissueParameters,
    z: TissueZone,
    chest: f64,
    glute: f64,
) -> rabbit_body::TissueParameters {
    let s = match z {
        TissueZone::LeftChest | TissueZone::RightChest => chest,
        TissueZone::LeftHip | TissueZone::RightHip => glute,
        _ => 1.,
    };
    p.effective_mass_kg *= s.powi(3);
    p.frequency_hz /= s;
    p.max_displacement_m *= s;
    p
}
impl Default for Config {
    fn default() -> Self {
        Self {
            preset: Preset::Pulse,
            pressure_pa: 4000.,
            area_m2: 0.005,
            depth_m: 0.012,
            contact_k: 400000.,
            contact_damping: 1000.,
            pressure_cap: 12000.,
            reverse_direction: false,
            coupling: CouplingMode::Profile,
            axis: Axis::X,
            amplitude: 12.,
            duration_s: 0.25,
            settle_s: 2.5,
            support: BodyEquipment::Baseline,
            target: TissueZone::LeftChest,
            override_params: false,
            frequency: 3.6,
            damping: 0.42,
            detail: Detail::Far,
            profile: AnatomyProfile::reference(),
            chest_scale: 1.,
            glute_scale: 1.,
        }
    }
}
impl Config {
    pub(crate) fn set_shape(&mut self, s: rabbit_lab::local_asset_full::BodyShape) {
        self.chest_scale = f64::from(s.chest_scale).clamp(0.94, 1.06);
        self.glute_scale = f64::from(s.glute_scale).clamp(0.94, 1.06);
    }
    pub fn select(&mut self, preset: Preset) {
        self.preset = preset;
        self.duration_s = match preset {
            Preset::Pulse => 0.25,
            Preset::Step => 1.0,
            Preset::Walk => 2.0,
            Preset::Jump => 1.2,
            Preset::Pressure | Preset::Indenter => 1.0,
        };
    }
    pub fn validate(&self) -> RenderResult<()> {
        self.profile.validate()?;
        if [self.chest_scale, self.glute_scale]
            .into_iter()
            .any(|v| !(0.94..=1.06).contains(&v))
        {
            return Err("invalid experiment regional shape".into());
        }
        if !(0. ..=12000.).contains(&self.pressure_pa)
            || !(0.0001..=0.02).contains(&self.area_m2)
            || !(0. ..=0.03).contains(&self.depth_m)
            || !(1e4..=2e7).contains(&self.contact_k)
            || !(0. ..=2e4).contains(&self.contact_damping)
            || !(100. ..=12000.).contains(&self.pressure_cap)
        {
            return Err("invalid bounded zone contact parameters".into());
        }

        if !(-30.0..=30.0).contains(&self.amplitude)
            || !(0.1..=3.0).contains(&self.duration_s)
            || !(0.5..=4.0).contains(&self.settle_s)
            || !(2.0..=8.5).contains(&self.frequency)
            || !(0.25..=0.95).contains(&self.damping)
            || self.support == BodyEquipment::Armor
        {
            return Err("invalid bounded Physics Lab parameters".into());
        }
        self.command(PRE_TICKS).load.validate()?;
        Ok(())
    }
    pub(crate) fn from_saved(v: &Value) -> RenderResult<Self> {
        let txt = |k: &str| v[k].as_str().ok_or_else(|| format!("missing string {k}"));
        let num = |k: &str| {
            v[k].as_f64()
                .filter(|n| n.is_finite())
                .ok_or_else(|| format!("missing finite {k}"))
        };
        let optional_num = |k: &str, default: f64| -> RenderResult<f64> {
            match v.get(k) {
                None => Ok(default),
                Some(x) => x
                    .as_f64()
                    .filter(|n| n.is_finite())
                    .ok_or_else(|| format!("invalid saved {k}").into()),
            }
        };
        let preset = match txt("preset")? {
            "Acceleration pulse" => Preset::Pulse,
            "Step / release" => Preset::Step,
            "Walk / stop" => Preset::Walk,
            "Jump / landing" => Preset::Jump,
            "Local pressure / release" => Preset::Pressure,
            "Modal indenter / release" => Preset::Indenter,
            _ => return Err("unknown saved preset".into()),
        };
        let axis = match txt("axis")? {
            "X" => Axis::X,
            "Y" => Axis::Y,
            "Z" => Axis::Z,
            _ => return Err("unknown saved axis".into()),
        };
        let support = match txt("support")? {
            "Baseline" => BodyEquipment::Baseline,
            "Cloth" => BodyEquipment::Cloth,
            _ => return Err("unknown saved support".into()),
        };
        let detail = match txt("detail")? {
            "Far" => Detail::Far,
            "Close" => Detail::Close,
            _ => return Err("unknown saved LOD".into()),
        };
        let target = TISSUE_ZONES
            .into_iter()
            .find(|z| format!("{z:?}") == v["override_zone"].as_str().unwrap_or(""))
            .ok_or("unknown saved target zone")?;
        let profile = AnatomyProfile::from_json(&serde_json::to_string(&v["profile"])?)?;
        if profile.id != txt("profile_id")? {
            return Err("saved profile ID mismatch".into());
        }
        let c = Self {
            preset,
            axis,
            pressure_pa: optional_num("pressure_pa", 4000.)?,
            area_m2: optional_num("area_m2", 0.005)?,
            depth_m: optional_num("depth_m", 0.012)?,
            contact_k: optional_num("contact_k_pa_m", 400000.)?,
            contact_damping: optional_num("contact_damping_pa_s_m", 1000.)?,
            pressure_cap: optional_num("pressure_cap_pa", 12000.)?,
            reverse_direction: v["reverse_direction"].as_bool().unwrap_or(false),
            coupling: match v["coupling_mode"].as_str().unwrap_or("Profile") {
                "Profile" => CouplingMode::Profile,
                "Off" => CouplingMode::Off,
                "Authored" => CouplingMode::Authored,
                _ => return Err("invalid coupling mode".into()),
            },
            amplitude: num("amplitude_m_s2")?,
            duration_s: num("hold_s")?,
            settle_s: num("settle_s")?,
            support,
            target,
            override_params: v["override_enabled"]
                .as_bool()
                .ok_or("missing override flag")?,
            frequency: num("frequency_hz")?,
            damping: num("damping_ratio")?,
            detail,
            profile,
            chest_scale: optional_num("chest_scale", 1.)?,
            glute_scale: optional_num("glute_scale", 1.)?,
        };
        c.validate()?;
        if (num("dt_s")? - DT).abs() > 1e-12
            || (num("pre_roll_s")? - PRE_TICKS as f64 * DT).abs() > 1e-12
            || v["hold_ticks"].as_u64() != Some(c.hold_ticks() as u64)
        {
            return Err("saved fixed-step schedule mismatch".into());
        }
        Ok(c)
    }
    pub fn hold_ticks(&self) -> usize {
        (self.duration_s / DT).round() as usize
    }
    pub fn release_tick(&self) -> usize {
        PRE_TICKS + self.hold_ticks()
    }
    pub fn total_ticks(&self) -> usize {
        self.release_tick() + (self.settle_s / DT).round() as usize
    }
    pub fn command(&self, tick: usize) -> Command {
        let active = (PRE_TICKS..self.release_tick()).contains(&tick);
        let mut accel = [0.; 3];
        let mut load = ZoneLoad::None;
        let mut direction = [0.; 3];
        direction[self.axis.index()] = if self.reverse_direction { -1. } else { 1. };
        let motion = if active {
            match self.preset {
                Preset::Pulse | Preset::Step => {
                    accel[self.axis.index()] = self.amplitude;
                    BodyMotion::Stand
                }
                Preset::Walk => BodyMotion::Walk,
                Preset::Jump => BodyMotion::Jump,
                Preset::Pressure => {
                    load = ZoneLoad::Pressure(ZonePressure {
                        direction_world: direction,
                        pressure_pa: self.pressure_pa,
                        area_m2: self.area_m2,
                    });
                    BodyMotion::Stand
                }
                Preset::Indenter => {
                    load = ZoneLoad::Indenter(ZoneIndenter {
                        direction_world: direction,
                        depth_m: self.depth_m,
                        speed_m_s: 0.,
                        area_m2: self.area_m2,
                        stiffness_pa_per_m: self.contact_k,
                        damping_pa_s_per_m: self.contact_damping,
                        max_pressure_pa: self.pressure_cap,
                    });
                    BodyMotion::Stand
                }
            }
        } else {
            BodyMotion::Stand
        };
        Command {
            accel,
            motion,
            load,
        }
    }
    pub fn json(&self) -> Value {
        json!({"preset":self.preset.label(),"axis":format!("{:?}",self.axis),"amplitude_m_s2":self.amplitude,"hold_ticks":self.hold_ticks(),"hold_s":self.hold_ticks() as f64*DT,"settle_s":(self.total_ticks()-self.release_tick()) as f64*DT,"pre_roll_s":PRE_TICKS as f64*DT,"dt_s":DT,"support":format!("{:?}",self.support),"override_zone":format!("{:?}",self.target),"override_enabled":self.override_params,"frequency_hz":self.frequency,"damping_ratio":self.damping,"detail":format!("{:?}",self.detail),"pressure_pa":self.pressure_pa,"area_m2":self.area_m2,"depth_m":self.depth_m,"contact_k_pa_m":self.contact_k,"contact_damping_pa_s_m":self.contact_damping,"pressure_cap_pa":self.pressure_cap,"reverse_direction":self.reverse_direction,"coupling_mode":format!("{:?}",self.coupling),"runtime_couplings":self.couplings_json(),"profile_id":self.profile.id,"chest_scale":self.chest_scale,"glute_scale":self.glute_scale,"profile":self.profile.to_json().ok().and_then(|s|serde_json::from_str::<Value>(&s).ok()),"effective_target_params":self.target_params_json()})
    }
    pub fn target_params_json(&self) -> Value {
        let z = &self.profile.zones[self.target as usize];
        let mut p = scaled_default(z.params, self.target, self.chest_scale, self.glute_scale);
        if self.override_params {
            p.frequency_hz = self.frequency;
            p.damping_ratio = self.damping;
        }
        json!({"frequency_hz":p.frequency_hz,"damping_ratio":p.damping_ratio,"effective_mass_kg":p.effective_mass_kg,"limit_m":p.max_displacement_m,"support_sensitivity":p.support_sensitivity,"frequency_axis_scale":z.frequency_axis_scale,"base_stiffness_n_m":z.frequency_axis_scale.map(|scale| p.effective_mass_kg*(std::f64::consts::TAU*p.frequency_hz*scale).powi(2))})
    }
    fn coupling_edges(&self) -> RenderResult<Vec<rabbit_body::TissueCoupling>> {
        Ok(match self.coupling {
            CouplingMode::Profile => self.profile.couplings.clone(),
            CouplingMode::Off => vec![],
            CouplingMode::Authored => self.profile.clone().with_default_couplings()?.couplings,
        })
    }
    fn couplings_json(&self) -> Value {
        self.coupling_edges().map(|edges|json!(edges.iter().map(|e|json!({"a":format!("{:?}",e.a),"b":format!("{:?}",e.b),"stiffness_n_m":e.stiffness_n_m,"damping_n_s_m":e.damping_n_s_m})).collect::<Vec<_>>())).unwrap_or(Value::Null)
    }
    pub fn prepare_rig(&self) -> RenderResult<BodyRig> {
        self.validate()?;
        let mut r = BodyRig::with_anatomy(self.detail, self.profile.clone())?;
        r.set_equipment(self.support);
        r.set_regional_tissue_shape(self.chest_scale, self.glute_scale)?;
        if self.coupling != CouplingMode::Profile {
            r.set_couplings(self.coupling_edges()?)?;
        }
        if self.override_params {
            let mut p = r.tissue_parameters(self.target);
            p.frequency_hz = self.frequency;
            p.damping_ratio = self.damping;
            r.set_tissue_parameters(self.target, p)?;
        }
        Ok(r)
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Command {
    pub accel: [f64; 3],
    pub motion: BodyMotion,
    pub load: ZoneLoad,
}
#[derive(Clone, Copy)]
pub(crate) struct Sample {
    pub t: f64,
    pub command: Command,
    pub metrics: BodyMetrics,
    pub solver_ms: f64,
}
#[derive(Clone, Debug)]
pub(crate) struct Event {
    pub t: f64,
    pub label: &'static str,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum State {
    Running,
    Finished,
    Cancelled,
}
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ZoneStats {
    pub peak_m: f64,
    pub peak_velocity: f64,
    pub release_peak_m: f64,
    pub rebound_ratio: Option<f64>,
    pub settling_s: Option<f64>,
    pub limit_samples: usize,
    pub threshold_m: f64,
}
pub(crate) fn magnitude(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
pub(crate) struct Trial {
    pub config: Config,
    pub state: State,
    pub samples: Vec<Sample>,
    pub events: Vec<Event>,
    pub asset: String,
    prev_contact: bool,
    saw_air: bool,
}
impl Trial {
    pub fn new(config: Config, asset: String) -> RenderResult<Self> {
        config.validate()?;
        let n = config.total_ticks();
        Ok(Self {
            config,
            state: State::Running,
            samples: Vec::with_capacity(n),
            events: vec![Event {
                t: 0.,
                label: "START",
            }],
            asset,
            prev_contact: true,
            saw_air: false,
        })
    }
    pub fn active(&self) -> bool {
        self.state == State::Running
    }
    pub fn command(&self) -> Option<Command> {
        self.active()
            .then(|| self.config.command(self.samples.len()))
    }
    pub fn record(&mut self, metrics: BodyMetrics, solver_ms: f64) {
        if !self.active() {
            return;
        }
        let tick = self.samples.len();
        let c = self.config.command(tick);
        let t = (tick + 1) as f64 * DT;
        if tick == PRE_TICKS {
            self.events.push(Event {
                t: tick as f64 * DT,
                label: "INPUT ON",
            });
        }
        if tick == self.config.release_tick() {
            self.events.push(Event {
                t: tick as f64 * DT,
                label: "RELEASE",
            });
        }
        let contact = metrics.floor_contact.iter().any(|&v| v);
        if !contact && self.prev_contact {
            self.saw_air = true;
            self.events.push(Event {
                t,
                label: "AIRBORNE",
            });
        }
        if contact && !self.prev_contact && self.saw_air {
            self.events.push(Event {
                t,
                label: "LANDING",
            });
            self.saw_air = false;
        }
        self.prev_contact = contact;
        self.samples.push(Sample {
            t,
            command: c,
            metrics,
            solver_ms,
        });
        if self.samples.len() >= self.config.total_ticks() {
            self.state = State::Finished;
            self.events.push(Event { t, label: "END" });
        }
    }
    pub fn cancel(&mut self) {
        if self.active() {
            self.state = State::Cancelled;
            self.events.push(Event {
                t: self.elapsed(),
                label: "CANCEL",
            });
        }
    }
    pub fn elapsed(&self) -> f64 {
        self.samples.last().map_or(0., |s| s.t)
    }
    pub fn stats(&self, zone: TissueZone) -> ZoneStats {
        zone_stats(&self.samples, &self.config, zone)
    }
    pub fn json(&self) -> Value {
        let zones=TISSUE_ZONES.iter().map(|&z|{let s=self.stats(z);json!({"zone":format!("{z:?}"),"peak_displacement_m":s.peak_m,"peak_velocity_m_s":s.peak_velocity,"release_peak_m":s.release_peak_m,"opposite_rebound_ratio":s.rebound_ratio,"settling_after_release_s":s.settling_s,"settling_threshold_m":s.threshold_m,"near_limit_samples":s.limit_samples})}).collect::<Vec<_>>();
        json!({"asset":self.asset,"config":self.config.json(),"state":format!("{:?}",self.state),"sample_count":self.samples.len(),"elapsed_s":self.elapsed(),"events":self.events.iter().map(|e|json!({"t_s":e.t,"label":e.label})).collect::<Vec<_>>(),"zones":zones,"finite":all_finite(&self.samples),"envelope_proxy_max_error":self.samples.iter().map(|s|s.metrics.max_envelope_volume_error).fold(0.,f64::max),"contact_peak_pressure_pa":self.samples.iter().map(|s|s.metrics.contact_loads[self.config.target as usize].pressure_pa).fold(0.,f64::max),"contact_peak_force_n":self.samples.iter().map(|s|s.metrics.contact_loads[self.config.target as usize].force_n).fold(0.,f64::max),"contact_peak_indentation_m":self.samples.iter().map(|s|s.metrics.contact_loads[self.config.target as usize].indentation_m).fold(0.,f64::max),"contact_saturated_samples":self.samples.iter().filter(|s|s.metrics.contact_loads[self.config.target as usize].saturated).count(),"network_max_coupling_energy_j":self.samples.iter().map(|s|s.metrics.coupling_energy_j).fold(0.,f64::max),"network_residual_max_n_s":self.samples.iter().map(|s|s.metrics.network_linear_residual_n_s).fold(0.,f64::max),"contact_active_set_all_converged":self.samples.iter().all(|s|s.metrics.contact_active_set_converged)})
    }
    pub fn write(&self, base: &Path) -> RenderResult<()> {
        let mut csv=String::from("profile_id,t_s,dt_s,motion,ax_m_s2,ay_m_s2,az_m_s2,root_ax_m_s2,root_ay_m_s2,root_az_m_s2,contact_left,contact_right,zone,dx_m,dy_m,dz_m,vx_m_s,vy_m_s,vz_m_s,limit_m,energy_j,solver_ms,proxy_envelope_error,contact_force_n,contact_pressure_pa,indentation_m,penetration_m,contact_active,contact_saturated,coupling_energy_j,network_residual_n_s,active_set_converged\n");
        use std::fmt::Write;
        for s in &self.samples {
            let a = s.metrics.external_acceleration_m_s2;
            let r = s.metrics.root_acceleration_m_s2;
            for z in TISSUE_ZONES {
                let m = s.metrics.tissues[z as usize];
                writeln!(&mut csv,"{},{:.6},{:.8},{:?},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{},{},{:?},{:.8},{:.8},{:.8},{:.8},{:.8},{:.8},{:.8},{:.8},{:.5},{:.8},{:.8},{:.8},{:.8},{:.8},{},{},{:.8},{:.8},{}",self.config.profile.id,s.t,DT,s.command.motion,a[0],a[1],a[2],r[0],r[1],r[2],s.metrics.floor_contact[0] as u8,s.metrics.floor_contact[1] as u8,z,m.displacement_m[0],m.displacement_m[1],m.displacement_m[2],m.velocity_m_s[0],m.velocity_m_s[1],m.velocity_m_s[2],m.limit_m,m.energy_j,s.solver_ms,s.metrics.max_envelope_volume_error,s.metrics.contact_loads[z as usize].force_n,s.metrics.contact_loads[z as usize].pressure_pa,s.metrics.contact_loads[z as usize].indentation_m,s.metrics.contact_loads[z as usize].penetration_m,s.metrics.contact_loads[z as usize].active as u8,s.metrics.contact_loads[z as usize].saturated as u8,s.metrics.coupling_energy_j,s.metrics.network_linear_residual_n_s,s.metrics.contact_active_set_converged as u8)?;
            }
        }
        std::fs::write(base.with_extension("csv"), csv)?;
        std::fs::write(
            base.with_extension("json"),
            serde_json::to_string_pretty(&self.json())?,
        )?;
        Ok(())
    }
}
fn zone_stats(samples: &[Sample], config: &Config, zone: TissueZone) -> ZoneStats {
    let i = zone as usize;
    let mut stats = ZoneStats::default();
    let mut active_signed = 0f64;
    let mut opposite = 0f64;
    let release = config.release_tick();
    for (n, s) in samples.iter().enumerate() {
        let v = s.metrics.tissues[i];
        let d = magnitude(v.displacement_m);
        stats.peak_m = stats.peak_m.max(d);
        stats.peak_velocity = stats.peak_velocity.max(magnitude(v.velocity_m_s));
        if v.limit_m > 0. && d >= v.limit_m * 0.99 {
            stats.limit_samples += 1;
        }
        let signed = v.displacement_m[config.axis.index()];
        if (PRE_TICKS..release).contains(&n) && signed.abs() > active_signed.abs() {
            active_signed = signed;
        }
        if n >= release {
            stats.release_peak_m = stats.release_peak_m.max(d);
            if active_signed * signed < 0. {
                opposite = opposite.max(signed.abs());
            }
        }
    }
    if matches!(config.preset, Preset::Pulse | Preset::Step) && active_signed.abs() > 1e-8 {
        stats.rebound_ratio = Some(opposite / active_signed.abs());
    }
    stats.threshold_m = (stats.peak_m * 0.02).max(0.0001);
    if samples.len() >= release + MIN_SETTLE_TICKS {
        let recovery = &samples[release..];
        let last_bad = recovery.iter().rposition(|s| {
            magnitude(s.metrics.tissues[i].displacement_m) > stats.threshold_m
                || magnitude(s.metrics.tissues[i].velocity_m_s) > 0.005
        });
        let first_good = last_bad.map_or(0, |v| v + 1);
        if recovery.len().saturating_sub(first_good) >= MIN_SETTLE_TICKS {
            stats.settling_s = Some((first_good + 1) as f64 * DT);
        }
    }
    stats
}
pub(crate) fn sample_input_ok(s: &Sample, target: TissueZone) -> bool {
    let c = s.metrics.contact_loads[target as usize];
    let contact_ok = match s.command.load {
        ZoneLoad::None => !c.active && c.force_n.abs() <= 1e-8,
        ZoneLoad::Pressure(p) => {
            (c.pressure_pa - p.pressure_pa).abs() <= 1e-6
                && (c.force_n - p.pressure_pa * p.area_m2).abs() <= 1e-6
        }
        ZoneLoad::Traction(p) => {
            (c.force_n - p.force_n).abs() <= 1e-6
                && (c.pressure_pa - p.force_n / p.area_m2).abs() <= 1e-6
        }
        ZoneLoad::Indenter(p) => c.pressure_pa >= 0. && c.pressure_pa <= p.max_pressure_pa + 1e-6,
    };
    s.metrics.external_acceleration_m_s2 == s.command.accel
        && contact_ok
        && s.metrics.contact_active_set_converged
}
pub(crate) fn all_finite(samples: &[Sample]) -> bool {
    samples.iter().all(|s| {
        s.solver_ms.is_finite()
            && s.metrics.max_envelope_volume_error.is_finite()
            && s.metrics.network_energy_j.is_finite()
            && s.metrics.network_linear_residual_n_s.is_finite()
            && s.metrics.contact_loads.iter().all(|c| {
                [c.force_n, c.pressure_pa, c.indentation_m, c.penetration_m]
                    .iter()
                    .all(|v| v.is_finite())
            })
            && s.metrics.tissues.iter().all(|t| {
                t.displacement_m
                    .iter()
                    .chain(t.velocity_m_s.iter())
                    .chain([&t.limit_m, &t.energy_j])
                    .all(|v| v.is_finite())
            })
    })
}
fn run(config: Config) -> RenderResult<Trial> {
    let mut rig = config.prepare_rig()?;
    let mut trial = Trial::new(config, "headless BodyRig".into())?;
    while let Some(cmd) = trial.command() {
        let start = Instant::now();
        rig.set_base_acceleration_m_s2(cmd.accel)?;
        rig.set_zone_load(trial.config.target, cmd.load)?;
        if rig.zone_load(trial.config.target) != cmd.load {
            return Err("zone load command mismatch".into());
        }
        rig.advance(DT, cmd.motion)?;
        trial.record(rig.body_metrics(), start.elapsed().as_secs_f64() * 1000.);
    }
    Ok(trial)
}
pub(crate) fn trajectory_error(a: &Trial, b: &Trial) -> f64 {
    if a.samples.len() != b.samples.len() {
        return f64::INFINITY;
    }
    a.samples
        .iter()
        .zip(&b.samples)
        .flat_map(|(a, b)| a.metrics.tissues.iter().zip(&b.metrics.tissues))
        .map(|(a, b)| {
            magnitude(std::array::from_fn(|i| {
                a.displacement_m[i] - b.displacement_m[i]
            }))
        })
        .fold(0., f64::max)
}
/// Compare end state under grouped external calls, preserving exact input phase boundaries.
fn endpoint(config: &Config, chunk: usize) -> RenderResult<BodyMetrics> {
    let mut r = config.prepare_rig()?;
    let mut t = 0;
    while t < config.total_ticks() {
        let end = if t < PRE_TICKS {
            PRE_TICKS
        } else if t < config.release_tick() {
            config.release_tick()
        } else {
            config.total_ticks()
        };
        let n = chunk.min(end - t);
        let cmd = config.command(t);
        r.set_base_acceleration_m_s2(cmd.accel)?;
        r.set_zone_load(config.target, cmd.load)?;
        r.advance(DT * n as f64, cmd.motion)?;
        t += n;
    }
    Ok(r.body_metrics())
}
#[derive(Clone, Debug)]
pub(crate) struct Comparison {
    pub baseline: ZoneStats,
    pub supported: ZoneStats,
    pub repeat_error_m: f64,
    pub frame_error_m: f64,
    pub finite: bool,
    pub limits_ok: bool,
    pub input_ok: bool,
    pub config: Config,
    pub baseline_events: Vec<Event>,
    pub supported_events: Vec<Event>,
}
impl Comparison {
    pub fn passed(&self) -> bool {
        self.finite
            && self.input_ok
            && self.limits_ok
            && self.repeat_error_m <= 1e-9
            && self.frame_error_m <= 1e-6
            && self.baseline.settling_s.is_some()
            && self.supported.settling_s.is_some()
    }
    pub fn json(&self) -> Value {
        json!({"all_checks_pass":self.passed(),"config":self.config.json(),"baseline_peak_m":self.baseline.peak_m,"supported_peak_m":self.supported.peak_m,"baseline_settling_s":self.baseline.settling_s,"supported_settling_s":self.supported.settling_s,"repeat_max_error_m":self.repeat_error_m,"frame_group_endpoint_error_m":self.frame_error_m,"finite":self.finite,"limits_ok":self.limits_ok,"input_ok":self.input_ok,"baseline_events":self.baseline_events.iter().map(|e|json!({"t_s":e.t,"label":e.label})).collect::<Vec<_>>(),"supported_events":self.supported_events.iter().map(|e|json!({"t_s":e.t,"label":e.label})).collect::<Vec<_>>(),"settling_pass":self.baseline.settling_s.is_some() && self.supported.settling_s.is_some(),"repeat_pass":self.repeat_error_m<=1e-9,"frame_invariance_pass":self.frame_error_m<=1e-6,"thresholds":{"repeat_m":1e-9,"group_endpoint_m":1e-6,"limit_tolerance_m":1e-6}})
    }
}
pub(crate) fn compare(mut config: Config) -> RenderResult<Comparison> {
    config.support = BodyEquipment::Baseline;
    let a = run(config.clone())?;
    let repeat = run(config.clone())?;
    let mut cloth = config.clone();
    cloth.support = BodyEquipment::Cloth;
    let b = run(cloth)?;
    let ref_m = endpoint(&config, 1)?;
    let mut group_error = 0f64;
    for n in [2, 4] {
        let m = endpoint(&config, n)?;
        for (a, b) in ref_m.tissues.iter().zip(m.tissues) {
            group_error = group_error.max(magnitude(std::array::from_fn(|i| {
                a.displacement_m[i] - b.displacement_m[i]
            })));
        }
    }
    let finite = all_finite(&a.samples) && all_finite(&b.samples) && all_finite(&repeat.samples);
    let limits_ok = a.samples.iter().chain(&b.samples).all(|s| {
        s.metrics
            .tissues
            .iter()
            .all(|t| magnitude(t.displacement_m) <= t.limit_m + 1e-6)
    });
    let input_ok = a
        .samples
        .iter()
        .chain(&b.samples)
        .all(|s| sample_input_ok(s, config.target));
    Ok(Comparison {
        baseline: a.stats(config.target),
        supported: b.stats(config.target),
        repeat_error_m: trajectory_error(&a, &repeat),
        frame_error_m: group_error,
        finite,
        limits_ok,
        input_ok,
        config,
        baseline_events: a.events.clone(),
        supported_events: b.events.clone(),
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ProfileChoice {
    Selected,
    Reference,
    Compact,
    Cc0Model,
    LocalAssetModel,
}
impl ProfileChoice {
    pub const ALL: [Self; 5] = [
        Self::Selected,
        Self::Reference,
        Self::Compact,
        Self::Cc0Model,
        Self::LocalAssetModel,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Self::Selected => "Selected model binding",
            Self::Reference => "Authored reference adult",
            Self::Compact => "Authored compact adult",
            Self::Cc0Model => "CC0 Human / envelope",
            Self::LocalAssetModel => "LocalAsset / aligned derivative",
        }
    }
    pub fn parse(s: &str) -> RenderResult<Self> {
        Ok(match s {
            "selected" => Self::Selected,
            "reference" => Self::Reference,
            "compact" => Self::Compact,
            "cc0" => Self::Cc0Model,
            "local_asset" => Self::LocalAssetModel,
            _ => {
                return Err(
                    "profile must be selected, reference, compact, cc0 or local_asset".into(),
                )
            }
        })
    }
    pub fn resolve(self, selected: &AnatomyProfile) -> RenderResult<AnatomyProfile> {
        let p = match self {
            Self::Selected => selected.clone(),
            Self::Reference => AnatomyProfile::reference(),
            Self::Compact => AnatomyProfile::compact_adult(),
            Self::Cc0Model => rabbit_lab::model_binding::cc0_model()?.anatomy_profile()?,
            Self::LocalAssetModel => {
                rabbit_lab::model_binding::local_asset_model()?.anatomy_profile()?
            }
        };
        p.validate()?;
        Ok(p)
    }
}
pub(crate) struct ProfileComparison {
    pub a: Trial,
    pub b: Trial,
    pub label_a: String,
    pub label_b: String,
    pub same_profile: bool,
    pub same_input: bool,
    pub finite: bool,
    pub limits_ok: bool,
    pub repeat_a_m: f64,
    pub repeat_b_m: f64,
    pub group_a_m: f64,
    pub group_b_m: f64,
    pub same_descriptor_error_m: Option<f64>,
}
impl ProfileComparison {
    pub fn passed(&self) -> bool {
        self.same_input
            && self.finite
            && self.limits_ok
            && self.repeat_a_m <= 1e-9
            && self.repeat_b_m <= 1e-9
            && self.group_a_m <= 1e-6
            && self.group_b_m <= 1e-6
            && self.same_descriptor_error_m.is_none_or(|v| v <= 1e-9)
    }
    pub fn zone_delta(&self, z: TissueZone) -> f64 {
        let i = z as usize;
        self.a
            .samples
            .iter()
            .zip(&self.b.samples)
            .map(|(a, b)| {
                magnitude(std::array::from_fn(|k| {
                    a.metrics.tissues[i].displacement_m[k] - b.metrics.tissues[i].displacement_m[k]
                }))
            })
            .fold(0., f64::max)
    }
    pub fn json(&self) -> Value {
        json!({"comparison_kind":"same_input_profiles_not_support","label_a":self.label_a,"label_b":self.label_b,"same_profile_descriptor":self.same_profile,"same_fixed_input_and_support":self.same_input,"finite":self.finite,"limits_ok":self.limits_ok,"repeat_a_max_error_m":self.repeat_a_m,"repeat_b_max_error_m":self.repeat_b_m,"frame_group_a_error_m":self.group_a_m,"frame_group_b_error_m":self.group_b_m,"same_descriptor_equivalence_m":self.same_descriptor_error_m,"all_numerical_checks_pass":self.passed(),"profile_a_trial":self.a.json(),"profile_b_trial":self.b.json(),"max_world_displacement_vector_difference_m":TISSUE_ZONES.map(|z|json!({"zone":format!("{z:?}"),"difference_m":self.zone_delta(z)}))})
    }
    pub fn write(&self, base: &Path) -> RenderResult<()> {
        let stem = base.to_string_lossy();
        self.a.write(Path::new(&format!("{stem}-profile-a")))?;
        self.b.write(Path::new(&format!("{stem}-profile-b")))?;
        std::fs::write(
            format!("{stem}-profile-comparison.json"),
            serde_json::to_string_pretty(&self.json())?,
        )?;
        Ok(())
    }
}
pub(crate) fn group_error(config: &Config) -> RenderResult<f64> {
    let base = endpoint(config, 1)?;
    let mut error = 0f64;
    for n in [2, 4] {
        let grouped = endpoint(config, n)?;
        for (a, b) in base.tissues.iter().zip(grouped.tissues) {
            error = error.max(magnitude(std::array::from_fn(|i| {
                a.displacement_m[i] - b.displacement_m[i]
            })));
        }
    }
    Ok(error)
}
pub(crate) fn compare_profiles(
    config: Config,
    a: ProfileChoice,
    b: ProfileChoice,
) -> RenderResult<ProfileComparison> {
    let selected = config.profile.clone();
    let pa = a.resolve(&selected)?;
    let pb = b.resolve(&selected)?;
    let same_profile = pa.to_json()? == pb.to_json()?;
    let mut ca = config.clone();
    ca.profile = pa;
    let mut cb = config;
    cb.profile = pb;
    let tr_a = run(ca.clone())?;
    let tr_b = run(cb.clone())?;
    let group_a_m = group_error(&ca)?;
    let group_b_m = group_error(&cb)?;
    let ra = run(ca)?;
    let rb = run(cb)?;
    let same_input = tr_a.samples.len() == tr_b.samples.len()
        && tr_a.samples.iter().zip(&tr_b.samples).all(|(a, b)| {
            a.command.accel == b.command.accel
                && a.command.motion == b.command.motion
                && a.command.load == b.command.load
                && sample_input_ok(a, tr_a.config.target)
                && sample_input_ok(b, tr_b.config.target)
        });
    let finite = [&tr_a, &tr_b, &ra, &rb]
        .iter()
        .all(|t| all_finite(&t.samples));
    let limits_ok = [&tr_a, &tr_b].iter().all(|t| {
        t.samples.iter().all(|s| {
            s.metrics
                .tissues
                .iter()
                .all(|v| magnitude(v.displacement_m) <= v.limit_m + 1e-6)
        })
    });
    let repeat_a_m = trajectory_error(&tr_a, &ra);
    let repeat_b_m = trajectory_error(&tr_b, &rb);
    let same_descriptor_error_m = same_profile.then(|| trajectory_error(&tr_a, &tr_b));
    Ok(ProfileComparison {
        a: tr_a,
        b: tr_b,
        label_a: a.label().into(),
        label_b: b.label().into(),
        same_profile,
        same_input,
        finite,
        limits_ok,
        repeat_a_m,
        repeat_b_m,
        group_a_m,
        group_b_m,
        same_descriptor_error_m,
    })
}
pub(crate) struct Lab {
    pub config: Config,
    pub trial: Option<Trial>,
    pub comparison: Option<Comparison>,
    pub worker: Option<Receiver<Result<Comparison, String>>>,
    pub error: Option<String>,
    pub reference: Option<Sample>,
    pub plots: [TissueZone; 3],
    pub result_tab: u8,
    pub profile_a: ProfileChoice,
    pub profile_b: ProfileChoice,
    pub profile_comparison: Option<ProfileComparison>,
    pub profile_worker: Option<Receiver<Result<ProfileComparison, String>>>,
}
impl Default for Lab {
    fn default() -> Self {
        Self {
            config: Config::default(),
            trial: None,
            comparison: None,
            worker: None,
            error: None,
            reference: None,
            result_tab: 0,
            profile_a: ProfileChoice::Reference,
            profile_b: ProfileChoice::Compact,
            profile_comparison: None,
            profile_worker: None,
            plots: [
                TissueZone::LeftChest,
                TissueZone::RightChest,
                TissueZone::LeftHip,
            ],
        }
    }
}
impl Lab {
    pub fn active(&self) -> bool {
        self.trial.as_ref().is_some_and(Trial::active)
    }
    pub fn command(&self) -> Option<Command> {
        self.trial.as_ref().and_then(Trial::command)
    }
    pub fn cancel(&mut self) {
        if let Some(t) = &mut self.trial {
            t.cancel();
        }
    }
    pub fn start_compare(&mut self) {
        if self.worker.is_some() {
            return;
        }
        let config = self.config.clone();
        let (tx, rx) = mpsc::channel();
        self.worker = Some(rx);
        self.comparison = None;
        self.error = None;
        std::thread::spawn(move || {
            let _ = tx.send(compare(config).map_err(|e| e.to_string()));
        });
    }
    pub fn start_profile_compare(&mut self) {
        if self.profile_worker.is_some() {
            return;
        }
        let config = self.config.clone();
        let (a, b) = (self.profile_a, self.profile_b);
        let (tx, rx) = mpsc::channel();
        self.profile_worker = Some(rx);
        self.profile_comparison = None;
        self.error = None;
        std::thread::spawn(move || {
            let _ = tx.send(compare_profiles(config, a, b).map_err(|e| e.to_string()));
        });
    }
    pub fn poll(&mut self) {
        if let Some(rx) = &self.profile_worker {
            match rx.try_recv() {
                Ok(r) => {
                    self.profile_worker = None;
                    match r {
                        Ok(c) => self.profile_comparison = Some(c),
                        Err(e) => self.error = Some(e),
                    }
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.profile_worker = None;
                    self.error = Some("Profile comparison worker disconnected".into());
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if let Some(rx) = &self.worker {
            match rx.try_recv() {
                Ok(r) => {
                    self.worker = None;
                    match r {
                        Ok(c) => self.comparison = Some(c),
                        Err(e) => self.error = Some(e),
                    }
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.worker = None;
                    self.error = Some("Comparison worker disconnected".into());
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn phase_ticks_are_exact() {
        let c = Config::default();
        assert_eq!(c.command(PRE_TICKS - 1).accel, [0.; 3]);
        assert_eq!(c.command(PRE_TICKS).accel, [12., 0., 0.]);
        assert_eq!(c.command(c.release_tick()).accel, [0.; 3]);
    }
    #[test]
    fn actual_jump_contact_events() {
        let c = Config {
            preset: Preset::Jump,
            duration_s: 1.2,
            settle_s: 0.5,
            ..Config::default()
        };
        let r = run(c).unwrap();
        assert!(r.events.iter().any(|e| e.label == "AIRBORNE"));
        assert!(r.events.iter().any(|e| e.label == "LANDING"));
    }
    #[test]
    fn profile_ab_same_input_distinct() {
        let c = Config {
            duration_s: 0.1,
            settle_s: 0.5,
            ..Config::default()
        };
        let r = compare_profiles(c, ProfileChoice::Reference, ProfileChoice::Compact).unwrap();
        assert!(r.passed());
        assert!(!r.same_profile);
        assert_ne!(r.a.config.profile.id, r.b.config.profile.id);
        assert!(r.zone_delta(TissueZone::LeftChest).is_finite());
    }
    #[test]
    fn shared_profile_equivalence() {
        let c = Config {
            duration_s: 0.1,
            settle_s: 0.5,
            ..Config::default()
        };
        let r = compare_profiles(c, ProfileChoice::Reference, ProfileChoice::Reference).unwrap();
        assert!(r.passed());
        assert_eq!(r.same_descriptor_error_m, Some(0.));
    }
    #[test]
    fn actual_pressure_and_coupling() {
        let c = Config {
            preset: Preset::Pressure,
            duration_s: 0.2,
            settle_s: 0.5,
            coupling: CouplingMode::Authored,
            ..Config::default()
        };
        let r = run(c).unwrap();
        let target = r.config.target as usize;
        let peak = r
            .samples
            .iter()
            .map(|s| s.metrics.contact_loads[target].force_n)
            .fold(0., f64::max);
        assert!((peak - 20.).abs() < 1e-6);
        assert!(r
            .samples
            .iter()
            .all(|s| sample_input_ok(s, r.config.target)));
        assert!(r.samples.iter().any(|s| s.metrics.coupling_energy_j > 0.));
        assert_eq!(
            r.samples.last().unwrap().metrics.contact_loads[target].force_n,
            0.
        );
    }
    #[test]
    fn actual_indenter_bounded() {
        let c = Config {
            preset: Preset::Indenter,
            duration_s: 0.2,
            settle_s: 0.5,
            depth_m: 0.012,
            ..Config::default()
        };
        let r = run(c).unwrap();
        let target = r.config.target as usize;
        assert!(r
            .samples
            .iter()
            .any(|s| s.metrics.contact_loads[target].pressure_pa > 0.));
        assert!(r
            .samples
            .iter()
            .all(|s| s.metrics.contact_loads[target].pressure_pa <= r.config.pressure_cap + 1e-6));
        assert!(r
            .samples
            .iter()
            .all(|s| sample_input_ok(s, r.config.target)));
    }
    #[test]
    fn invalid_bounds() {
        let c = Config {
            amplitude: 61.,
            ..Config::default()
        };
        assert!(c.validate().is_err());
    }
    #[test]
    fn actual_solver_repeat_and_group() {
        let c = Config {
            duration_s: 0.1,
            settle_s: 0.5,
            ..Config::default()
        };
        let r = compare(c).unwrap();
        assert!(r.finite && r.input_ok && r.limits_ok);
        assert!(r.repeat_error_m <= 1e-9);
        assert!(r.frame_error_m <= 1e-6);
    }
    #[test]
    fn actual_trial_has_release_and_samples() {
        let c = Config {
            duration_s: 0.1,
            settle_s: 0.5,
            ..Config::default()
        };
        let n = c.total_ticks();
        let r = run(c).unwrap();
        assert_eq!(r.samples.len(), n);
        assert_eq!(r.state, State::Finished);
        assert!(r.events.iter().any(|e| e.label == "RELEASE"));
        assert!(r.stats(TissueZone::LeftChest).peak_m > 0.);
    }
}
