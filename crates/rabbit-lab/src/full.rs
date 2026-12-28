use crate::{
    knight::KnightVisual,
    lab::{ms, summary},
};
use rabbit_body::{BodyEquipment, BodyMotion, BodyRig, Detail};
use rabbit_contracts::SurfaceSource;
use rabbit_render::{BoundSurface, Camera, Dielectric, OffscreenRenderer, RenderResult};
use serde_json::{json, Value};
use std::{
    path::{Path, PathBuf},
    time::Instant,
};

#[derive(Clone, Debug)]
pub struct FullParams {
    pub width: u32,
    pub height: u32,
    pub detail: Detail,
    pub motion: BodyMotion,
    pub equipment: BodyEquipment,
    pub skin_diffusion: bool,
    pub shadows: bool,
    pub diagnostic: bool,
    pub pose_correctives: bool,
    pub external_accel_m_s2: [f64; 3],
}
impl Default for FullParams {
    fn default() -> Self {
        Self {
            width: 1280,
            height: 720,
            detail: Detail::Close,
            motion: BodyMotion::Walk,
            equipment: BodyEquipment::Baseline,
            skin_diffusion: true,
            shadows: true,
            diagnostic: false,
            pose_correctives: false,
            external_accel_m_s2: [0.; 3],
        }
    }
}
pub fn motion_name(m: BodyMotion) -> &'static str {
    match m {
        BodyMotion::Stand => "stand",
        BodyMotion::Walk => "walk",
        BodyMotion::Jump => "jump",
        BodyMotion::BarbellSquat => "squat",
    }
}
pub fn equipment_name(m: BodyEquipment) -> &'static str {
    match m {
        BodyEquipment::Baseline => "baseline",
        BodyEquipment::Cloth => "cloth",
        BodyEquipment::Armor => "armor",
    }
}
impl FullParams {
    pub fn json(&self) -> Value {
        json!({"width":self.width,"height":self.height,"detail":if self.detail==Detail::Close{"close"}else{"far"},"motion":motion_name(self.motion),"equipment":equipment_name(self.equipment),"skin_diffusion":self.skin_diffusion,"shadows":self.shadows,"diagnostic":self.diagnostic,"pose_correctives":self.pose_correctives,"external_accel_m_s2":self.external_accel_m_s2})
    }
    pub fn update(&self, v: &Value) -> RenderResult<Self> {
        let mut p = self.clone();
        for (k, v) in v.as_object().ok_or("parameters must be an object")? {
            match k.as_str() {
                "width" | "height" => {
                    let n = v
                        .as_u64()
                        .filter(|n| (64..=2160).contains(n))
                        .ok_or("width/height: integer 64..2160")?
                        as u32;
                    if k == "width" {
                        p.width = n
                    } else {
                        p.height = n
                    }
                }
                "detail" => {
                    p.detail = match v.as_str() {
                        Some("close") => Detail::Close,
                        Some("far") => Detail::Far,
                        _ => return Err("detail: close or far".into()),
                    }
                }
                "motion" => {
                    p.motion = match v.as_str() {
                        Some("stand") => BodyMotion::Stand,
                        Some("walk") => BodyMotion::Walk,
                        Some("jump") => BodyMotion::Jump,
                        Some("squat" | "barbell-squat") => BodyMotion::BarbellSquat,
                        _ => return Err("motion: stand, walk or jump".into()),
                    }
                }
                "equipment" => {
                    p.equipment = match v.as_str() {
                        Some("baseline") => BodyEquipment::Baseline,
                        Some("cloth") => BodyEquipment::Cloth,
                        Some("armor") => BodyEquipment::Armor,
                        _ => return Err("equipment: baseline, cloth or armor".into()),
                    }
                }
                "external_accel_m_s2" => {
                    let a = v
                        .as_array()
                        .filter(|a| a.len() == 3)
                        .ok_or("external acceleration must have 3 components")?;
                    let a = [
                        a[0].as_f64().ok_or("expected number")?,
                        a[1].as_f64().ok_or("expected number")?,
                        a[2].as_f64().ok_or("expected number")?,
                    ];
                    if !a.iter().all(|v| v.is_finite())
                        || a.iter().map(|x| x * x).sum::<f64>() > 3600.
                    {
                        return Err("external acceleration norm must be <=60 m/s²".into());
                    }
                    p.external_accel_m_s2 = a;
                }
                "pose_correctives" => {
                    p.pose_correctives = v.as_bool().ok_or("pose_correctives: boolean")?
                }
                "diagnostic" => p.diagnostic = v.as_bool().ok_or("diagnostic: boolean")?,
                "shadows" => p.shadows = v.as_bool().ok_or("shadows: boolean")?,
                "skin_diffusion" => {
                    p.skin_diffusion = v.as_bool().ok_or("skin_diffusion: boolean")?
                }
                _ => return Err(format!("unknown parameter: {k}").into()),
            }
        }
        if p.motion == BodyMotion::BarbellSquat && p.equipment == BodyEquipment::Armor {
            return Err("squat unavailable for armor proxy".into());
        }
        if p.pose_correctives && p.equipment == BodyEquipment::Armor {
            return Err("pose correctives unavailable on Armor proxy".into());
        }
        Ok(p)
    }
    pub fn schema() -> Value {
        json!({"width":{"type":"integer","minimum":64,"maximum":2160},"height":{"type":"integer","minimum":64,"maximum":2160},"detail":{"enum":["close","far"]},"motion":{"enum":["stand","walk","jump","squat","barbell-squat"]},"equipment":{"enum":["baseline","cloth","armor"]},"skin_diffusion":{"type":"boolean"},"shadows":{"type":"boolean"},"diagnostic":{"type":"boolean"},"pose_correctives":{"type":"boolean","description":"Optional visual elbow/knee correction; body solver unchanged"},"external_accel_m_s2":{"type":"array","items":{"type":"number","minimum":-60,"maximum":60},"minItems":3,"maxItems":3}})
    }
}
pub fn rig(p: &FullParams) -> RenderResult<BodyRig> {
    crate::model_binding::cc0_model()?.rig(p.detail, p.equipment)
}
pub fn metrics(r: &BodyRig) -> Value {
    let m = r.body_metrics();
    json!({"anatomy_profile":{"id":r.anatomy().id,"schema_version":r.anatomy().schema_version,"height_m":r.anatomy().body.height_m,"mass_kg_assumed":r.anatomy().body.mass_kg,"segment_lengths_m":r.anatomy().segments.iter().map(|s|s.length_m).collect::<Vec<_>>()},"time_s":r.frame().time_s,"vertices":r.topology().vertex_count,"triangles":r.topology().indices.len()/3,"lod":r.topology().lod,
       "barbell_squat":m.barbell_squat.map(crate::barbell_prop::metrics_json),"equipment_mass_kg":m.equipment_mass_kg,"root_y_m":m.root_y_m,"floor_contact":m.floor_contact,"root_acceleration_m_s2":m.root_acceleration_m_s2,"external_acceleration_m_s2":m.external_acceleration_m_s2,"max_tissue_displacement_m":m.max_tissue_displacement_m,"tissue_energy_j":m.tissue_energy_j,"max_envelope_volume_error":m.max_envelope_volume_error,"envelope_volume_evaluated":m.envelope_volume_evaluated,"center_of_mass_m":m.center_of_mass_m,"center_of_mass_acceleration_m_s2":m.center_of_mass_acceleration_m_s2,"support_force_n":m.support_force_n,"contact_load_n":m.contact_load_n,"step_count":m.step_count,"walk_phase":m.walk_phase,"walk_frequency_hz":m.walk_frequency_hz,"tissues":m.tissues.iter().map(|t|json!({"displacement_m":t.displacement_m,"velocity_m_s":t.velocity_m_s,"limit_m":t.limit_m,"energy_j":t.energy_j})).collect::<Vec<_>>(),"joints_m":r.joints().as_slice()})
}
pub fn camera(yaw: f32, zoom: f32) -> Camera {
    let (s, c) = yaw.sin_cos();
    let y = 0.89;
    Camera {
        eye: [s * 3.0, y + 0.38, c * 3.0],
        target: [0., y, 0.],
        up: [0., 1., 0.],
        vertical_span_m: 2.05 / zoom,
        near_m: 0.01,
        far_m: 9.,
    }
}
pub enum FullVisual {
    Human(Box<crate::human_visual::HumanVisual>),
    Proxy(KnightVisual),
}
impl FullVisual {
    fn new(r: &BodyRig, p: &FullParams) -> RenderResult<Self> {
        if p.equipment == BodyEquipment::Armor {
            if p.pose_correctives {
                return Err("pose correctives unavailable on Armor proxy".into());
            }
            Ok(Self::Proxy(KnightVisual::new(
                r,
                p.equipment,
                p.detail == Detail::Close,
                p.diagnostic,
            )?))
        } else {
            let mut h = crate::human_visual::HumanVisual::new(r, p.detail, p.diagnostic)?;
            if p.pose_correctives {
                h.set_pose_correctives_enabled(true)?;
                h.refresh(r)?;
            }
            Ok(Self::Human(Box::new(h)))
        }
    }
    fn topology(&self) -> &rabbit_contracts::SurfaceTopology {
        match self {
            Self::Human(v) => &v.topology,
            Self::Proxy(v) => &v.topology,
        }
    }
    fn frame(&self) -> &rabbit_contracts::SurfaceFrame {
        match self {
            Self::Human(v) => &v.frame,
            Self::Proxy(v) => &v.frame,
        }
    }
    fn palette(&self) -> &[rabbit_render::VertexMaterial] {
        match self {
            Self::Human(v) => &v.palette,
            Self::Proxy(v) => &v.palette,
        }
    }
    fn refresh(&mut self, r: &BodyRig) -> RenderResult<()> {
        match self {
            Self::Human(v) => v.refresh(r),
            Self::Proxy(v) => v.refresh(r),
        }
    }
    fn max_transfer_m(&self) -> Option<f32> {
        match self {
            Self::Human(v) => Some(v.max_transfer_m),
            Self::Proxy(_) => None,
        }
    }
}
pub struct FullLab {
    pub renderer: OffscreenRenderer,
    pub rig: BodyRig,
    pub vis: FullVisual,
    pub mesh: BoundSurface,
    pub p: FullParams,
    squat_bar: Option<crate::barbell_prop::BarbellProp>,
}
impl FullLab {
    pub fn new(p: FullParams) -> RenderResult<Self> {
        let renderer = OffscreenRenderer::new(p.width, p.height)?;
        let mut r = rig(&p)?;
        r.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
        // BodyRig construction already produces a valid initial surface.
        // Binding a visual is not a physics command: keep the exact same
        // zero snapshot as FullSession until an explicit external tick.
        if p.motion == BodyMotion::BarbellSquat {
            if p.equipment == BodyEquipment::Armor {
                return Err("squat unavailable for armor proxy".into());
            }
            r.prepare_barbell_squat()?;
        }
        let vis = FullVisual::new(&r, &p)?;
        let squat_bar = if p.motion == BodyMotion::BarbellSquat {
            let mut b = crate::barbell_prop::BarbellProp::new(&renderer)?;
            let m = r.body_metrics();
            b.update(m.barbell_squat, m.time_s);
            Some(b)
        } else {
            None
        };
        let mesh = renderer.bind_materials(vis.topology(), vis.palette())?;
        Ok(Self {
            renderer,
            rig: r,
            vis,
            mesh,
            p,
            squat_bar,
        })
    }
    pub fn squat_available(&self) -> bool {
        matches!(self.vis, FullVisual::Human(_))
    }
    pub fn squat_info(&self) -> Value {
        let active = self.p.motion == BodyMotion::BarbellSquat
            && self.squat_bar.as_ref().is_some_and(|b| b.active);
        json!({"available":self.squat_available(),"active":active,"bar_visible":active,"canonical_joint_count":21,"source_joint_count":0,"weighted_joint_count":0,"retargeted_joint_count":0,"body_ik":if active{self.rig.body_metrics().barbell_squat.map(crate::barbell_prop::metrics_json)}else{None},"mapping":"CC0 canonical IK only; no source finger rig or palm contact measurement"})
    }
    pub fn prepare_barbell_squat(&mut self) -> RenderResult<()> {
        if !self.squat_available() {
            return Err("squat unavailable for armor proxy".into());
        }
        self.rig.prepare_barbell_squat()?;
        self.p.motion = BodyMotion::BarbellSquat;
        self.update_visual()
    }
    pub fn tick(&mut self) -> RenderResult<()> {
        if self.p.motion == BodyMotion::BarbellSquat && !self.squat_available() {
            return Err("squat unavailable for armor proxy".into());
        }
        self.rig
            .set_base_acceleration_m_s2(self.p.external_accel_m_s2)?;
        self.rig.advance(1. / 120., self.p.motion)?;
        Ok(())
    }
    pub fn update_visual(&mut self) -> RenderResult<()> {
        self.vis.refresh(&self.rig)?;
        let m = self.rig.body_metrics();
        if self.p.motion == BodyMotion::BarbellSquat
            && m.barbell_squat.is_some()
            && self.squat_bar.is_none()
        {
            self.squat_bar = Some(crate::barbell_prop::BarbellProp::new(&self.renderer)?);
        }
        if let Some(b) = &mut self.squat_bar {
            b.update(
                if self.p.motion == BodyMotion::BarbellSquat {
                    m.barbell_squat
                } else {
                    None
                },
                m.time_s,
            );
        }
        if self.p.diagnostic && matches!(self.vis, FullVisual::Human(_)) {
            self.renderer
                .update_materials(&self.mesh, self.vis.palette())?;
        }
        Ok(())
    }
    pub fn draw(&self, yaw: f32, zoom: f32) -> RenderResult<()> {
        self.draw_with_options(
            yaw,
            zoom,
            rabbit_render::RenderOptions {
                shadows: self.p.shadows,
                ..Default::default()
            },
        )
    }
    pub fn draw_with_options(
        &self,
        yaw: f32,
        zoom: f32,
        options: rabbit_render::RenderOptions,
    ) -> RenderResult<()> {
        self.draw_camera(camera(yaw, zoom), options)
    }
    /// Explicit world-space camera for the editor; same frame, GPU and material path.
    pub fn draw_camera(
        &self,
        camera: Camera,
        options: rabbit_render::RenderOptions,
    ) -> RenderResult<()> {
        let body = (&self.mesh, self.vis.frame());
        let dielectric = Dielectric {
            skin_diffusion: self.p.skin_diffusion,
            ..Dielectric::default()
        };
        if self.p.motion == BodyMotion::BarbellSquat {
            if let Some(b) = &self.squat_bar {
                if b.active {
                    return self.renderer.draw_surfaces(
                        &[body, (&b.mesh, &b.frame)],
                        camera,
                        dielectric,
                        options,
                    );
                }
            }
        }
        self.renderer
            .draw_options(body.0, body.1, camera, dielectric, options)
    }
    pub fn pose_correctives_available(&self) -> bool {
        matches!(&self.vis,FullVisual::Human(h) if h.pose_correctives_available())
    }
    pub fn pose_correctives_enabled(&self) -> bool {
        matches!(&self.vis,FullVisual::Human(h) if h.pose_correctives_enabled())
    }
    pub fn pose_correctives_info(&self) -> Value {
        match &self.vis {
            FullVisual::Human(h) => h.pose_correctives_info(),
            FullVisual::Proxy(_) => {
                crate::joint_corrective::report(false, false, false, None, Default::default())
            }
        }
    }
    pub fn set_pose_correctives_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.pose_correctives_available() {
            return Err("pose correctives unavailable on this visual".into());
        }
        if self.pose_correctives_enabled() == enabled {
            return Ok(());
        }
        if let FullVisual::Human(h) = &mut self.vis {
            let previous = h.pose_correctives_enabled();
            h.set_pose_correctives_enabled(enabled)?;
            if let Err(e) = h.refresh(&self.rig) {
                h.set_pose_correctives_enabled(previous)?;
                let _ = h.refresh(&self.rig);
                return Err(e);
            }
            self.p.pose_correctives = enabled;
        }
        Ok(())
    }
    pub fn regional_skin_detail_available(&self) -> bool {
        false
    }
    pub fn regional_skin_detail_enabled(&self) -> bool {
        false
    }
    pub fn set_regional_skin_detail_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled {
            return Err("regional skin strain detail requires an explicit verified local skin atlas reference".into());
        }
        Ok(())
    }
    pub fn set_equipment(&mut self, equipment: BodyEquipment) -> RenderResult<()> {
        self.rig.set_equipment(equipment);
        self.p.equipment = equipment;
        if equipment == BodyEquipment::Armor {
            self.p.pose_correctives = false;
            if self.p.motion == BodyMotion::BarbellSquat {
                self.p.motion = BodyMotion::Stand;
            }
        }
        self.vis = FullVisual::new(&self.rig, &self.p)?;
        self.mesh = self
            .renderer
            .bind_materials(self.vis.topology(), self.vis.palette())?;
        Ok(())
    }
    pub fn toggle_diagnostic(&mut self) -> RenderResult<()> {
        self.p.diagnostic = !self.p.diagnostic;
        if let FullVisual::Human(h) = &mut self.vis {
            h.set_diagnostic(self.p.diagnostic);
            h.refresh(&self.rig)?;
            return self.renderer.update_materials(&self.mesh, &h.palette);
        }
        self.vis = FullVisual::new(&self.rig, &self.p)?;
        self.mesh = self
            .renderer
            .bind_materials(self.vis.topology(), self.vis.palette())?;
        Ok(())
    }
    pub fn adapter(&self) -> Value {
        let a = self.renderer.adapter();
        json!({"name":a.name,"backend":format!("{:?}",a.backend),"type":format!("{:?}",a.device_type),"driver":a.driver,"driver_info":a.driver_info})
    }
    pub fn info(&self) -> Value {
        json!({"body":metrics(&self.rig),"render_vertices":self.vis.topology().vertex_count,"render_triangles":self.vis.topology().indices.len()/3,"render_tissue_transfer_max_m":self.vis.max_transfer_m(),"pose_correctives":self.pose_correctives_info()})
    }
}
pub fn benchmark(p: FullParams, frames: u32) -> RenderResult<Value> {
    if !(1..=600).contains(&frames) {
        return Err("frames: integer 1..600".into());
    }
    let mut l = FullLab::new(p.clone())?;
    for _ in 0..20 {
        l.tick()?;
        l.tick()?;
        l.update_visual()?;
        l.draw(0.35, 1.)?;
    }
    l.renderer.wait();
    let (mut sim, mut proxy, mut submit, mut total) = (vec![], vec![], vec![], vec![]);
    let start = Instant::now();
    for _ in 0..frames {
        let t = Instant::now();
        l.tick()?;
        l.tick()?;
        let u = Instant::now();
        l.update_visual()?;
        let v = Instant::now();
        l.draw(0.35, 1.)?;
        let w = Instant::now();
        l.renderer.wait();
        let end = Instant::now();
        sim.push(ms(u - t));
        proxy.push(ms(v - u));
        submit.push(ms(w - v));
        total.push(ms(end - t));
    }
    let elapsed = start.elapsed().as_secs_f64();
    let mut gpu = vec![];
    for _ in 0..frames.min(60) {
        l.tick()?;
        l.tick()?;
        l.update_visual()?;
        l.draw(0.35, 1.)?;
        if let Some(t) = l.renderer.pass_ms()? {
            gpu.push(t)
        }
    }
    let coverage = l.renderer.capture()?.covered_pixels();
    if coverage == 0 || coverage >= p.width as usize * p.height as usize {
        return Err("blank or full-coverage full-body frame".into());
    }
    Ok(
        json!({"mode":"full_body_headless_serial_update_draw_wait","params":p.json(),"adapter":l.adapter(),"frames":frames,"fixed_steps_per_frame":2,"simulation_hz":120,
      "end_to_end_fps":frames as f64/elapsed,"end_to_end_ms":summary(total),"cpu_sim_ms":summary(sim),"cpu_equipment_visual_ms":summary(proxy),
      "cpu_upload_encode_submit_ms":summary(submit),"gpu_surface_and_diffusion_pass_ms":summary(gpu),"gpu_timestamp_includes_shadow_depth":p.shadows,"includes_present":false,"includes_image_readback":false,
      "covered_pixels":coverage,"state":l.info()}),
    )
}
pub fn capture(p: FullParams, t: f64, yaw: f32, out: &Path) -> RenderResult<Value> {
    if !t.is_finite() || !(0.0..=5.).contains(&t) {
        return Err("time: 0..5 seconds".into());
    }
    if !yaw.is_finite() || yaw.abs() > 360. {
        return Err("yaw: -360..360 degrees".into());
    }
    let mut l = FullLab::new(p.clone())?;
    // Round to the nearest 120Hz tick; no animation is advanced by the renderer.
    let fixed_steps = (t * 120.).round() as usize;
    for _ in 0..fixed_steps {
        l.tick()?;
    }
    l.update_visual()?;
    l.draw(yaw.to_radians(), 1.)?;
    let img = l.renderer.capture()?;
    let coverage = img.covered_pixels();
    if coverage == 0 {
        return Err("blank full-body render".into());
    }
    if let Some(dir) = out.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir)?
    }
    img.save_png(out)?;
    Ok(
        json!({"mode":"full_body_capture","params":p.json(),"adapter":l.adapter(),"requested_time_s":t,"sampled_time_s":l.rig.frame().time_s,"fixed_steps":fixed_steps,"yaw_deg":yaw,"state":l.info(),"covered_pixels":coverage,"output":out}),
    )
}
pub struct FullSession {
    p: FullParams,
    r: BodyRig,
    last: Value,
}
impl FullSession {
    pub fn new() -> RenderResult<Self> {
        let p = FullParams::default();
        Ok(Self {
            r: rig(&p)?,
            p,
            last: Value::Null,
        })
    }
    pub fn tool(&mut self, name: &str, a: &Value) -> RenderResult<Value> {
        let obj = a.as_object().ok_or("arguments must be object")?;
        let only = |k: &str| -> RenderResult<()> {
            if obj.is_empty() || (!k.is_empty() && obj.keys().all(|v| v == k)) {
                Ok(())
            } else {
                Err("unexpected tool argument".into())
            }
        };
        let n = |k: &str, d: u32| -> RenderResult<u32> {
            match obj.get(k) {
                None => Ok(d),
                Some(v) => v
                    .as_u64()
                    .filter(|n| (1..=600).contains(n))
                    .map(|n| n as u32)
                    .ok_or("expected integer 1..600".into()),
            }
        };
        match name {
            "engine_state" => {
                only("")?;
                Ok(
                    json!({"params":self.p.json(),"live":metrics(&self.r),"last_benchmark":self.last}),
                )
            }
            "engine_configure" => {
                let p = self.p.update(a)?;
                if p.motion == BodyMotion::BarbellSquat && self.p.motion != p.motion {
                    self.r.prepare_barbell_squat()?;
                }
                if p.detail != self.p.detail {
                    self.r
                        .set_surface_lod(if p.detail == Detail::Close { 0 } else { 1 })?;
                }
                self.r.set_equipment(p.equipment);
                self.r.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
                self.p = p;
                Ok(self.p.json())
            }
            "engine_step" => {
                only("steps")?;
                for _ in 0..n("steps", 1)? {
                    self.r.advance(1. / 120., self.p.motion)?;
                }
                Ok(metrics(&self.r))
            }
            "engine_benchmark" => {
                only("frames")?;
                let v = benchmark(self.p.clone(), n("frames", 120)?)?;
                self.last = v.clone();
                Ok(v)
            }
            _ => Err("unknown tool".into()),
        }
    }
}
pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if mode == "full-mcp" {
        if args.next().is_some() {
            return Err("full-mcp takes no flags".into());
        }
        return crate::mcp::serve_knight(std::io::stdin().lock(), std::io::stdout().lock());
    }
    if !matches!(mode, "full-bench" | "full-view" | "full-capture") {
        return Err("unknown full mode".into());
    }
    let mut map = serde_json::Map::new();
    let (mut frames, mut hidden) = (None, false);
    let mut out = PathBuf::from("artifacts/knight/frame.png");
    let mut t = 1.0;
    let mut yaw = 20.;
    while let Some(k) = args.next() {
        if k == "--pose-correctives" {
            map.insert("pose_correctives".into(), json!(true));
            continue;
        }
        if k == "--diagnostic" {
            map.insert("diagnostic".into(), json!(true));
            continue;
        }
        if k == "--no-shadows" {
            map.insert("shadows".into(), json!(false));
            continue;
        }
        if k == "--no-sss" {
            map.insert("skin_diffusion".into(), json!(false));
            continue;
        }
        if k == "--hidden" && mode == "full-view" {
            hidden = true;
            continue;
        }
        let val = args.next().ok_or("missing flag value")?;
        match k.as_str() {
            "--width" | "--height" => {
                map.insert(k[2..].to_string(), json!(val.parse::<u32>()?));
            }
            "--detail" | "--equipment" | "--motion" => {
                map.insert(k[2..].to_string(), json!(val));
            }
            "--frames" if mode != "full-capture" => {
                let n = val.parse::<u32>()?;
                if !(1..=600).contains(&n) {
                    return Err("frames: integer 1..600".into());
                }
                frames = Some(n)
            }
            "--accel" => {
                let a = val
                    .split(',')
                    .map(str::parse::<f64>)
                    .collect::<Result<Vec<_>, _>>()?;
                if a.len() != 3 || !a.iter().all(|n| n.is_finite()) {
                    return Err("--accel x,y,z (m/s²)".into());
                }
                map.insert("external_accel_m_s2".into(), json!(a));
            }
            "--out" if mode == "full-capture" => out = PathBuf::from(val),
            "--time" if mode == "full-capture" => t = val.parse::<f64>()?,
            "--yaw" if mode == "full-capture" => yaw = val.parse::<f32>()?,
            _ => return Err(format!("unexpected argument {k}").into()),
        }
    }
    let p = FullParams::default().update(&Value::Object(map))?;
    let j = match mode {
        "full-bench" => benchmark(p, frames.unwrap_or(120))?,
        "full-view" => crate::full_view::run(p, frames, hidden)?,
        "full-capture" => capture(p, t, yaw, &out)?,
        _ => unreachable!(),
    };
    println!("{}", serde_json::to_string_pretty(&j)?);
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bad_full_configuration_is_rejected() {
        let p = FullParams::default();
        for val in [
            json!({"motion":"fall"}),
            json!({"equipment":"weapon"}),
            json!({"width":3000}),
            json!({"skin_diffusion":8}),
        ] {
            assert!(p.update(&val).is_err())
        }
    }
    #[test]
    fn knight_visual_frame_is_valid_and_moves() {
        for equipment in [
            BodyEquipment::Baseline,
            BodyEquipment::Cloth,
            BodyEquipment::Armor,
        ] {
            let p = FullParams {
                equipment,
                ..FullParams::default()
            };
            let mut r = rig(&p).unwrap();
            let mut v = KnightVisual::new(&r, equipment, true, false).unwrap();
            let before = v.frame.positions.clone();
            for _ in 0..60 {
                r.advance(1. / 120., BodyMotion::Walk).unwrap();
            }
            v.refresh(&r).unwrap();
            v.topology.validate().unwrap();
            v.topology.validate_frame(&v.frame).unwrap();
            assert_eq!(v.palette.len(), v.frame.positions.len());
            assert_ne!(before, v.frame.positions);
            assert!(v.topology.vertex_count > r.topology().vertex_count);
        }
    }
    #[test]
    fn cc0_initial_geometry_needs_no_physics_step() {
        for detail in [Detail::Far, Detail::Close] {
            for equipment in [
                BodyEquipment::Baseline,
                BodyEquipment::Cloth,
                BodyEquipment::Armor,
            ] {
                let p = FullParams {
                    detail,
                    equipment,
                    ..FullParams::default()
                };
                let r = rig(&p).unwrap();
                let visual = FullVisual::new(&r, &p).unwrap();
                assert_eq!(r.body_metrics().step_count, 0);
                assert_eq!(r.frame().time_s, 0.);
                visual.topology().validate_frame(visual.frame()).unwrap();
                assert_eq!(visual.frame().time_s, 0.);
                assert!(visual.topology().vertex_count > 0);
            }
        }
    }

    /// Actual CC0 constructor/render entry point. Run explicitly on a GPU host.
    #[test]
    #[ignore = "requires offscreen GPU adapter"]
    fn cc0_full_lab_and_mcp_share_zero_clock() {
        let p = FullParams {
            width: 320,
            height: 240,
            detail: Detail::Far,
            motion: BodyMotion::Walk,
            ..FullParams::default()
        };
        let mut lab = FullLab::new(p.clone()).unwrap();
        let mut session = FullSession::new().unwrap();
        session.tool("engine_configure", &p.json()).unwrap();
        let mut previous = 0;
        for external_steps in [0_u32, 1, 72, 120] {
            for _ in previous..external_steps {
                lab.tick().unwrap();
            }
            if external_steps > previous {
                session
                    .tool("engine_step", &json!({"steps":external_steps-previous}))
                    .unwrap();
            }
            lab.update_visual().unwrap();
            let rendered = metrics(&lab.rig);
            let live = session.tool("engine_state", &json!({})).unwrap()["live"].clone();
            eprintln!(
                "external={external_steps} CLI time={} steps={} MCP time={} steps={}",
                rendered["time_s"], rendered["step_count"], live["time_s"], live["step_count"]
            );
            assert_eq!(rendered["step_count"], json!(u64::from(external_steps) * 2));
            assert_eq!(rendered["time_s"], json!(f64::from(external_steps) / 120.));
            // Entire physical public snapshot, not merely a corrected clock.
            assert_eq!(rendered, live);
            lab.vis.topology().validate_frame(lab.vis.frame()).unwrap();
            if external_steps == 0 {
                lab.draw(0.35, 1.).unwrap();
                let pixels = lab.renderer.capture().unwrap().covered_pixels();
                assert!(pixels > 0 && pixels < (p.width * p.height) as usize);
            }
            previous = external_steps;
        }
    }
}
