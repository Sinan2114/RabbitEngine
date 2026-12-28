//! Separate, neutral technical view. The CC0 smooth envelope was already sanitized
//! at import. This module never opens or uncovers the private LocalAsset source asset.
//! It measures regional solver transfer, NOT stress/strain or medical anatomy.
use crate::{full, human_visual::HumanVisual, lab};
use glam::Vec3;
use rabbit_body::{BodyEquipment, BodyMotion, BodyRig, Detail};
use rabbit_render::{
    BoundSurface, Camera, Dielectric, MaterialChannel, OffscreenRenderer, RenderOptions,
    RenderResult, VertexMaterial,
};
use serde_json::{json, Value};
use std::{
    cell::Cell,
    path::{Path, PathBuf},
    time::Instant,
};

pub struct AnatomyLab {
    pub renderer: OffscreenRenderer,
    pub rig: BodyRig,
    pub motion: BodyMotion,
    pub max_transfer_m: f32,
    visual: HumanVisual,
    mesh: BoundSurface,
    regions: Vec<VertexMaterial>,
    heat_active: Cell<bool>,
}

impl AnatomyLab {
    pub fn new(width: u32, height: u32, detail: Detail) -> RenderResult<Self> {
        if !(64..=2160).contains(&width) || !(64..=2160).contains(&height) {
            return Err("dimensions: 64..2160".into());
        }
        let renderer = OffscreenRenderer::new(width, height)?;
        let rig = crate::model_binding::cc0_model()?.rig(detail, BodyEquipment::Baseline)?;
        let visual = HumanVisual::new(&rig, detail, true)?;
        let regions = visual.region_palette();
        let mesh = renderer.bind_materials(&visual.topology, &regions)?;
        let l = Self {
            renderer,
            rig,
            motion: BodyMotion::Stand,
            max_transfer_m: visual.max_transfer_m,
            visual,
            mesh,
            regions,
            heat_active: Cell::new(false),
        };
        // Freeze the initial unloaded material reference before any pulse or motion.
        l.draw(camera(0., 1.), RenderOptions::default())?;
        l.renderer.wait();
        Ok(l)
    }
    pub fn tick(&mut self) -> RenderResult<()> {
        self.rig.advance(1. / 120., self.motion)?;
        Ok(())
    }
    pub fn update_pose(&mut self) -> RenderResult<()> {
        self.visual.refresh(&self.rig)?;
        self.max_transfer_m = self.visual.max_transfer_m;
        Ok(())
    }
    pub fn pose_correctives_available(&self) -> bool {
        self.visual.pose_correctives_available()
    }
    pub fn pose_correctives_enabled(&self) -> bool {
        self.visual.pose_correctives_enabled()
    }
    pub fn pose_correctives_info(&self) -> Value {
        self.visual.pose_correctives_info()
    }
    pub fn set_pose_correctives_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if self.pose_correctives_enabled() == enabled {
            return Ok(());
        }
        let previous = self.visual.pose_correctives_enabled();
        self.visual.set_pose_correctives_enabled(enabled)?;
        if let Err(e) = self.update_pose() {
            self.visual.set_pose_correctives_enabled(previous)?;
            let _ = self.update_pose();
            return Err(e);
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
            return Err("regional skin detail unavailable on matte technical anatomy".into());
        }
        Ok(())
    }
    pub fn draw(&self, cam: Camera, mut opt: RenderOptions) -> RenderResult<()> {
        // This is a technical matte envelope even when the editor asks for Lit.
        // PBR source textures / skin detail and SSS intentionally not used.
        let heat = opt.channel == MaterialChannel::TissueTransfer;
        if heat {
            self.renderer
                .update_materials(&self.mesh, &self.visual.palette)?;
        } else if self.heat_active.get() {
            self.renderer.update_materials(&self.mesh, &self.regions)?;
        }
        self.heat_active.set(heat);
        if opt.channel == MaterialChannel::Lit {
            opt.channel = MaterialChannel::AnatomyGrid;
        }
        opt.micro_normal = false;
        self.renderer.draw_options(
            &self.mesh,
            &self.visual.frame,
            cam,
            Dielectric {
                skin_diffusion: false,
                ..Dielectric::default()
            },
            opt,
        )
    }
    pub fn info(&self) -> Value {
        json!({
            "asset":"CC0 neutral anatomical envelope (not unclothed LocalAsset)",
            "model":"smoothed technical outer envelope; no intimate detail or skin textures",
            "equipment":"baseline","render_triangles":self.visual.topology.indices.len()/3,
            "vertices":self.visual.topology.vertex_count,
            "render_tissue_transfer_max_m":self.max_transfer_m,
            "grid_spacing_m":0.05,"transfer_scale_m":[0.,0.010,0.020],
            "region_transfer":self.visual.region_metrics(&self.rig),"pose_correctives":self.pose_correctives_info(),
            "cpu_body":full::metrics(&self.rig),
            "adapter":self.renderer.adapter().name,
            "backend":format!("{:?}",self.renderer.adapter().backend),
        })
    }
}
pub fn camera(yaw: f32, zoom: f32) -> Camera {
    let (s, c) = yaw.sin_cos();
    Camera {
        eye: [s * 3., 1.02, c * 3.],
        target: [0., 0.87, 0.],
        up: [0., 1., 0.],
        vertical_span_m: 1.98 / zoom,
        near_m: 0.01,
        far_m: 9.,
    }
}

fn save(l: &AnatomyLab, cam: Camera, options: RenderOptions, out: &Path) -> RenderResult<usize> {
    l.draw(cam, options)?;
    let im = l.renderer.capture()?;
    let covered = im.covered_pixels();
    if covered < 100 || covered == im.width as usize * im.height as usize {
        return Err("unexpected coverage".into());
    }
    if let Some(dir) = out.parent().filter(|x| !x.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir)?
    }
    im.save_png(out)?;
    Ok(covered)
}

pub fn benchmark(p: full::FullParams, frames: u32) -> RenderResult<Value> {
    if p.equipment != BodyEquipment::Baseline {
        return Err("anatomical diagnostic requires baseline".into());
    }
    if !(1..=600).contains(&frames) {
        return Err("frames: integer 1..600".into());
    }
    let mut l = AnatomyLab::new(p.width, p.height, p.detail)?;
    if p.pose_correctives {
        l.set_pose_correctives_enabled(true)?;
    }
    l.motion = p.motion;
    l.rig.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
    let opt = RenderOptions {
        channel: if p.diagnostic {
            MaterialChannel::TissueTransfer
        } else {
            MaterialChannel::AnatomyGrid
        },
        ..RenderOptions::default()
    };
    let c = camera(0.35, 1.);
    for _ in 0..15 {
        l.tick()?;
        l.tick()?;
        l.update_pose()?;
        l.draw(c, opt)?;
    }
    l.renderer.wait();
    let (mut sim, mut deform, mut total) = (vec![], vec![], vec![]);
    let start = Instant::now();
    for _ in 0..frames {
        let t = Instant::now();
        l.tick()?;
        l.tick()?;
        let a = Instant::now();
        l.update_pose()?;
        let b = Instant::now();
        l.draw(c, opt)?;
        l.renderer.wait();
        let e = Instant::now();
        sim.push(lab::ms(a - t));
        deform.push(lab::ms(b - a));
        total.push(lab::ms(e - t));
    }
    let elapsed = start.elapsed().as_secs_f64();
    let mut gpu = vec![];
    for _ in 0..frames.min(30) {
        l.tick()?;
        l.tick()?;
        l.update_pose()?;
        l.draw(c, opt)?;
        if let Some(t) = l.renderer.pass_ms()? {
            gpu.push(t)
        }
    }
    let coverage = l.renderer.capture()?.covered_pixels();
    if coverage < 100 {
        return Err("blank technical diagnostic".into());
    }
    Ok(json!({
        "mode":"anatomy_headless_serial", "params":p.json(), "frames":frames,
        "fixed_steps_per_frame":2,"simulation_hz":120,
        "end_to_end_fps":frames as f64/elapsed, "end_to_end_ms":lab::summary(total),
        "cpu_sim_ms":lab::summary(sim),"cpu_deform_ms":lab::summary(deform),
        "gpu_surface_and_diffusion_pass_ms":lab::summary(gpu),
        "gpu_timestamp_includes_shadow_depth":false,"includes_image_readback":false,"includes_present":false,"covered_pixels":coverage,
        "state":l.info()
    }))
}

pub fn compare(p: full::FullParams, seconds: f64, yaw: f32, out: &Path) -> RenderResult<Value> {
    if !seconds.is_finite()
        || !(0.0..=5.).contains(&seconds)
        || !yaw.is_finite()
        || yaw.abs() > 360.
    {
        return Err("time: 0..5 seconds; yaw: -360..360 degrees".into());
    }
    if p.motion != BodyMotion::Stand || p.equipment != BodyEquipment::Baseline {
        return Err("comparison isolates tissue displacement in a constant standing pose".into());
    }
    let mut a = AnatomyLab::new(p.width, p.height, p.detail)?;
    let mut b = AnatomyLab::new(p.width, p.height, p.detail)?;
    if p.pose_correctives {
        a.set_pose_correctives_enabled(true)?;
        b.set_pose_correctives_enabled(true)?;
    }
    b.rig.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
    for _ in 0..(seconds * 120.).round() as usize {
        a.tick()?;
        b.tick()?;
    }
    a.update_pose()?;
    b.update_pose()?;
    a.visual.topology.validate_frame(&a.visual.frame)?;
    b.visual.topology.validate_frame(&b.visual.frame)?;
    if a.rig.joints() != b.rig.joints() {
        return Err("comparison pose changed".into());
    }
    let position_delta = a
        .visual
        .frame
        .positions
        .iter()
        .zip(&b.visual.frame.positions)
        .map(|(x, y)| Vec3::from_array(*x).distance(Vec3::from_array(*y)))
        .fold(0., f32::max);
    if position_delta <= 1e-5 {
        return Err("no measurable displacement; specify a nonzero acceleration".into());
    }
    let grid = RenderOptions::default();
    let heat = RenderOptions {
        channel: MaterialChannel::TissueTransfer,
        ..grid
    };
    let c = camera(yaw.to_radians(), 1.);
    let rear = camera((yaw + 180.).to_radians(), 1.);
    let mut captures = Vec::new();
    for (name, l, cam, opt) in [
        ("reference-grid.png", &a, c, grid),
        ("loaded-grid.png", &b, c, grid),
        ("reference-rear.png", &a, rear, grid),
        ("loaded-rear.png", &b, rear, grid),
        ("loaded-transfer.png", &b, c, heat),
        ("loaded-rear-transfer.png", &b, rear, heat),
    ] {
        let path = out.join(name);
        let n = save(l, cam, opt, &path)?;
        captures.push(json!({"path":path,"covered_pixels":n}));
    }
    Ok(
        json!({"mode":"anatomy_same_pose_comparison","fixed_joint_positions_identical":true,
        "max_vertex_delta_m":position_delta,"time_s":seconds,
        "acceleration_m_s2":p.external_accel_m_s2,
        "reference":a.info(),"loaded":b.info(),"captures":captures}),
    )
}

pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if mode == "anatomy-mcp" {
        if args.next().is_some() {
            return Err("anatomy-mcp takes no flags".into());
        }
        return crate::mcp::serve_anatomy(std::io::stdin().lock(), std::io::stdout().lock());
    }
    if !matches!(
        mode,
        "anatomy-capture" | "anatomy-compare" | "anatomy-bench"
    ) {
        return Err("anatomy-capture|anatomy-compare|anatomy-bench|anatomy-mcp".into());
    }
    let mut p = full::FullParams {
        motion: BodyMotion::Stand,
        skin_diffusion: false,
        ..full::FullParams::default()
    };
    let mut out = PathBuf::from(if mode == "anatomy-compare" {
        "artifacts/anatomy"
    } else {
        "artifacts/anatomy/frame.png"
    });
    let (mut seconds, mut yaw, mut frames) = (0.60f64, 15.0f32, 120u32);
    let mut channel = MaterialChannel::AnatomyGrid;
    let mut map = serde_json::Map::new();
    if mode == "anatomy-compare" {
        p.external_accel_m_s2 = [0., 0., 8.]
    }
    if mode == "anatomy-bench" {
        p.motion = BodyMotion::Walk
    }
    while let Some(k) = args.next() {
        if k == "--pose-correctives" {
            map.insert("pose_correctives".into(), json!(true));
            continue;
        }
        let val = args.next().ok_or("missing flag value")?;
        match k.as_str() {
            "--width" | "--height" => {
                map.insert(k[2..].into(), json!(val.parse::<u32>()?));
            }
            "--detail" | "--motion" => {
                map.insert(k[2..].into(), json!(val));
            }
            "--accel" => {
                let a = val
                    .split(',')
                    .map(str::parse::<f64>)
                    .collect::<Result<Vec<_>, _>>()?;
                if a.len() != 3 || !a.iter().all(|v| v.is_finite()) {
                    return Err("--accel x,y,z (m/s²)".into());
                }
                map.insert("external_accel_m_s2".into(), json!(a));
            }
            "--out" if mode != "anatomy-bench" => out = PathBuf::from(val),
            "--time" if mode != "anatomy-bench" => seconds = val.parse()?,
            "--yaw" if mode != "anatomy-bench" => yaw = val.parse()?,
            "--frames" if mode == "anatomy-bench" => frames = val.parse()?,
            "--channel" if mode != "anatomy-compare" => {
                channel = match val.as_str() {
                    "grid" => MaterialChannel::AnatomyGrid,
                    "region" => MaterialChannel::BaseColor,
                    "transfer" => MaterialChannel::TissueTransfer,
                    "normal" => MaterialChannel::WorldNormal,
                    _ => return Err("channel: grid|region|transfer|normal".into()),
                };
            }
            _ => return Err(format!("unexpected anatomy flag {k}").into()),
        }
    }
    p = p.update(&Value::Object(map))?;
    if p.motion == BodyMotion::BarbellSquat {
        return Err("squat prop unsupported in technical anatomy scene; use full-capture or local_sample-full-capture".into());
    }
    if !seconds.is_finite()
        || !(0.0..=5.).contains(&seconds)
        || !yaw.is_finite()
        || yaw.abs() > 360.
    {
        return Err("time: 0..5 seconds; yaw: -360..360 degrees".into());
    }
    let j = match mode {
        "anatomy-compare" => compare(p, seconds, yaw, &out)?,
        "anatomy-bench" => {
            if !matches!(
                channel,
                MaterialChannel::AnatomyGrid | MaterialChannel::TissueTransfer
            ) {
                return Err("benchmark channels: grid|transfer".into());
            }
            p.diagnostic = channel == MaterialChannel::TissueTransfer;
            benchmark(p, frames)?
        }
        _ => {
            let mut l = AnatomyLab::new(p.width, p.height, p.detail)?;
            if p.pose_correctives {
                l.set_pose_correctives_enabled(true)?;
            }
            l.motion = p.motion;
            l.rig.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
            for _ in 0..(seconds * 120.).round() as usize {
                l.tick()?
            }
            l.update_pose()?;
            let n = save(
                &l,
                camera(yaw.to_radians(), 1.),
                RenderOptions {
                    channel,
                    ..RenderOptions::default()
                },
                &out,
            )?;
            json!({"mode":"anatomy_capture","output":out,"covered_pixels":n,"state":l.info()})
        }
    };
    println!("{}", serde_json::to_string_pretty(&j)?);
    Ok(())
}

pub struct AnatomySession {
    p: full::FullParams,
    rig: BodyRig,
    last: Value,
}
impl AnatomySession {
    pub fn new() -> RenderResult<Self> {
        let p = full::FullParams {
            skin_diffusion: false,
            ..full::FullParams::default()
        };
        Ok(Self {
            rig: full::rig(&p)?,
            p,
            last: Value::Null,
        })
    }
    pub fn schema() -> Value {
        let mut s = full::FullParams::schema();
        s.as_object_mut().unwrap().remove("equipment");
        s["motion"] = json!({"enum":["stand","walk","jump"]});
        s.as_object_mut().unwrap().remove("skin_diffusion");
        s.as_object_mut().unwrap().remove("shadows");
        s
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
                    .filter(|x| (1..=600).contains(x))
                    .map(|x| x as u32)
                    .ok_or("expected integer 1..600".into()),
            }
        };
        match name {
            "engine_state" => {
                only("")?;
                Ok(
                    json!({"params":self.p.json(),"live":full::metrics(&self.rig),"last_benchmark":self.last}),
                )
            }
            "engine_configure" => {
                if obj.contains_key("equipment")
                    || obj.contains_key("skin_diffusion")
                    || obj.contains_key("shadows")
                {
                    return Err("anatomical diagnostic is always baseline matte".into());
                }
                let p = self.p.update(a)?;
                if p.motion == BodyMotion::BarbellSquat {
                    return Err("squat unsupported in technical anatomy scene".into());
                }
                if p.detail != self.p.detail {
                    self.rig
                        .set_surface_lod(if p.detail == Detail::Close { 0 } else { 1 })?;
                }
                self.rig.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
                self.p = p;
                Ok(self.p.json())
            }
            "engine_step" => {
                only("steps")?;
                for _ in 0..n("steps", 120)? {
                    self.rig.advance(1. / 120., self.p.motion)?
                }
                Ok(full::metrics(&self.rig))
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

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn diagnostic_session_lod_keeps_model_and_physics_time() {
        let mut s = AnatomySession::new().unwrap();
        s.tool(
            "engine_configure",
            &json!({"motion":"stand","detail":"far"}),
        )
        .unwrap();
        s.tool("engine_step", &json!({"steps":72})).unwrap();
        let a = s.tool("engine_state", &json!({})).unwrap();
        s.tool("engine_configure", &json!({"detail":"close"}))
            .unwrap();
        let b = s.tool("engine_state", &json!({})).unwrap();
        assert_eq!(a["live"]["step_count"], b["live"]["step_count"]);
        assert_eq!(a["live"]["joints_m"], b["live"]["joints_m"]);
        assert_eq!(
            a["live"]["anatomy_profile"]["id"],
            b["live"]["anatomy_profile"]["id"]
        );
        assert_ne!(a["live"]["vertices"], b["live"]["vertices"]);
    }
    #[test]
    fn baseline_proxy_has_actual_displacement_and_unit_normals() {
        for detail in [Detail::Far, Detail::Close] {
            let binding = crate::model_binding::cc0_model().unwrap();
            let mut a = binding.rig(detail, BodyEquipment::Baseline).unwrap();
            let mut b = binding.rig(detail, BodyEquipment::Baseline).unwrap();
            b.set_base_acceleration_m_s2([0., 0., 8.]).unwrap();
            let mut va = HumanVisual::new(&a, detail, true).unwrap();
            let mut vb = HumanVisual::new(&b, detail, true).unwrap();
            for _ in 0..72 {
                a.advance(1. / 120., BodyMotion::Stand).unwrap();
                b.advance(1. / 120., BodyMotion::Stand).unwrap();
            }
            va.refresh(&a).unwrap();
            vb.refresh(&b).unwrap();
            assert_eq!(a.joints(), b.joints());
            assert_eq!(va.topology.indices, vb.topology.indices);
            vb.topology.validate().unwrap();
            vb.topology.validate_frame(&vb.frame).unwrap();
            assert_eq!(vb.region_palette().len(), vb.frame.positions.len());
            assert!(vb.max_transfer_m > 0.001 && vb.max_transfer_m <= 0.1);
            let actual = va
                .frame
                .positions
                .iter()
                .zip(&vb.frame.positions)
                .map(|(x, y)| Vec3::from_array(*x).distance(Vec3::from_array(*y)))
                .fold(0., f32::max);
            assert!((actual - vb.max_transfer_m).abs() < 2e-6);
            let stats = vb.region_metrics(&b);
            for i in [0, 1, 3, 4] {
                assert!(stats[i]["mapped_vertices"].as_u64().unwrap() > 0);
                assert!(stats[i]["surface_transfer_max_m"].as_f64().unwrap() > 0.0001);
            }
        }
    }
}
