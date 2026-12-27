use rabbit_body::{ArmRig, Detail};
use rabbit_contracts::SurfaceSource;
use rabbit_render::{BoundSurface, Camera, Dielectric, OffscreenRenderer, RenderResult};
use serde_json::{json, Value};
use std::{
    path::Path,
    time::{Duration, Instant},
};

#[derive(Clone, Debug)]
pub struct Params {
    pub width: u32,
    pub height: u32,
    pub detail: Detail,
    pub angle_deg: f64,
    pub load_kg: f64,
    pub pressure_pa: f64,
    pub skin_diffusion: bool,
}
impl Default for Params {
    fn default() -> Self {
        Self {
            width: 1280,
            height: 720,
            detail: Detail::Close,
            angle_deg: 90.,
            load_kg: 1.,
            pressure_pa: 0.,
            skin_diffusion: true,
        }
    }
}
impl Params {
    pub fn json(&self) -> Value {
        json!({"width":self.width,"height":self.height,"detail":if self.detail==Detail::Close{"close"}else{"far"},"angle_deg":self.angle_deg,"load_kg":self.load_kg,"pressure_pa":self.pressure_pa,"skin_diffusion":self.skin_diffusion})
    }
    pub fn updated(&self, v: &Value) -> RenderResult<Self> {
        let mut p = self.clone();
        let obj = v.as_object().ok_or("parameters must be an object")?;
        for (k, v) in obj {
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
                "angle_deg" => {
                    p.angle_deg = v
                        .as_f64()
                        .filter(|n| (0.0..=135.0).contains(n))
                        .ok_or("angle_deg: 0..135")?
                }
                "skin_diffusion" => {
                    p.skin_diffusion = v.as_bool().ok_or("skin_diffusion: boolean")?
                }
                "pressure_pa" => {
                    p.pressure_pa = v
                        .as_f64()
                        .filter(|n| (0.0..=12000.0).contains(n))
                        .ok_or("pressure_pa: 0..12000")?
                }
                "load_kg" => {
                    p.load_kg = v
                        .as_f64()
                        .filter(|n| (0.0..=20.0).contains(n))
                        .ok_or("load_kg: 0..20")?
                }
                _ => return Err(format!("unknown parameter: {k}").into()),
            }
        }
        Ok(p)
    }
}
pub fn camera(yaw: f32, zoom: f32) -> Camera {
    let t = [0.107, -0.226, 0.0];
    let (s, c) = yaw.sin_cos();
    Camera {
        eye: [t[0] + s, t[1] + 0.035, t[2] + c],
        target: t,
        up: [0., 1., 0.],
        vertical_span_m: 0.72 / zoom,
        near_m: 0.01,
        far_m: 3.0,
    }
}
pub fn metrics(r: &ArmRig) -> Value {
    let m = r.metrics();
    json!({"time_s":r.frame().time_s,"angle_deg":m.elbow_angle_rad.to_degrees(),"load_kg":m.hand_load_kg,
        "pressure_pa":m.skin_pressure_pa,"skin_indentation_m":m.skin_indentation_m,"required_torque_nm":m.required_torque_nm,"residual_torque_nm":m.residual_torque_nm,"flexor_activation":m.flexor.activation,
        "flexor_force_n":m.flexor.force_n,"flexor_fiber_m":m.flexor.fiber_length_m,"flexor_belly_radius_m":m.flexor.belly_radius_m,
        "vertices":r.topology().vertex_count,"triangles":r.topology().indices.len()/3,"lod":r.topology().lod})
}
pub struct Lab {
    pub renderer: OffscreenRenderer,
    pub rig: ArmRig,
    pub mesh: BoundSurface,
    pub params: Params,
}
impl Lab {
    pub fn new(params: Params) -> RenderResult<Self> {
        let renderer = OffscreenRenderer::new(params.width, params.height)?;
        let mut rig = ArmRig::new(params.detail);
        rig.set_skin_pressure_pa(params.pressure_pa)?;
        let mesh = renderer.bind(rig.topology())?;
        Ok(Self {
            renderer,
            rig,
            mesh,
            params,
        })
    }
    pub fn tick(&mut self, animated: bool) -> RenderResult<()> {
        let t = self.rig.frame().time_s;
        let a = (self.params.angle_deg
            + if animated {
                22.0 * (t * 1.35).sin()
            } else {
                0.
            })
        .clamp(0., 135.);
        self.rig
            .advance(1. / 120., a.to_radians(), self.params.load_kg)?;
        Ok(())
    }
    pub fn draw(&self, yaw: f32, zoom: f32) -> RenderResult<()> {
        self.renderer.draw(
            &self.mesh,
            self.rig.frame(),
            camera(yaw, zoom),
            Dielectric {
                skin_diffusion: self.params.skin_diffusion,
                ..Dielectric::default()
            },
        )
    }
    pub fn adapter(&self) -> Value {
        let a = self.renderer.adapter();
        json!({"name":a.name,"backend":format!("{:?}",a.backend),"type":format!("{:?}",a.device_type),"driver":a.driver,"driver_info":a.driver_info})
    }
}
pub(crate) fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1000.
}
pub(crate) fn summary(mut values: Vec<f64>) -> Value {
    if values.is_empty() {
        return Value::Null;
    }
    values.sort_by(f64::total_cmp);
    let at = |q: f64| values[((values.len() as f64 * q).ceil() as usize).saturating_sub(1)];
    json!({"mean":values.iter().sum::<f64>()/values.len() as f64,"p50":at(0.5),"p95":at(0.95),"max":values.last()})
}
pub fn benchmark(p: Params, frames: u32) -> RenderResult<Value> {
    if !(1..=600).contains(&frames) {
        return Err("frames: integer 1..600".into());
    }
    let mut l = Lab::new(p.clone())?;
    let warmup = 20;
    for _ in 0..warmup {
        l.tick(true)?;
        l.tick(true)?;
        l.draw(0., 1.)?;
    }
    l.renderer.wait();
    let mut cpu_sim = Vec::new();
    let mut cpu_submit = Vec::new();
    let mut total = Vec::new();
    let start = Instant::now();
    for _ in 0..frames {
        let t = Instant::now();
        l.tick(true)?;
        l.tick(true)?;
        let ts = Instant::now();
        l.draw(0., 1.)?;
        let tr = Instant::now();
        l.renderer.wait();
        let end = Instant::now();
        cpu_sim.push(ms(ts - t));
        cpu_submit.push(ms(tr - ts));
        total.push(ms(end - t));
    }
    let wall = start.elapsed().as_secs_f64();
    // Separate pass for GPU queries. Mapping a query per sample distorts CPU frame latency.
    let mut gpu = Vec::new();
    for _ in 0..frames.min(60) {
        l.tick(true)?;
        l.tick(true)?;
        l.draw(0., 1.)?;
        if let Some(t) = l.renderer.pass_ms()? {
            gpu.push(t);
        }
    }
    let img = l.renderer.capture()?;
    let coverage = img.covered_pixels();
    if coverage == 0 || coverage == p.width as usize * p.height as usize {
        return Err("expected visible arm and background".into());
    }
    Ok(
        json!({"mode":"headless_serial_update_draw_wait","adapter":l.adapter(),"params":p.json(),"frames":frames,"warmup_frames":warmup,"fixed_steps_per_frame":2,"simulation_hz":120,
        "end_to_end_fps":(frames as f64/wall),"end_to_end_ms":summary(total),"cpu_sim_ms":summary(cpu_sim),"cpu_upload_encode_submit_ms":summary(cpu_submit),
        "gpu_surface_and_diffusion_pass_ms":summary(gpu),"includes_present":false,"includes_image_readback":false,"covered_pixels":coverage,"state":metrics(&l.rig)}),
    )
}
pub fn compare(p: Params, out: &Path) -> RenderResult<Value> {
    let mut l = Lab::new(p.clone())?;
    std::fs::create_dir_all(out)?;
    let mut images = Vec::new();
    let mut states = Vec::new();
    let mut points = Vec::new();
    for (i, load) in [0., p.load_kg].into_iter().enumerate() {
        l.rig = ArmRig::new(p.detail);
        l.rig.set_skin_pressure_pa(p.pressure_pa)?;
        l.params.load_kg = load;
        for _ in 0..120 {
            l.tick(false)?;
        }
        l.draw(0., 1.)?;
        let img = l.renderer.capture()?;
        if img.covered_pixels() == 0 {
            return Err("arm not visible".into());
        }
        let name = if i == 0 { "unloaded.png" } else { "loaded.png" };
        img.save_png(out.join(name))?;
        states.push(metrics(&l.rig));
        points.push(l.rig.frame().positions.clone());
        images.push(img);
    }
    let changed = images[0]
        .rgba
        .chunks_exact(4)
        .zip(images[1].rgba.chunks_exact(4))
        .filter(|(a, b)| a != b)
        .count();
    let max_mm = points[0]
        .iter()
        .zip(&points[1])
        .map(|(a, b)| {
            a.iter()
                .zip(b)
                .map(|(x, y)| (x - y) * (x - y))
                .sum::<f32>()
                .sqrt()
                * 1000.
        })
        .fold(0., f32::max);
    Ok(
        json!({"params":p.json(),"adapter":l.adapter(),"unloaded":states[0],"loaded":states[1],"changed_pixels":changed,"max_displacement_mm":max_mm,"output":["unloaded.png","loaded.png"]}),
    )
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn config_rejects_bad_values_without_mutation() {
        let p = Params::default();
        for v in [
            json!({"width":-1}),
            json!({"width":200.5}),
            json!({"load_kg":21}),
            json!({"load":"x"}),
            json!({"detail":"huge"}),
        ] {
            assert!(p.updated(&v).is_err());
        }
        assert_eq!(p.width, 1280);
    }
    #[test]
    fn percentile_is_nearest_rank() {
        assert_eq!(summary((1..=20).map(|v| v as f64).collect())["p95"], 19.0);
    }
}
