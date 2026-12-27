//! Same probe lab used by interactive editor and headless API.
use crate::probe::{ProbeAction, ProbeLab, ProbeParams};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::{path::Path, time::Instant};
const HZ: f32 = 120.;
const YAW: f32 = 0.25;
pub(crate) fn schema() -> Value {
    json!({"action":{"enum":["press","pull","pinch","tap","release"]},
"position":{"type":"number","minimum":0.15,"maximum":0.85},"angle_rad":{"type":"number","minimum":-std::f32::consts::PI,"maximum":std::f32::consts::PI},
"depth_m":{"type":"number","minimum":0,"maximum":0.012},"radius_m":{"type":"number","minimum":0.009,"maximum":0.025},
"duration_s":{"type":"number","minimum":0.08,"maximum":3},"spacing_m":{"type":"number","minimum":0.025,"maximum":0.075},"strength_n":{"type":"number","minimum":0,"maximum":20}})
}
fn config(p: ProbeParams) -> Value {
    json!({"action":p.action.name(),"position":p.position,"angle_rad":p.angle_rad,"depth_m":p.depth_m,"radius_m":p.radius_m,"duration_s":p.duration_s,"spacing_m":p.spacing_m,"strength_n":p.strength_n})
}
fn params(mut p: ProbeParams, a: &Value) -> RenderResult<ProbeParams> {
    for (k, v) in a.as_object().ok_or("arguments must be object")? {
        if k == "action" {
            p.action = ProbeAction::parse(v.as_str().ok_or("action must be string")?)?;
            continue;
        }
        let n = v
            .as_f64()
            .filter(|n| n.is_finite())
            .ok_or("expected finite number")? as f32;
        match k.as_str() {
            "position" => p.position = n,
            "angle_rad" => p.angle_rad = n,
            "depth_m" => p.depth_m = n,
            "radius_m" => p.radius_m = n,
            "duration_s" => p.duration_s = n,
            "spacing_m" => p.spacing_m = n,
            "strength_n" => p.strength_n = n,
            _ => return Err(format!("unknown probe parameter {k}").into()),
        }
    }
    p.validate()?;
    Ok(p)
}
fn step(l: &mut ProbeLab, n: u32) -> RenderResult<()> {
    for _ in 0..n {
        l.step(1. / HZ)?;
    }
    Ok(())
}
fn shot(l: &ProbeLab, o: &Path, name: &str, field: bool, visible: bool) -> RenderResult<Value> {
    l.draw(YAW, 1., field, visible)?;
    let im = l.renderer.capture()?;
    if im.covered_pixels() < 256 {
        return Err("empty probe output".into());
    }
    let path = o.join(format!("{name}.png"));
    im.save_png(&path)?;
    Ok(json!({"stage":name,"file":path,"state":l.info(),"probe_visible":visible,"field":field}))
}
fn compare(l: &mut ProbeLab, o: &Path) -> RenderResult<Value> {
    std::fs::create_dir_all(o)?;
    let mut stages = Vec::new();
    let p = l.params;
    l.reset()?;
    stages.push(shot(l, o, "01-rest", false, true)?);
    for (name, a, progress) in [
        ("02-press", ProbeAction::Press, 0.55),
        ("03-pull", ProbeAction::Pull, 0.82),
        ("04-pinch", ProbeAction::Pinch, 0.68),
        ("05-tap", ProbeAction::Tap, 0.52),
    ] {
        l.reset()?;
        l.params = p;
        l.params.duration_s = if a == ProbeAction::Tap { 0.20 } else { 1.6 };
        l.trigger(a)?;
        step(l, (l.params.duration_s * progress * HZ).round() as u32)?;
        stages.push(shot(l, o, name, false, true)?);
        stages.push(shot(l, o, &format!("{name}-under-tip"), false, false)?);
        if a == ProbeAction::Pinch {
            stages.push(shot(l, o, "04-pinch-field", true, false)?);
        }
        l.trigger(ProbeAction::Release)?;
        step(l, 4)?;
        stages.push(shot(l, o, &format!("{name}-release"), false, false)?);
        step(l, 420)?;
        stages.push(shot(l, o, &format!("{name}-recovered"), false, false)?);
    }
    let report = json!({"mode":"probe-compare","stages":stages,"fixed_command_hz":HZ});
    std::fs::write(
        o.join("comparison.json"),
        serde_json::to_vec_pretty(&report)?,
    )?;
    Ok(report)
}
fn bench(w: u32, h: u32, p: ProbeParams, frames: u32) -> RenderResult<Value> {
    let mut l = ProbeLab::new(w, h)?;
    l.params = p;
    let mut times = Vec::new();
    for i in 0..frames + 12 {
        let t = Instant::now();
        if i % 48 == 0 {
            l.trigger(
                [
                    ProbeAction::Press,
                    ProbeAction::Pull,
                    ProbeAction::Pinch,
                    ProbeAction::Tap,
                ][(i / 48) as usize % 4],
            )?;
        }
        l.step(1. / 60.)?;
        l.draw(YAW, 1., false, true)?;
        l.renderer.wait();
        if i >= 12 {
            times.push(t.elapsed().as_secs_f64() * 1000.);
        }
    }
    let mean = times.iter().sum::<f64>() / times.len() as f64;
    Ok(
        json!({"mode":"probe-bench","width":w,"height":h,"frames":frames,"fps":1000./mean,
    "frame_ms":crate::lab::summary(times),"timing":"solver, surface upload, rendering, GPU wait; excludes readback and presentation","state":l.info()}),
    )
}
#[derive(Default)]
pub(crate) struct Session {
    p: ProbeParams,
    lab: Option<ProbeLab>,
    last: Value,
}
impl Session {
    fn ensure(&mut self) -> RenderResult<&mut ProbeLab> {
        if self.lab.is_none() {
            self.lab = Some(ProbeLab::new(768, 768)?)
        }
        self.lab
            .as_mut()
            .ok_or_else(|| "probe creation failed".into())
    }
    pub(crate) fn tool(&mut self, name: &str, a: &Value) -> RenderResult<Value> {
        let obj = a.as_object().ok_or("arguments must be an object")?;
        match name {
            "engine_state" if obj.is_empty() => Ok(
                json!({"params":config(self.p),"live":self.lab.as_ref().map(ProbeLab::info),"last_benchmark":self.last}),
            ),
            "engine_configure" => {
                let p = params(self.p, a)?;
                if obj.contains_key("action") {
                    let l = self.ensure()?;
                    l.params = p;
                    l.trigger(p.action)?;
                }
                self.p = p;
                Ok(config(p))
            }
            "engine_step" if obj.keys().all(|k| k == "steps") => {
                let n = crate::mcp::bounded_int(obj.get("steps"), 1, 600)?;
                let l = self.ensure()?;
                step(l, n)?;
                Ok(l.info())
            }
            "engine_benchmark" if obj.keys().all(|k| k == "frames") => {
                let n = crate::mcp::bounded_int(obj.get("frames"), 120, 600)?;
                self.last = bench(1280, 720, self.p, n)?;
                Ok(self.last.clone())
            }
            _ => Err("unknown probe tool or unexpected arguments".into()),
        }
    }
}
pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if mode == "probe-mcp" {
        if args.next().is_some() {
            return Err("probe-mcp takes no options".into());
        }
        return crate::mcp::serve_probe(std::io::stdin().lock(), std::io::stdout().lock());
    }
    if !matches!(mode, "probe-capture" | "probe-compare" | "probe-bench") {
        return Err("unknown probe CLI mode".into());
    }
    let (mut w, mut h) = (768u32, 768u32);
    let (mut frames, mut field, mut visible) = (120, false, true);
    let mut p = ProbeParams {
        action: ProbeAction::Press,
        ..Default::default()
    };
    let mut o = std::path::PathBuf::from("artifacts/probe");
    while let Some(k) = args.next() {
        if k == "--heatmap" && mode == "probe-capture" {
            field = true;
            continue;
        }
        if k == "--hide-probe" && mode == "probe-capture" {
            visible = false;
            continue;
        }
        let v = args
            .next()
            .ok_or_else(|| format!("missing value for {k}"))?;
        match k.as_str() {
            "--width" | "--height" => {
                let n = v.parse::<u32>()?;
                if !(128..=2048).contains(&n) {
                    return Err("dimensions 128..2048".into());
                }
                if k == "--width" {
                    w = n
                } else {
                    h = n
                }
            }
            "--out" if mode != "probe-bench" => o = v.into(),
            "--frames" if mode != "probe-compare" => {
                frames = v.parse()?;
                if !(1..=600).contains(&frames) {
                    return Err("frames 1..600".into());
                }
            }
            "--action" if mode == "probe-capture" => p.action = ProbeAction::parse(&v)?,
            "--position" | "--angle-rad" | "--depth-m" | "--radius-m" | "--duration-s"
            | "--spacing-m" | "--strength-n" => {
                p = params(p, &json!({(k[2..].replace('-',"_")):v.parse::<f64>()?}))?
            }
            _ => return Err(format!("unexpected argument {k}").into()),
        }
    }
    let report = if mode == "probe-bench" {
        bench(w, h, p, frames)?
    } else {
        let mut l = ProbeLab::new(w, h)?;
        l.params = p;
        if mode == "probe-compare" {
            compare(&mut l, &o)?
        } else {
            std::fs::create_dir_all(&o)?;
            l.trigger(p.action)?;
            step(&mut l, frames)?;
            shot(&l, &o, "probe", field, visible)?
        }
    };
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn validate_public_args() {
        assert!(params(Default::default(), &json!({"depth_m":-1})).is_err());
        assert!(params(Default::default(), &json!({"action":"other"})).is_err());
        assert_eq!(
            params(Default::default(), &json!({"action":"pinch"}))
                .unwrap()
                .action,
            ProbeAction::Pinch
        );
    }
}
