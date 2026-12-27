//! Same simulation & camera for editor, CLI and the local stdio MCP server.
use crate::elastic_band::ElasticBandLab;
use rabbit_body::elastic_band::BandParams;
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::{path::Path, time::Instant};

pub const YAW: f32 = 0.25;
pub const HZ: f32 = 120.;
pub const LOADED: f32 = 0.29;
pub const LOWER: f32 = 0.38;
pub const UPPER: f32 = 0.66;
/// Preserve knob-selected rest circumference during a slide. A slack loop has no compressive load;
/// if the material would exceed the visual model's 50% shortening cap, clamp and expose the new fit.
pub fn fit_at(l: &ElasticBandLab, t: f32, free_length_m: f32) -> f32 {
    (1. - free_length_m / (std::f32::consts::TAU * l.rest_radius_m(t))).clamp(0., 0.5)
}
pub fn free_length(l: &ElasticBandLab) -> f32 {
    std::f32::consts::TAU * l.rest_radius_m(l.params.position) * (1. - l.params.tightness)
}

const SPEC: [(&str, f32, f32); 4] = [
    ("position", 0.15, 0.85),
    ("width_m", 0.008, 0.055),
    ("tightness", 0., 0.35),
    ("stiffness_n", 5., 100.),
];
pub fn configure(mut p: BandParams, args: &Value) -> RenderResult<BandParams> {
    for (key, value) in args.as_object().ok_or("parameters must be an object")? {
        let (_, lo, hi) = SPEC
            .iter()
            .find(|(k, _, _)| *k == key)
            .ok_or_else(|| format!("unknown band parameter {key}"))?;
        let n = value
            .as_f64()
            .filter(|n| n.is_finite())
            .ok_or("expected a finite number")? as f32;
        if !(*lo..=*hi).contains(&n) {
            return Err(format!("{key} must be {lo}..{hi}").into());
        }
        match key.as_str() {
            "position" => p.position = n,
            "width_m" => p.width_m = n,
            "tightness" => p.tightness = n,
            "stiffness_n" => p.stiffness_n = n,
            _ => unreachable!(),
        }
    }
    Ok(p)
}
fn config_json(p: BandParams) -> Value {
    json!({"position":p.position,"width_m":p.width_m,"tightness":p.tightness,"stiffness_n":p.stiffness_n})
}
pub(crate) fn schema() -> Value {
    let mut m = serde_json::Map::new();
    for (k, min, max) in SPEC {
        m.insert(
            k.into(),
            json!({"type":"number","minimum":min,"maximum":max}),
        );
    }
    Value::Object(m)
}
fn advance(l: &mut ElasticBandLab, ticks: u32) -> RenderResult<()> {
    for _ in 0..ticks {
        l.step(1. / HZ)?;
    }
    Ok(())
}
fn shot(
    l: &ElasticBandLab,
    out: &Path,
    label: &str,
    heat: bool,
    visible: bool,
) -> RenderResult<Value> {
    l.draw_with_band(YAW, 1., heat, visible)?;
    let im = l.renderer.capture()?;
    if im.covered_pixels() < 256 {
        return Err(format!("empty band framebuffer: {label}").into());
    }
    let path = out.join(format!("{label}.png"));
    im.save_png(&path)?;
    Ok(
        json!({"stage":label,"band_visible":visible,"file":path,"params":config_json(l.params),"lower_offset_m":l.radial_offset_m(LOWER),"upper_offset_m":l.radial_offset_m(UPPER),"state":l.info()}),
    )
}
// Compare always keeps one camera; slide/release preserve the preceding deformation history.
fn compare(l: &mut ElasticBandLab, out: &Path) -> RenderResult<Value> {
    std::fs::create_dir_all(out)?;
    let requested = l.params;
    l.params.position = LOWER;
    l.params.tightness = 0.;
    l.reset()?;
    advance(l, 1)?;
    let mut stages = vec![shot(l, out, "01-rest", false, true)?];
    l.params.tightness = requested.tightness;
    advance(l, 120)?;
    stages.push(shot(l, out, "02-tight", false, true)?);
    stages.push(shot(l, out, "02-tight-field", true, false)?);
    stages.push(shot(l, out, "02-under-cuff", false, false)?);
    let natural = free_length(l);
    for i in 1..=12 {
        l.params.position = LOWER + (UPPER - LOWER) * i as f32 / 12.;
        l.params.tightness = fit_at(l, l.params.position, natural);
        l.step(1. / HZ)?;
    }
    stages.push(shot(l, out, "03-slide", false, true)?);
    stages.push(shot(l, out, "03-slide-field", true, false)?);
    advance(l, 96)?;
    l.params.tightness = 0.;
    advance(l, 3)?;
    stages.push(shot(l, out, "04-release", false, true)?);
    advance(l, 360)?;
    stages.push(shot(l, out, "05-recovered", false, true)?);
    l.reset()?;
    advance(l, 1)?;
    stages.push(shot(l, out, "06-unloaded-at-upper", false, true)?);
    let r = json!({"mode":"band-compare","fixed_hz":HZ,"slide_s":0.1,"release_observation_s":3./HZ,"late_recovery_s":3.025,"stages":stages});
    std::fs::write(out.join("comparison.json"), serde_json::to_vec_pretty(&r)?)?;
    Ok(r)
}
fn benchmark(w: u32, h: u32, params: BandParams, frames: u32) -> RenderResult<Value> {
    if !(1..=600).contains(&frames) {
        return Err("frames must be 1..600".into());
    }
    let mut l = ElasticBandLab::new(w, h)?;
    l.params = params;
    let mut ms = Vec::new();
    for i in 0..(16 + frames) {
        let t = Instant::now();
        l.params.position = (params.position + 0.07 * ((i as f32) * 0.12).sin()).clamp(0.15, 0.85);
        l.step(1. / 60.)?;
        l.draw(YAW, 1., false)?;
        l.renderer.wait();
        if i >= 16 {
            ms.push(t.elapsed().as_secs_f64() * 1000.);
        }
    }
    let mean = ms.iter().sum::<f64>() / ms.len() as f64;
    let summary = crate::lab::summary(ms);
    Ok(
        json!({"mode":"band-bench","width":w,"height":h,"frames":frames,"warmup":16,"frame_ms":summary,"fps":1000./mean,
    "in_budget_p95":summary["p95"].as_f64().is_some_and(|x|x<=50.),"timing":"solver, surface upload, draw and GPU wait per frame; no readback, GUI or present","state":l.info()}),
    )
}
pub(crate) struct Session {
    pub(crate) params: BandParams,
    lab: Option<ElasticBandLab>,
    last: Value,
}
impl Default for Session {
    fn default() -> Self {
        Self {
            params: BandParams::default(),
            lab: None,
            last: Value::Null,
        }
    }
}
impl Session {
    pub(crate) fn tool(&mut self, name: &str, a: &Value) -> RenderResult<Value> {
        let obj = a.as_object().ok_or("arguments must be object")?;
        match name {
            "engine_state" if obj.is_empty() => Ok(
                json!({"params":config_json(self.params),"live":self.lab.as_ref().map(ElasticBandLab::info),"last_benchmark":self.last}),
            ),
            "engine_configure" => {
                self.params = configure(self.params, a)?;
                Ok(config_json(self.params))
            }
            "engine_step" if obj.keys().all(|k| k == "steps") => {
                let n = crate::mcp::bounded_int(obj.get("steps"), 1, 600)?;
                if self.lab.is_none() {
                    self.lab = Some(ElasticBandLab::new(768, 768)?);
                }
                let l = self.lab.as_mut().ok_or("band lab unavailable")?;
                l.params = self.params;
                advance(l, n)?;
                Ok(l.info())
            }
            "engine_benchmark" if obj.keys().all(|k| k == "frames") => {
                let n = crate::mcp::bounded_int(obj.get("frames"), 120, 600)?;
                self.last = benchmark(768, 768, self.params, n)?;
                Ok(self.last.clone())
            }
            _ => Err("unknown tool or unexpected arguments".into()),
        }
    }
}
pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if mode == "band-mcp" {
        if args.next().is_some() {
            return Err("band-mcp takes no flags".into());
        }
        return crate::mcp::serve_band(std::io::stdin().lock(), std::io::stdout().lock());
    }
    if !matches!(mode, "band-compare" | "band-bench" | "band-capture") {
        return Err("expected band-compare, band-capture, band-bench or band-mcp".into());
    }
    let (mut w, mut h) = (768u32, 768u32);
    let mut frames = 120;
    let mut out = std::path::PathBuf::from("artifacts/elastic-band");
    let mut field = false;
    let mut p = BandParams {
        tightness: LOADED,
        ..Default::default()
    };
    while let Some(k) = args.next() {
        if k == "--heatmap" && mode == "band-capture" {
            field = true;
            continue;
        }
        let v = args
            .next()
            .ok_or_else(|| format!("missing value for {k}"))?;
        match k.as_str() {
            "--width" | "--height" => {
                let n = v.parse::<u32>()?;
                if !(128..=2048).contains(&n) {
                    return Err("size must be 128..2048".into());
                }
                if k == "--width" {
                    w = n
                } else {
                    h = n
                }
            }
            "--out" if mode != "band-bench" => out = v.into(),
            "--frames" if mode != "band-compare" => {
                frames = v.parse()?;
                if !(1..=600).contains(&frames) {
                    return Err("frames must be 1..600".into());
                }
            }
            "--position" | "--width-m" | "--stiffness-n" | "--tightness" => {
                if mode == "band-compare" && k == "--position" {
                    return Err(
                        "band-compare uses fixed positions; use band-capture for custom position"
                            .into(),
                    );
                }
                let name = k[2..].replace('-', "_");
                p = configure(p, &json!({(name):v.parse::<f64>()?}))?;
            }
            _ => return Err(format!("unexpected argument {k}").into()),
        }
    }
    let r = if mode == "band-bench" {
        benchmark(w, h, p, frames)?
    } else {
        let mut l = ElasticBandLab::new(w, h)?;
        l.params = p;
        if mode == "band-compare" {
            compare(&mut l, &out)?
        } else {
            std::fs::create_dir_all(&out)?;
            advance(&mut l, frames)?;
            shot(&l, &out, "band", field, !field)?
        }
    };
    println!("{}", serde_json::to_string_pretty(&r)?);
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bad_args_rejected() {
        for a in [
            json!({"width_m":0}),
            json!({"position":-1}),
            json!({"trick":1}),
            json!({"tightness":"0.2"}),
        ] {
            assert!(configure(BandParams::default(), &a).is_err());
        }
    }
    #[test]
    fn configuration_is_partial() {
        let p = BandParams::default();
        let v = configure(p, &json!({"position":0.65})).unwrap();
        assert_eq!(v.position, 0.65);
        assert_eq!(v.width_m, p.width_m);
    }
}
