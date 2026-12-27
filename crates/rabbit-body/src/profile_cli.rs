//! CLI adapter for versioned anatomy, geometry-free validation and replay.
use rabbit_body::{
    AnatomyProfile, BodyDynamics, BodyMotion, PoseDriver, TissueInput, TissueSolver, TissueZone,
    JOINTS, NUM_JOINTS, TISSUE_FIXED_STEP_S,
};
use serde_json::{json, Value};
use std::{
    error::Error,
    fs::File,
    hint::black_box,
    io::{self, Read, Write},
    time::Instant,
};
type R<T> = Result<T, Box<dyn Error>>;
const MAX_PROFILE: usize = 256 * 1024;
const MAX_REPLAY: usize = 16 * 1024 * 1024;
fn read_bounded(r: impl Read, max: usize) -> R<String> {
    let mut t = String::new();
    r.take(max as u64 + 1).read_to_string(&mut t)?;
    if t.len() > max {
        return Err("input exceeds bounded file size".into());
    }
    Ok(t)
}
pub(crate) fn profile(s: &str) -> R<AnatomyProfile> {
    Ok(match s {
        "reference" => AnatomyProfile::reference(),
        "coupled" => AnatomyProfile::reference_coupled(),
        "compact" => AnatomyProfile::compact_adult(),
        path => AnatomyProfile::from_json(&read_bounded(File::open(path)?, MAX_PROFILE)?)?,
    })
}
fn n(x: [f64; 3]) -> f64 {
    x.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn trial(p: &AnatomyProfile, fps: usize) -> R<Value> {
    let mut r = BodyDynamics::with_anatomy(p.clone())?;
    r.set_base_acceleration_m_s2([0., 5., 0.])?;
    let z = TissueZone::LeftChest as usize;
    let hip = TissueZone::LeftHip as usize;
    let mut peak = [0_f64; 2];
    let mut limits_ok = true;
    for _ in 0..(fps * 3 / 2) {
        r.advance(1. / fps as f64, BodyMotion::Stand)?;
        let m = r.body_metrics();
        peak[0] = peak[0].max(n(m.tissues[z].displacement_m));
        peak[1] = peak[1].max(n(m.tissues[hip].displacement_m));
        limits_ok &= m
            .tissues
            .iter()
            .all(|t| n(t.displacement_m) <= t.limit_m + 1e-10);
    }
    let held = r.body_metrics();
    r.set_base_acceleration_m_s2([0.; 3])?;
    for _ in 0..(fps * 3 / 2) {
        r.advance(1. / fps as f64, BodyMotion::Stand)?;
    }
    let released = r.body_metrics();
    let orientation = r.zone_kinematics(TissueZone::LeftChest).orientation;
    let local_a = orientation.to_local([0., 5., 0.]);
    let local_expected = std::array::from_fn(|i| {
        -local_a[i]
            / (std::f64::consts::TAU
                * p.zones[z].params.frequency_hz
                * p.zones[z].frequency_axis_scale[i])
                .powi(2)
    });
    let expected = orientation.to_world(local_expected);
    let unconstrained = p.couplings.is_empty() && n(expected) < held.tissues[z].limit_m * 0.99;
    let error = n(std::array::from_fn(|i| {
        held.tissues[z].displacement_m[i] - expected[i]
    }));
    Ok(
        json!({"profile":p.id,"fps":fps,"steps":released.step_count,"height_m":p.body.height_m,"mass_kg":p.body.mass_kg,
        "chest_peak_m":peak[0],"hip_peak_m":peak[1],"held_chest_world_m":held.tissues[z].displacement_m,
        "held_hip_world_m":held.tissues[hip].displacement_m,"linear_expected_world_m":expected,
        "linear_error_m":if unconstrained{Some(error)}else{None},"linear_test_applicable":unconstrained,
        "held_support_force_n":held.support_force_n,"post_release_max_displacement_m":released.max_tissue_displacement_m,
        "post_release_energy_j":released.tissue_energy_j,"limits_ok":limits_ok,"geometry_evaluated":released.envelope_volume_evaluated,
        "endpoint_world_displacements_m":released.tissues.map(|t|t.displacement_m)}),
    )
}
fn compare(p: &AnatomyProfile) -> R<Value> {
    let a = trial(p, 60)?;
    let mut max_error = 0_f64;
    let mut peak_error = 0_f64;
    let mut ok = true;
    for fps in [30, 60, 120] {
        let b = trial(p, fps)?;
        for (u, v) in a["endpoint_world_displacements_m"]
            .as_array()
            .unwrap()
            .iter()
            .zip(b["endpoint_world_displacements_m"].as_array().unwrap())
        {
            for (x, y) in u.as_array().unwrap().iter().zip(v.as_array().unwrap()) {
                max_error = max_error.max((x.as_f64().unwrap() - y.as_f64().unwrap()).abs());
            }
        }
        // Peak samples depend on reporting FPS, endpoint physics does not.
        peak_error = peak_error
            .max((a["chest_peak_m"].as_f64().unwrap() - b["chest_peak_m"].as_f64().unwrap()).abs());
        ok &= b["limits_ok"].as_bool().unwrap()
            && b["linear_error_m"]
                .as_f64()
                .map(|x| x < 2e-6)
                .unwrap_or(true)
            && b["post_release_energy_j"].as_f64().unwrap() < 1e-8;
    }
    Ok(
        json!({"profile":p.id,"reference_60fps":a,"group_endpoint_max_component_error_m":max_error,"reported_peak_sampling_difference_m":peak_error,"pass":ok&&max_error<1e-12}),
    )
}
fn bench(p: AnatomyProfile) -> R<()> {
    let mut r = BodyDynamics::with_anatomy(p.clone())?;
    let mut t = Vec::with_capacity(1500);
    for i in 0..1650 {
        let start = Instant::now();
        r.advance(1. / 60., BodyMotion::Walk)?;
        black_box((r.joints(), r.body_metrics().max_tissue_displacement_m));
        let us = start.elapsed().as_secs_f64() * 1e6;
        if i >= 150 {
            t.push(us);
        }
    }
    t.sort_by(f64::total_cmp);
    println!(
        "{}",
        serde_json::to_string(
            &json!({"profile":p.id,"bench":"body_dynamics_no_geometry","samples":1500,"render_interval_s":1./60.,"substeps_per_call":4,"median_us":t[749],"p95_us":t[1424],"p99_us":t[1484],"geometry_evaluated":false,"coupling_edges":p.couplings.len()})
        )?
    );
    Ok(())
}
fn header() -> String {
    let mut h = String::from("time_s");
    for j in JOINTS {
        for a in ["x", "y", "z"] {
            h.push_str(&format!(",{j:?}_{a}_m"));
        }
    }
    h
}
fn replay(p: &AnatomyProfile, source: &str, mut out: impl Write) -> R<()> {
    let mut lines = source.lines();
    if lines.next() != Some(header().as_str()) {
        return Err("unexpected canonical CSV header; use profile-replay-schema".into());
    }
    let mut state: Option<(PoseDriver, TissueSolver)> = None;
    writeln!(out,"time_s,max_tissue_displacement_m,energy_j,chest_world_x_m,chest_world_y_m,chest_world_z_m,hip_world_x_m,hip_world_y_m,hip_world_z_m")?;
    let mut count = 0usize;
    for (i, line) in lines.enumerate() {
        if i >= 24_000 {
            return Err("replay exceeds 100 seconds at 240 Hz".into());
        }
        let mut v = [0.; 1 + NUM_JOINTS * 3];
        let mut cols = line.split(',');
        for x in &mut v {
            *x = cols.next().ok_or("too few pose columns")?.parse::<f64>()?;
        }
        if cols.next().is_some() || v.iter().any(|x| !x.is_finite()) {
            return Err("too many pose columns or nonfinite value".into());
        }
        let expect = i as f64 * TISSUE_FIXED_STEP_S;
        if (v[0] - expect).abs() > 1e-6 {
            return Err("pose samples must start at zero and use uniform 240 Hz timestamps".into());
        }
        let pose: [[f64; 3]; NUM_JOINTS] =
            std::array::from_fn(|i| [v[1 + 3 * i], v[2 + 3 * i], v[3 + 3 * i]]);
        for seg in &p.segments {
            let a = pose[seg.a as usize];
            let b = pose[seg.b as usize];
            let d = n(std::array::from_fn(|i| a[i] - b[i]));
            if (d / seg.length_m - 1.).abs() > 0.05 {
                return Err(
                    "pose bone length differs from anatomy by over 5%; remap/retarget units first"
                        .into(),
                );
            }
        }
        let (m, energy) = if let Some((driver, solver)) = &mut state {
            let frames = driver.sample_fixed(&pose, [0.; 3])?;
            solver.advance(TISSUE_FIXED_STEP_S, &TissueInput::from_zones(frames))?;
            (
                solver.metrics(),
                solver.network_metrics().total_internal_energy_j,
            )
        } else {
            let driver = PoseDriver::new(p, &pose)?;
            let solver = TissueSolver::with_reference_pose(p, &pose)?;
            let m = (
                solver.metrics(),
                solver.network_metrics().total_internal_energy_j,
            );
            state = Some((driver, solver));
            m
        };
        let chest = m[TissueZone::LeftChest as usize].displacement_m;
        let hip = m[TissueZone::LeftHip as usize].displacement_m;
        let max = m.iter().map(|t| n(t.displacement_m)).fold(0., f64::max);
        writeln!(
            out,
            "{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9}",
            v[0], max, energy, chest[0], chest[1], chest[2], hip[0], hip[1], hip[2]
        )?;
        count += 1;
    }
    if count < 2 {
        return Err("replay requires at least two pose samples".into());
    }
    Ok(())
}
pub fn dispatch(a: &[String]) -> R<bool> {
    if a.is_empty() {
        return Ok(false);
    }
    match a[0].as_str() {
        "profile-dump" => {
            if a.len() != 2 {
                return Err("usage: profile-dump <reference|compact|json-file>".into());
            }
            println!("{}", profile(&a[1])?.to_json()?);
        }
        "profile-bench" => {
            if a.len() != 2 {
                return Err("usage: profile-bench <reference|compact|json-file>".into());
            }
            bench(profile(&a[1])?)?;
        }
        "profile-compare" => {
            let profiles = if a.len() == 1 {
                vec![AnatomyProfile::reference(), AnatomyProfile::compact_adult()]
            } else if a.len() <= 5 {
                a[1..].iter().map(|s| profile(s)).collect::<R<Vec<_>>>()?
            } else {
                return Err("at most 4 profiles per comparison".into());
            };
            let results = profiles.iter().map(compare).collect::<R<Vec<_>>>()?;
            let pass = results.iter().all(|v| v["pass"].as_bool() == Some(true));
            println!(
                "{}",
                serde_json::to_string_pretty(
                    &json!({"pass":pass,"solver":"BodyDynamics","results":results})
                )?
            );
            if !pass {
                return Err("profile validation did not pass".into());
            }
        }
        "profile-replay-schema" => {
            if a.len() != 1 {
                return Err("profile-replay-schema takes no arguments".into());
            }
            println!("{}", header());
        }
        "profile-replay" => {
            if a.len() != 3 {
                return Err(
                    "usage: profile-replay <reference|compact|json-file> <canonical.csv|->".into(),
                );
            }
            let p = profile(&a[1])?;
            let data = if a[2] == "-" {
                read_bounded(io::stdin().lock(), MAX_REPLAY)?
            } else {
                read_bounded(File::open(&a[2])?, MAX_REPLAY)?
            };
            let mut out = io::BufWriter::new(io::stdout().lock());
            replay(&p, &data, &mut out)?;
            out.flush()?;
        }
        _ => return Ok(false),
    }
    Ok(true)
}
