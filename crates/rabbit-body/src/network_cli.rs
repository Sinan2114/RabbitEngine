//! Headless A/B experiments for optional coupled/contact tissue solver.
use rabbit_body::{
    AnatomyProfile, BodyDynamics, BodyMotion, PoseDriver, TissueCoupling, TissueInput,
    TissueSolver, TissueZone, ZoneIndenter, ZoneLoad, ZonePressure, TISSUE_FIXED_STEP_S,
};
use serde_json::{json, Value};
use std::{error::Error, hint::black_box, time::Instant};
type R<T> = Result<T, Box<dyn Error>>;
const A: TissueZone = TissueZone::LeftChest;
const B: TissueZone = TissueZone::Abdomen;
const H: f64 = TISSUE_FIXED_STEP_S;
const Y: [f64; 3] = [0., 1., 0.];
fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn fresh(p: &AnatomyProfile) -> R<(TissueSolver, TissueInput)> {
    let d = PoseDriver::new(p, &p.rest_joints_m)?;
    Ok((TissueSolver::new(p)?, TissueInput::from_zones(d.frames())))
}
fn pressure(pa: f64) -> ZoneLoad {
    ZoneLoad::Pressure(ZonePressure {
        direction_world: Y,
        pressure_pa: pa,
        area_m2: 0.002,
    })
}
fn indenter(d: f64, v: f64) -> ZoneLoad {
    ZoneLoad::Indenter(ZoneIndenter {
        direction_world: Y,
        depth_m: d,
        speed_m_s: v,
        area_m2: 0.002,
        stiffness_pa_per_m: 1e6,
        damping_pa_s_per_m: 2000.,
        max_pressure_pa: 12000.,
    })
}
fn pulse(p: &AnatomyProfile, fps: usize) -> R<Value> {
    let (mut s, mut i) = fresh(p)?;
    let mut peak = [0_f64; 2];
    let mut edge_max = 0_f64;
    let mut residual = 0_f64;
    let mut limits_ok = true;
    let mut convergence = true;
    i.loads[A as usize] = pressure(1000.);
    for _ in 0..fps * 3 / 2 {
        s.advance(1. / fps as f64, &i)?;
        let m = s.metrics();
        let e = s.network_metrics();
        peak[0] = peak[0].max(norm(m[A as usize].displacement_m));
        peak[1] = peak[1].max(norm(m[B as usize].displacement_m));
        edge_max = edge_max.max(e.coupling_force_max_n);
        residual = residual.max(e.linear_residual_n_s);
        convergence &= e.active_set_converged;
        limits_ok &= m
            .iter()
            .all(|t| norm(t.displacement_m) <= t.limit_m + 1e-10);
    }
    let held = s.metrics();
    let e = s.network_metrics();
    let held_energy = e.total_internal_energy_j;
    let mut prev = held_energy;
    let mut passive = true;
    let mut last_above = 0.;
    let mut release_peak = 0_f64;
    i.loads[A as usize] = ZoneLoad::None;
    for k in 1..=fps * 3 / 2 {
        s.advance(1. / fps as f64, &i)?;
        let m = s.metrics();
        let e = s.network_metrics();
        passive &= e.total_internal_energy_j <= prev + 1e-11;
        prev = e.total_internal_energy_j;
        let dis = norm(m[A as usize].displacement_m);
        release_peak = release_peak.max(dis);
        if dis > peak[0] * 0.02 || norm(m[A as usize].velocity_m_s) > 0.005 {
            last_above = k as f64 / fps as f64;
        }
        residual = residual.max(e.linear_residual_n_s);
        limits_ok &= m
            .iter()
            .all(|t| norm(t.displacement_m) <= t.limit_m + 1e-10);
    }
    let after = s.metrics();
    Ok(
        json!({"profile":p.id,"edges":p.couplings.len(),"fps":fps,"force_n":2.,
        "loaded_peak_m":peak[0],"neighbor_peak_m":peak[1],"loaded_hold_y_m":held[A as usize].displacement_m[1],"neighbor_hold_y_m":held[B as usize].displacement_m[1],
        "release_peak_m":release_peak,"settled_after_s":last_above+1./fps as f64,
        "held_local_plus_edge_energy_j":held_energy,"held_coupling_energy_j":e.coupling_energy_j,"max_edge_force_n":edge_max,
        "released_energy_j":s.network_metrics().total_internal_energy_j,"passive_after_release":passive,"limits_ok":limits_ok,"active_set_converged":convergence,
        "linear_residual_max_n_s":residual,"endpoints":after.map(|t|t.displacement_m)}),
    )
}
fn compare_group(p: &AnatomyProfile) -> R<Value> {
    let a = pulse(p, 60)?;
    let mut maxerr = 0_f64;
    let mut pass = true;
    for fps in [30, 60, 120] {
        let b = pulse(p, fps)?;
        for (x, y) in a["endpoints"]
            .as_array()
            .unwrap()
            .iter()
            .zip(b["endpoints"].as_array().unwrap())
        {
            for (u, v) in x.as_array().unwrap().iter().zip(y.as_array().unwrap()) {
                maxerr = maxerr.max((u.as_f64().unwrap() - v.as_f64().unwrap()).abs());
            }
        }
        pass &= b["passive_after_release"] == true
            && b["limits_ok"] == true
            && b["active_set_converged"] == true
            && b["released_energy_j"].as_f64().unwrap() < 1e-8;
    }
    Ok(json!({"trial":a,"group_endpoint_max_component_error_m":maxerr,"pass":pass&&maxerr<1e-12}))
}
fn cycle(p: &AnatomyProfile, hz: f64) -> R<Value> {
    let (mut s, mut i) = fresh(p)?;
    let len = (1. / hz / H).round() as usize;
    let mut work = 0.;
    let mut peak = 0_f64;
    let mut prev_d = 0.;
    let mut convergence = true;
    let mut peak_force_phase = 0.;
    let mut max_penetration = 0_f64;
    for k in 0..=len * 5 {
        let phase = k as f64 * H * std::f64::consts::TAU * hz;
        let d = 0.006 - 0.002 * phase.cos();
        let v = 0.002 * std::f64::consts::TAU * hz * phase.sin();
        i.loads[A as usize] = indenter(d, v);
        s.advance(H, &i)?;
        let c = s.network_metrics().contact_loads[A as usize];
        convergence &= s.network_metrics().active_set_converged;
        if k > len * 4 {
            work += c.force_n * (d - prev_d);
            max_penetration = max_penetration.max(c.penetration_m);
            if c.force_n > peak {
                peak = c.force_n;
                peak_force_phase = (phase / std::f64::consts::TAU).fract();
            }
        }
        prev_d = d;
    }
    Ok(
        json!({"profile":p.id,"frequency_hz":hz,"last_cycle_work_j":work,"peak_force_n":peak,"peak_force_phase_cycle":peak_force_phase,"max_compliant_gap_m":max_penetration,"active_set_converged":convergence}),
    )
}
fn analytical() -> R<Value> {
    let mut p = AnatomyProfile::reference();
    let edge = 150.;
    p.couplings = vec![TissueCoupling {
        a: A,
        b: B,
        stiffness_n_m: edge,
        damping_n_s_m: 3.,
    }];
    let (mut s, mut i) = fresh(&p)?;
    i.loads[A as usize] = pressure(1000.);
    for _ in 0..480 {
        s.advance(H, &i)?;
    }
    let base_k = |z| {
        let v = p.zone(z);
        v.params.effective_mass_kg
            * (std::f64::consts::TAU * v.params.frequency_hz * v.frequency_axis_scale[1]).powi(2)
    };
    let (a, b) = (base_k(A), base_k(B));
    let det = a * b + edge * (a + b);
    let expected = [2. * (b + edge) / det, 2. * edge / det];
    let m = s.metrics();
    let actual = [
        m[A as usize].displacement_m[1],
        m[B as usize].displacement_m[1],
    ];
    let error = (actual[0] - expected[0])
        .abs()
        .max((actual[1] - expected[1]).abs());
    Ok(
        json!({"fixture":"two_node_static","edge_stiffness_n_m":edge,"applied_force_n":2.,"expected_y_m":expected,"actual_y_m":actual,"max_error_m":error,"pass":error<2e-6}),
    )
}
fn comparison() -> R<Value> {
    let base = AnatomyProfile::reference();
    let coupled = AnatomyProfile::reference_coupled();
    let a = compare_group(&base)?;
    let b = compare_group(&coupled)?;
    let analytic = analytical()?;
    let slow = cycle(&coupled, 0.5)?;
    let fast = cycle(&coupled, 5.)?;
    let pass = a["pass"] == true
        && b["pass"] == true
        && analytic["pass"] == true
        && a["trial"]["neighbor_hold_y_m"] == 0.0
        && b["trial"]["neighbor_hold_y_m"].as_f64().unwrap() > 0.0001
        && slow["last_cycle_work_j"].as_f64().unwrap() > 0.
        && fast["last_cycle_work_j"].as_f64().unwrap()
            > slow["last_cycle_work_j"].as_f64().unwrap()
        && fast["peak_force_n"].as_f64().unwrap() > slow["peak_force_n"].as_f64().unwrap()
        && slow["active_set_converged"] == true
        && fast["active_set_converged"] == true;
    Ok(
        json!({"pass":pass,"baseline":a,"coupled":b,"analytic":analytic,"indenter_cycles":[slow,fast]}),
    )
}
fn bench(p: AnatomyProfile) -> R<()> {
    let mut d = BodyDynamics::with_anatomy(p.clone())?;
    let mut t = Vec::with_capacity(1500);
    let mut all_converged = true;
    for i in 0..1650 {
        let t_s = i as f64 / 60.;
        let phase = t_s * std::f64::consts::TAU;
        d.set_zone_load(A, pressure(1000. + 500. * phase.sin()))?;
        d.set_zone_load(
            B,
            indenter(
                0.006 - 0.002 * phase.cos(),
                0.002 * std::f64::consts::TAU * phase.sin(),
            ),
        )?;
        let start = Instant::now();
        d.advance(1. / 60., BodyMotion::Walk)?;
        let m = d.body_metrics();
        black_box((m.contact_loads[A as usize].force_n, m.network_energy_j));
        all_converged &= m.contact_active_set_converged;
        let us = start.elapsed().as_secs_f64() * 1e6;
        if i >= 150 {
            t.push(us);
        }
    }
    t.sort_by(f64::total_cmp);
    println!(
        "{}",
        serde_json::to_string(
            &json!({"bench":"body_dynamics_contact","profile":p.id,"edges":p.couplings.len(),"samples":1500,"render_interval_s":1./60.,"substeps_per_call":4,"median_us":t[749],"p95_us":t[1424],"p99_us":t[1484],"active_set_converged_all":all_converged})
        )?
    );
    Ok(())
}
pub fn dispatch(a: &[String]) -> R<bool> {
    if a.is_empty() {
        return Ok(false);
    }
    match a[0].as_str() {
        "coupling-compare" => {
            if a.len() != 1 {
                return Err("coupling-compare takes no flags".into());
            }
            let v = comparison()?;
            println!("{}", serde_json::to_string_pretty(&v)?);
            if v["pass"] != true {
                return Err("coupling/contact comparison failed".into());
            }
        }
        "contact-bench" => {
            if a.len() != 2 {
                return Err("contact-bench <reference|coupled|compact|json-file>".into());
            }
            bench(crate::profile_cli::profile(&a[1])?)?;
        }
        _ => return Ok(false),
    }
    Ok(true)
}
