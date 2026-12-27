//! C2 physically constrained trajectory diagnostics; no data-fitting path.
use rabbit_body::{
    compare_gait_curve, compare_vertical_grf, sample_c2_gait, AnatomyProfile, C2GaitCycle,
    C2GaitDynamics, GaitCurveMetrics, GaitHoldout, GaitReference, GAIT_COMPARABLE,
};
use serde_json::{json, Value};
use std::error::Error;
type R<T> = Result<T, Box<dyn Error>>;
fn diag(c: &C2GaitCycle) -> Value {
    let d = c.diagnostics;
    let s = c.support_diagnostics;
    json!({"profile":c.profile_id,"requested_hz":c.requested_frequency_hz,"effective_hz":c.effective_frequency_hz,"stride_duration_s_model_only":c.stride_duration_s,
        "max_root_speed_m_s":d.max_root_speed_m_s,"max_joint_speed_m_s":d.max_joint_speed_m_s,"max_root_accel_m_s2":d.max_root_accel_m_s2,
        "min_virtual_sole_clearance_m":d.minimum_sole_clearance_m,"max_virtual_swing_clearance_m":d.peak_swing_clearance_m,
        "supported_tick_fraction":d.supported_tick_fraction,"max_tissue_displacement_m":d.max_tissue_displacement_m,"fixed_ticks":d.fixed_ticks,
        "min_total_support_bw":s.min_total_support_bw,"max_total_support_bw":s.max_total_support_bw,"min_foot_force_n":s.min_foot_force_n,
        "max_com_vertical_accel_m_s2":s.max_com_vertical_accel_m_s2,"max_com_accel_m_s2":s.max_com_accel_m_s2,
        "vertical_impulse_over_body_weight_times_model_stride":s.normalized_vertical_impulse,
        "net_vertical_com_work_j":s.net_vertical_com_work_j,"max_contact_complementarity_n_m":s.max_contact_complementarity_n_m,
        "min_leg_reach_margin_m":s.min_leg_reach_margin_m,
    })
}
fn metric(m: GaitCurveMetrics) -> Value {
    json!({"variable":m.variable.name(),"convention":m.variable.convention(),"rmse_deg":m.rmse_deg,"mae_deg":m.mae_deg,"bias_deg":m.bias_deg,
        "within_one_sd_percent":m.within_one_sd_percent,"reference_min_deg":m.reference_min_deg,"reference_max_deg":m.reference_max_deg,
        "engine_min_deg":m.engine_min_deg,"engine_max_deg":m.engine_max_deg,
        "reference_peak_phase_percent":m.reference_peak_phase_percent,"engine_peak_phase_percent":m.engine_peak_phase_percent,"peak_phase_error_percent":m.peak_phase_error_percent})
}
fn bench(p: AnatomyProfile, hz: f64) -> R<()> {
    let mut r = C2GaitDynamics::with_anatomy(p, hz)?;
    let mut times = Vec::with_capacity(1500);
    for i in 0..1650 {
        let start = std::time::Instant::now();
        r.advance(1. / 60.)?;
        std::hint::black_box((r.joints()[17], r.body_metrics().max_tissue_displacement_m));
        let elapsed = start.elapsed().as_secs_f64() * 1000.;
        if i >= 150 {
            times.push(elapsed);
        }
    }
    times.sort_by(f64::total_cmp);
    println!(
        "{}",
        json!({"benchmark":"C2 pose + centroid + tissue CPU, no renderer","profile":r.anatomy().id,"requested_hz":hz,"effective_hz":r.plan().effective_frequency_hz(),"modeled_frame_hz":60,"fixed_substeps":4,
        "samples":1500,"warmup_frames":150,"median_ms":times[749],"p95_ms":times[1424],"p99_ms":times[1484]})
    );
    Ok(())
}
pub fn dispatch(a: &[String]) -> R<bool> {
    if !matches!(
        a.first().map(String::as_str),
        Some("c2-cycle" | "c2-compare" | "c2-bench")
    ) {
        return Ok(false);
    }
    if !(2..=3).contains(&a.len()) {
        return Err("c2-cycle|c2-compare|c2-bench <profile> [requested_hz]".into());
    }
    let p = crate::profile_cli::profile(&a[1])?;
    let hz = a
        .get(2)
        .map(|s| s.parse::<f64>())
        .transpose()?
        .unwrap_or(0.9);
    if a[0] == "c2-bench" {
        bench(p, hz)?;
        return Ok(true);
    }
    let c = sample_c2_gait(&p, hz)?;
    if a[0] == "c2-cycle" {
        println!("{}", serde_json::to_string_pretty(&diag(&c))?);
        return Ok(true);
    }
    let wbds = GaitReference::embedded()?;
    let seen = GaitHoldout::embedded()?;
    let mut development = Vec::new();
    let mut external_seen = Vec::new();
    for v in GAIT_COMPARABLE {
        let points = c.samples.map(|s| s.angle_deg(v).unwrap());
        development.push(metric(compare_gait_curve(v, &points, wbds.band(v))?));
        external_seen.push(metric(compare_gait_curve(
            v,
            &points,
            seen.band(v).unwrap(),
        )?));
    }
    let f = compare_vertical_grf(
        &c.samples.map(|s| s.estimated_right_support_bw),
        &c.samples.map(|s| s.contact[1]),
        seen.vertical_grf_band(),
    )?;
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "method":"experimental geometry-constrained C2 path with required vertical support, no reference fit, no horizontal force/moment solution",
            "model_diagnostics":diag(&c),
            "wbds_known_development_aggregate_angles":development,
            "schreiber_already_seen_external_diagnostic_NOT_independent_validation":{
                "angles":external_seen,"right_vertical_bw":{"rmse_bw":f.rmse_bw,"mae_bw":f.mae_bw,"bias_bw":f.bias_bw,
                    "reference_peak_bw":f.reference_peak_bw,"engine_peak_bw":f.engine_peak_bw,"reference_peak_phase_percent":f.reference_peak_phase_percent,
                    "engine_peak_phase_percent":f.engine_peak_phase_percent,"within_one_sd_percent":f.within_one_sd_percent,
                    "reference_phase_above_threshold_percent":f.reference_phase_above_threshold_percent,"engine_phase_above_threshold_percent":f.engine_phase_above_threshold_percent}
            }
        }))?
    );
    Ok(true)
}
