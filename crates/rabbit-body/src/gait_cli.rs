//! CLI for reproducible aggregate reference comparisons. No fitting.
use rabbit_body::{
    compare_gait, compare_holdout, BodyDynamics, BodyMotion, GaitComparison, GaitHoldout,
    GaitReference, GaitStyle, GaitVariable, GAIT_COMPARABLE, GAIT_HOLDOUT_ANGLES_SHA256,
    GAIT_HOLDOUT_GRF_SHA256, GAIT_HOLDOUT_LICENSE, GAIT_HOLDOUT_VERSION, GAIT_REFERENCE_COMMIT,
    GAIT_REFERENCE_LICENSE, GAIT_REFERENCE_SHA256, GAIT_REFERENCE_VERSION, GAIT_VARIABLES,
    GRF_PHASE_THRESHOLD_BW,
};
use serde_json::{json, Value};
use std::error::Error;
type R<T> = Result<T, Box<dyn Error>>;
fn style(s: &str) -> R<GaitStyle> {
    match s {
        "legacy" => Ok(GaitStyle::Legacy),
        "pendular" => Ok(GaitStyle::Pendular),
        "reference-calibrated" => Ok(GaitStyle::ReferenceCalibrated),
        _ => Err("gait style must be legacy, pendular or reference-calibrated".into()),
    }
}
fn report(c: &GaitComparison, same_cohort: bool) -> Value {
    let a = c.samples;
    let metrics: Vec<_> = c
        .metrics
        .iter()
        .map(|m| {
            json!({
                "variable": m.variable.name(), "convention": m.variable.convention(),
                "rmse_deg":m.rmse_deg,"mae_deg":m.mae_deg,"bias_deg":m.bias_deg,
                "reference_min_deg":m.reference_min_deg,"reference_max_deg":m.reference_max_deg,
                "engine_min_deg":m.engine_min_deg,"engine_max_deg":m.engine_max_deg,
                "within_one_sd_percent":m.within_one_sd_percent,
                "reference_peak_phase_percent":m.reference_peak_phase_percent,
                "engine_peak_phase_percent":m.engine_peak_phase_percent,
                "peak_phase_error_percent":m.peak_phase_error_percent,
            })
        })
        .collect();
    let closure = [
        GaitVariable::HipFlexion,
        GaitVariable::KneeFlexion,
        GaitVariable::AnkleDorsiflexion,
    ]
    .map(|v| (a[100].angle_deg(v).unwrap() - a[0].angle_deg(v).unwrap()).abs());
    json!({
        "profile":c.profile_id,"style":c.style.name(),"stride_duration_model_s":c.stride_duration_s,
        "same_cohort_calibration":same_cohort && c.style==GaitStyle::ReferenceCalibrated,
        "trajectory_calibration_source":if c.style==GaitStyle::ReferenceCalibrated {Some(GAIT_REFERENCE_VERSION)}else{None},
        "metrics":metrics,
        "fixed_tick_diagnostics":{"fixed_ticks":c.diagnostics.fixed_ticks,"max_root_speed_m_s":c.diagnostics.max_root_speed_m_s,"max_joint_speed_m_s":c.diagnostics.max_joint_speed_m_s,"max_root_accel_m_s2":c.diagnostics.max_root_accel_m_s2,"minimum_sole_clearance_m":c.diagnostics.minimum_sole_clearance_m,"peak_swing_clearance_m":c.diagnostics.peak_swing_clearance_m,"supported_tick_fraction":c.diagnostics.supported_tick_fraction,"max_tissue_displacement_m":c.diagnostics.max_tissue_displacement_m},
        "model_only_checks": {
            "pelvis_single_support_sample_m":a[30].pelvis_y_m,"pelvis_double_support_sample_m":a[5].pelvis_y_m,
            "pelvis_midstance_minus_double_support_m":a[30].pelvis_y_m-a[5].pelvis_y_m,
            "com_midstance_minus_double_support_m":a[30].com_y_m-a[5].com_y_m,
            "single_support_contact_sample":a[30].contact,"double_support_contact_sample":a[5].contact,
            "right_phase_cycle_closure_error_deg": closure,
        },
    })
}
pub fn dispatch(a: &[String]) -> R<bool> {
    if a.first().map(String::as_str) == Some("gait-bench") {
        return bench(a);
    }
    if matches!(
        a.first().map(String::as_str),
        Some("gait-holdout" | "gait-holdout-curves")
    ) {
        return holdout(a);
    }
    if !matches!(
        a.first().map(String::as_str),
        Some("gait-compare" | "gait-curves")
    ) {
        return Ok(false);
    }
    if !(2..=3).contains(&a.len()) {
        return Err("gait-compare <profile> [legacy|pendular|reference-calibrated|both|all]; gait-curves <profile> [legacy|pendular|reference-calibrated]".into());
    }
    let p = crate::profile_cli::profile(&a[1])?;
    let reference = GaitReference::embedded()?;
    if a[0] == "gait-compare" {
        let styles = match a.get(2).map(String::as_str).unwrap_or("both") {
            "both" => vec![GaitStyle::Legacy, GaitStyle::Pendular],
            "all" => vec![
                GaitStyle::Legacy,
                GaitStyle::Pendular,
                GaitStyle::ReferenceCalibrated,
            ],
            s => vec![style(s)?],
        };
        let mut reports = Vec::new();
        for s in styles {
            reports.push(report(&compare_gait(&p, s, &reference)?, true));
        }
        let unsupported: Vec<_> = GAIT_VARIABLES
            .into_iter()
            .filter(|v| !v.comparable())
            .map(|v| json!({"variable":v.name(),"reason":v.convention()}))
            .collect();
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "reference":{"dataset":GAIT_REFERENCE_VERSION,"license":GAIT_REFERENCE_LICENSE,"commit":GAIT_REFERENCE_COMMIT,"expected_sha256":GAIT_REFERENCE_SHA256,"subjects":24,"units":"degrees","phases":101,"right_limb":true,"physical_duration_s":null,"grf_available":false,
                    "doi":"https://doi.org/10.7717/peerj.4640","schema_validated":true,
                    "hash_verification":"Run fixtures/reference-motion/verify-fixture.ps1; digest not recomputed by this binary."},
                "comparison":"descriptive phase-aligned sagittal proxy; no fitted phase/offset; 101 equal-weight samples; mean +/- 1 SD is not a clinical acceptance band",
                "phase_zero":"right initial contact command after warmup, not measured event; baseline support",
                "not_comparable":unsupported,"reports":reports,
            }))?
        );
    } else {
        let variant = style(a.get(2).map(String::as_str).unwrap_or("legacy"))?;
        let c = compare_gait(&p, variant, &reference)?;
        println!("variable,phase_percent,model_phase_time_s,reference_mean_deg,reference_sd_deg,engine_proxy_deg,pelvis_y_m,com_y_m,left_contact_modeled,right_contact_modeled");
        for v in GAIT_VARIABLES {
            for (s, b) in c.samples.iter().zip(reference.band(v)) {
                let engine = s
                    .angle_deg(v)
                    .map(|x| format!("{x:.8}"))
                    .unwrap_or_default();
                println!(
                    "{},{},{:.8},{:.8},{:.8},{},{:.8},{:.8},{},{}",
                    v.name(),
                    s.phase_percent,
                    c.stride_duration_s * f64::from(s.phase_percent) / 100.,
                    b.mean_deg,
                    b.sd_deg,
                    engine,
                    s.pelvis_y_m,
                    s.com_y_m,
                    u8::from(s.contact[0]),
                    u8::from(s.contact[1])
                );
            }
        }
    }
    Ok(true)
}
fn holdout(a: &[String]) -> R<bool> {
    if !(2..=3).contains(&a.len()) {
        return Err("gait-holdout <profile> [legacy|pendular|reference-calibrated|all]; gait-holdout-curves <profile> [style]".into());
    }
    let p = crate::profile_cli::profile(&a[1])?;
    let reference = GaitHoldout::embedded()?;
    if a[0] == "gait-holdout" {
        let styles = match a.get(2).map(String::as_str).unwrap_or("all") {
            "all" => vec![
                GaitStyle::Legacy,
                GaitStyle::Pendular,
                GaitStyle::ReferenceCalibrated,
            ],
            s => vec![style(s)?],
        };
        let mut reports = Vec::new();
        for s in styles {
            let scored = compare_holdout(&p, s, &reference)?;
            let cycle = scored.cycle;
            let mut j = report(
                &GaitComparison {
                    style: s,
                    profile_id: cycle.profile_id,
                    stride_duration_s: cycle.stride_duration_s,
                    samples: cycle.samples,
                    metrics: scored.metrics,
                    diagnostics: cycle.diagnostics,
                },
                false,
            );
            let f = scored.vertical_grf_metrics;
            j["estimated_right_vertical_support_vs_measured_grf"] = json!({
                "units":"BW (dimensionless)","rmse_bw":f.rmse_bw,"mae_bw":f.mae_bw,"bias_bw":f.bias_bw,
                "reference_peak_bw":f.reference_peak_bw,"engine_peak_bw":f.engine_peak_bw,
                "reference_peak_phase_percent":f.reference_peak_phase_percent,"engine_peak_phase_percent":f.engine_peak_phase_percent,
                "peak_phase_error_percent":f.peak_phase_error_percent,"within_one_sd_percent":f.within_one_sd_percent,
                "phase_threshold_bw":GRF_PHASE_THRESHOLD_BW,"reference_phase_above_threshold_percent":f.reference_phase_above_threshold_percent,
                "engine_phase_above_threshold_percent":f.engine_phase_above_threshold_percent,"engine_contact_flag_percent":f.engine_contact_flag_percent,
                "model":"inferred vertical right-foot share from prescribed COM acceleration; not collision/inverse dynamics; no force fitting or physical impulse comparison"
            });
            reports.push(j);
        }
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "reference":{"dataset":GAIT_HOLDOUT_VERSION,"license":GAIT_HOLDOUT_LICENSE,"subjects":50,
                    "angles_sha256_expected":GAIT_HOLDOUT_ANGLES_SHA256,"grf_sha256_expected":GAIT_HOLDOUT_GRF_SHA256,
                    "doi":"https://doi.org/10.1038/s41597-019-0124-4","aggregate_doi":"https://doi.org/10.5281/zenodo.24016895",
                    "right_limb":true,"physical_duration_s":null,"grf_units":"BW upward","schema_validated":true,
                    "hash_verification":"Verify fixture README digests with Get-FileHash; not computed here."},
                "comparison":"independent cohort descriptive comparison of frozen model; same phase and angles as WBDS; no fitting on holdout; no clinical validity",
                "freeze":"docs/reference-calibrated-gait-v1-freeze.md",
                "reports":reports,
            }))?
        );
    } else {
        let variant = style(
            a.get(2)
                .map(String::as_str)
                .unwrap_or("reference-calibrated"),
        )?;
        let c = compare_holdout(&p, variant, &reference)?.cycle;
        println!("variable,unit,phase_percent,model_phase_time_s,reference_mean,reference_sd,engine_estimate");
        for v in GAIT_COMPARABLE {
            for (s, b) in c.samples.iter().zip(reference.band(v).unwrap()) {
                println!(
                    "{},degrees,{},{:.8},{:.8},{:.8},{:.8}",
                    v.name(),
                    s.phase_percent,
                    c.stride_duration_s * f64::from(s.phase_percent) / 100.,
                    b.mean_deg,
                    b.sd_deg,
                    s.angle_deg(v).unwrap()
                );
            }
        }
        for (s, b) in c.samples.iter().zip(reference.vertical_grf_band()) {
            println!(
                "vertical_grf,BW,{},{:.8},{:.8},{:.8},{:.8}",
                s.phase_percent,
                c.stride_duration_s * f64::from(s.phase_percent) / 100.,
                b.mean_bw,
                b.sd_bw,
                s.estimated_right_support_bw
            );
        }
    }
    Ok(true)
}
fn bench(a: &[String]) -> R<bool> {
    if !(2..=4).contains(&a.len()) {
        return Err("gait-bench <profile> [style] [cadence_hz]".into());
    }
    let p = crate::profile_cli::profile(&a[1])?;
    let s = style(
        a.get(2)
            .map(String::as_str)
            .unwrap_or("reference-calibrated"),
    )?;
    let hz = a
        .get(3)
        .map(|s| s.parse::<f64>())
        .transpose()?
        .unwrap_or(0.9);
    let mut r = BodyDynamics::with_anatomy(p)?;
    r.set_gait_style(s);
    r.set_walk_frequency_hz(hz)?;
    let mut times = Vec::with_capacity(1500);
    for i in 0..1650 {
        let start = std::time::Instant::now();
        r.advance(1. / 60., BodyMotion::Walk)?;
        std::hint::black_box((r.joints()[17], r.body_metrics().max_tissue_displacement_m));
        let elapsed = start.elapsed().as_secs_f64() * 1000.;
        if i >= 150 {
            times.push(elapsed);
        }
    }
    times.sort_by(f64::total_cmp);
    println!(
        "{}",
        json!({"benchmark":"geometry-free gait + tissue CPU", "style":s.name(),"cadence_hz":hz,"frame_hz":60,"fixed_substeps":4,
        "warmup_frames":150,"samples":1500,"median_ms":times[749],"p95_ms":times[1424],"p99_ms":times[1484],"profile":r.anatomy().id,"render_included":false})
    );
    Ok(true)
}
