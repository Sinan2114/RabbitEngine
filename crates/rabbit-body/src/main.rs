mod c2_cli;
mod gait_cli;
mod network_cli;
mod profile_cli;
use rabbit_body::{ArmRig, BodyEquipment, BodyMotion, BodyRig, Detail, TissueZone};
use rabbit_contracts::SurfaceSource;
use std::{
    env,
    error::Error,
    hint::black_box,
    io::{self, Write},
    time::Instant,
};
const USAGE:&str="rabbit-body c2-cycle <profile> [requested_hz]\nrabbit-body c2-compare <profile> [requested_hz]\nrabbit-body c2-bench <profile> [requested_hz]\nrabbit-body gait-compare <profile> [legacy|pendular|reference-calibrated|both|all]\nrabbit-body gait-curves <profile> [legacy|pendular|reference-calibrated]\nrabbit-body gait-holdout <profile> [legacy|pendular|reference-calibrated|all]\nrabbit-body gait-holdout-curves <profile> [legacy|pendular|reference-calibrated]\nrabbit-body gait-bench <profile> [style] [cadence_hz]\nrabbit-body coupling-compare\nrabbit-body contact-bench <reference|coupled|compact|json-file>\nrabbit-body profile-dump <reference|compact|json-file>\nrabbit-body profile-compare [profile ...]\nrabbit-body profile-bench <reference|compact|json-file>\nrabbit-body profile-replay-schema\nrabbit-body profile-replay <profile> <canonical.csv|->\nrabbit-body body <stand|walk|jump|squat> <baseline|cloth|armor> <seconds:0..30> [close|far|high]\nrabbit-body body-bench [close|far|high]\nrabbit-body body-pulse <x|y|z> <acceleration_m_s2> <baseline|cloth|armor> [close|far|high]\nrabbit-body body-obj <stand|walk|jump|squat> <baseline|cloth|armor> <seconds:0..30> [close|far|high]\nrabbit-body hold <angle_deg:0..135> <hand_kg:0..20> [close|far]\nrabbit-body bench [close|far]\nrabbit-body press <peak_kpa:0..12> [close|far]\nrabbit-body obj <angle_deg> <hand_kg> [close|far]  (stdout, no files overwritten)";
fn detail(s: Option<&String>) -> Result<Detail, &'static str> {
    match s.map(String::as_str).unwrap_or("close") {
        "close" => Ok(Detail::Close),
        "far" => Ok(Detail::Far),
        _ => Err("detail must be close or far"),
    }
}
fn body_rig(s: Option<&String>) -> Result<BodyRig, &'static str> {
    if s.map(String::as_str) == Some("high") {
        Ok(BodyRig::new_high_detail())
    } else {
        Ok(BodyRig::new(detail(s)?))
    }
}
fn equipment(s: &str) -> Result<BodyEquipment, &'static str> {
    match s {
        "baseline" => Ok(BodyEquipment::Baseline),
        "cloth" => Ok(BodyEquipment::Cloth),
        "armor" => Ok(BodyEquipment::Armor),
        _ => Err("unknown equipment"),
    }
}
fn run() -> Result<(), Box<dyn Error>> {
    let a: Vec<_> = env::args().skip(1).collect();
    if a.is_empty() || matches!(a[0].as_str(), "help" | "-h" | "--help") {
        println!("{USAGE}");
        return Ok(());
    }
    if c2_cli::dispatch(&a)?
        || gait_cli::dispatch(&a)?
        || network_cli::dispatch(&a)?
        || profile_cli::dispatch(&a)?
    {
        return Ok(());
    }
    if matches!(a[0].as_str(), "body" | "body-obj") && (4..=5).contains(&a.len()) {
        let motion = match a[1].as_str() {
            "stand" => BodyMotion::Stand,
            "walk" => BodyMotion::Walk,
            "jump" => BodyMotion::Jump,
            "squat" | "barbell-squat" => BodyMotion::BarbellSquat,
            _ => return Err("unknown motion".into()),
        };
        let eq = equipment(&a[2])?;
        let seconds = a[3].parse::<f64>()?;
        if !(0. ..=30.).contains(&seconds) {
            return Err("seconds must be in [0,30]".into());
        }
        let mut r = body_rig(a.get(4))?;
        r.set_equipment(eq);
        if eq != BodyEquipment::Baseline {
            for _ in 0..60 {
                r.advance(1. / 60., BodyMotion::Stand)?;
            }
        }
        if motion == BodyMotion::BarbellSquat {
            r.prepare_barbell_squat()?;
        }
        if a[0] == "body" {
            println!("time_s,root_y_m,left_contact,right_contact,max_tissue_mm,tissue_energy_j,volume_error,armor_kg,left_thigh_force_n,right_thigh_force_n");
        }
        let frames = (seconds * 60.).round() as usize;
        for i in 0..=frames {
            if i > 0 {
                r.advance(1. / 60., motion)?;
            }
            if a[0] == "body" && (i % 6 == 0 || i == frames) {
                let m = r.body_metrics();
                println!(
                    "{:.5},{:.5},{},{},{:.5},{:.6},{:.8},{:.3},{:.3},{:.3}",
                    m.time_s,
                    m.root_y_m,
                    m.floor_contact[0] as u8,
                    m.floor_contact[1] as u8,
                    m.max_tissue_displacement_m * 1000.,
                    m.tissue_energy_j,
                    m.max_envelope_volume_error,
                    m.equipment_mass_kg,
                    m.thighs[0].force_n,
                    m.thighs[1].force_n
                );
            }
        }
        r.topology().validate()?;
        r.topology().validate_frame(r.frame())?;
        if a[0] == "body-obj" {
            let mut o = io::BufWriter::new(io::stdout().lock());
            writeln!(
                o,
                "# RabbitEngine full-body engineering envelope. Metres, +Y up, CCW"
            )?;
            for p in &r.frame().positions {
                writeln!(o, "v {} {} {}", p[0], p[1], p[2])?;
            }
            for n in &r.frame().normals {
                writeln!(o, "vn {} {} {}", n[0], n[1], n[2])?;
            }
            for region in r.regions() {
                writeln!(o, "g {:?}", region.part)?;
                let ix = &r.topology().indices[region.first_index as usize
                    ..(region.first_index + region.index_count) as usize];
                for t in ix.chunks_exact(3) {
                    writeln!(
                        o,
                        "f {0}//{0} {1}//{1} {2}//{2}",
                        t[0] + 1,
                        t[1] + 1,
                        t[2] + 1
                    )?;
                }
            }
        }
        return Ok(());
    }
    if a[0] == "body-pulse" && (4..=5).contains(&a.len()) {
        let axis = match a[1].as_str() {
            "x" => 0,
            "y" => 1,
            "z" => 2,
            _ => return Err("axis must be x/y/z".into()),
        };
        let acceleration = a[2].parse::<f64>()?;
        let mut vector = [0.; 3];
        vector[axis] = acceleration;
        let mut r = body_rig(a.get(4))?;
        r.set_equipment(equipment(&a[3])?);
        for _ in 0..60 {
            r.advance(1. / 60., BodyMotion::Stand)?;
        }
        r.set_base_acceleration_m_s2(vector)?;
        println!("time_s,accel_m_s2,chest_axis_mm,hip_axis_mm,max_tissue_mm,energy_j,volume_error");
        for i in 1..=120 {
            if i == 61 {
                r.set_base_acceleration_m_s2([0.; 3])?;
            }
            r.advance(1. / 60., BodyMotion::Stand)?;
            if i % 6 == 0 {
                let m = r.body_metrics();
                println!(
                    "{:.5},{:.3},{:.6},{:.6},{:.6},{:.8},{:.9}",
                    i as f64 / 60.,
                    m.external_acceleration_m_s2[axis],
                    m.tissues[TissueZone::LeftChest as usize].displacement_m[axis] * 1000.,
                    m.tissues[TissueZone::LeftHip as usize].displacement_m[axis] * 1000.,
                    m.max_tissue_displacement_m * 1000.,
                    m.tissue_energy_j,
                    m.max_envelope_volume_error
                );
            }
        }
        return Ok(());
    }
    if a[0] == "body-bench" && a.len() <= 2 {
        let d = a.get(1).map(String::as_str).unwrap_or("close");
        let mut r = body_rig(a.get(1))?;
        let mut us = Vec::with_capacity(1500);
        for i in 0..1650 {
            let a = Instant::now();
            r.advance(1. / 60., BodyMotion::Walk)?;
            black_box((
                r.frame().positions[37],
                r.body_metrics().max_tissue_displacement_m,
            ));
            let elapsed = a.elapsed().as_secs_f64() * 1e6;
            if i >= 150 {
                us.push(elapsed);
            }
        }
        us.sort_by(f64::total_cmp);
        println!("bench=full_body_cpu detail={d:?} vertices={} triangles={} samples={} median_us={:.2} p95_us={:.2} p99_us={:.2}",r.topology().vertex_count,r.topology().indices.len()/3,us.len(),us[749],us[1424],us[1484]);
        return Ok(());
    }
    if a[0] == "press" && (2..=3).contains(&a.len()) {
        let pa = a[1].parse::<f64>()? * 1000.;
        let mut rig = ArmRig::new(detail(a.get(2))?);
        println!("time_s,peak_pressure_pa,indentation_mm");
        for press in [pa, 0.] {
            rig.set_skin_pressure_pa(press)?;
            for i in 1..=120 {
                rig.advance(1. / 120., std::f64::consts::FRAC_PI_2, 1.)?;
                if matches!(i, 1 | 12 | 60 | 120) {
                    let m = rig.metrics();
                    println!(
                        "{:.5},{:.1},{:.6}",
                        rig.frame().time_s,
                        m.skin_pressure_pa,
                        m.skin_indentation_m * 1000.
                    );
                }
            }
        }
        return Ok(());
    }
    if a[0] == "bench" && a.len() <= 2 {
        let d = detail(a.get(1))?;
        let mut rig = ArmRig::new(d);
        let mut us = Vec::with_capacity(1500);
        for i in 0..1650 {
            let time = i as f64 / 120.;
            let q = (67.5 + 55. * (time * 0.9).sin()).to_radians();
            let load = 1.5 + 1.5 * (time * 0.7).cos();
            let now = Instant::now();
            rig.set_skin_pressure_pa(4000. * (1. + time.sin()))?;
            rig.advance(1. / 120., q, load)?;
            black_box((rig.frame().positions[37], rig.frame().normals[15]));
            let elapsed = now.elapsed().as_secs_f64() * 1e6;
            if i >= 150 {
                us.push(elapsed);
            }
        }
        us.sort_by(f64::total_cmp);
        println!("bench=body_cpu detail={d:?} vertices={} triangles={} samples={} median_us={:.2} p95_us={:.2} p99_us={:.2}",
            rig.topology().vertex_count,rig.topology().indices.len()/3,us.len(),us[749],us[1424],us[1484]);
        return Ok(());
    }
    if !matches!(a[0].as_str(), "hold" | "obj") || !(3..=4).contains(&a.len()) {
        return Err(USAGE.into());
    }
    let angle = a[1].parse::<f64>()?.to_radians();
    let load = a[2].parse::<f64>()?;
    let mut rig = ArmRig::new(detail(a.get(3))?);
    for _ in 0..120 {
        rig.advance(1. / 120., angle, load)?;
    }
    rig.topology().validate()?;
    rig.topology().validate_frame(rig.frame())?;
    if a[0] == "obj" {
        let mut o = io::BufWriter::new(io::stdout().lock());
        writeln!(
            o,
            "# RabbitEngine Skin 1: metres, +Y up, CCW. Pose: {:.3} deg, load {load} kg.",
            angle.to_degrees()
        )?;
        writeln!(o, "o elbow_skin")?;
        for p in &rig.frame().positions {
            writeln!(o, "v {} {} {}", p[0], p[1], p[2])?;
        }
        for n in &rig.frame().normals {
            writeln!(o, "vn {} {} {}", n[0], n[1], n[2])?;
        }
        for t in rig.topology().indices.chunks_exact(3) {
            writeln!(
                o,
                "f {0}//{0} {1}//{1} {2}//{2}",
                t[0] + 1,
                t[1] + 1,
                t[2] + 1
            )?;
        }
        o.flush()?;
    } else {
        let m = rig.metrics();
        println!("time_s,angle_deg,hand_load_kg,required_nm,supplied_nm,residual_nm,flex_activation,flex_force_n,ext_force_n,flex_fiber_m,flex_tendon_extension_m,flex_belly_radius_m");
        println!(
            "{:.6},{:.3},{:.3},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.8},{:.8},{:.8}",
            rig.frame().time_s,
            angle.to_degrees(),
            load,
            m.required_torque_nm,
            m.supplied_torque_nm,
            m.residual_torque_nm,
            m.flexor.activation,
            m.flexor.force_n,
            m.extensor.force_n,
            m.flexor.fiber_length_m,
            m.flexor.tendon_extension_m,
            m.flexor.belly_radius_m
        );
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(2);
    }
}
