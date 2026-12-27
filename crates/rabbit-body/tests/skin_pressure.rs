use rabbit_body::{ArmRig, BodyError, Detail};
use rabbit_contracts::SurfaceSource;
use std::f64::consts::FRAC_PI_2 as Q;
fn norm_delta(a: [f32; 3], b: [f32; 3]) -> f32 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y) * (x - y))
        .sum::<f32>()
        .sqrt()
}
#[test]
fn pressure_is_local_recovers_and_modifies_real_snapshot_not_only_telemetry() {
    for lod in [Detail::Close, Detail::Far] {
        let mut p = ArmRig::new(lod);
        let mut free = ArmRig::new(lod);
        p.set_skin_pressure_pa(8000.).unwrap();
        for _ in 0..60 {
            p.advance(1. / 60., Q, 1.).unwrap();
            free.advance(1. / 60., Q, 1.).unwrap();
        }
        let m = p.metrics();
        assert!((m.skin_indentation_m - 0.00256).abs() < 0.000001);
        assert_eq!(m.flexor.force_n, free.metrics().flexor.force_n);
        let mut high = 0.;
        let mut affected = 0;
        for (&u, &v) in p.frame().positions.iter().zip(&free.frame().positions) {
            let d = norm_delta(u, v);
            if d > 0.0001 {
                affected += 1;
                assert!(u[2] < v[2]);
            }
            if d > high {
                high = d;
            }
        }
        assert!(high > 0.0022 && high < 0.00257, "{high}");
        assert!(affected > 0 && affected < p.frame().positions.len() / 6);
        p.topology().validate_frame(p.frame()).unwrap();
        p.set_skin_pressure_pa(0.).unwrap();
        let mut last = m.skin_indentation_m;
        for _ in 0..60 {
            p.advance(1. / 60., Q, 1.).unwrap();
            assert!(p.metrics().skin_indentation_m < last);
            last = p.metrics().skin_indentation_m;
        }
        assert!(last < 1e-7);
        let max = p
            .frame()
            .positions
            .iter()
            .zip(&free.frame().positions)
            .map(|(&a, &b)| norm_delta(a, b))
            .fold(0., f32::max);
        assert!(max < 1e-6);
    }
}
#[test]
fn analytic_pressure_transient_is_rate_invariant_and_invalid_command_is_atomic() {
    for fps in [20, 30, 60, 120] {
        let mut p = ArmRig::new(Detail::Far);
        p.set_skin_pressure_pa(12000.).unwrap();
        assert_eq!(
            p.set_skin_pressure_pa(f64::NAN),
            Err(BodyError::SkinPressure)
        );
        assert_eq!(p.set_skin_pressure_pa(-1.), Err(BodyError::SkinPressure));
        assert!(p.set_skin_pressure_pa(12001.).is_err());
        for _ in 0..fps / 10 {
            p.advance(1. / fps as f64, Q, 0.).unwrap();
        }
        let expected = 0.00384 * (1. - (-0.1_f64 / 0.09).exp());
        assert!((p.metrics().skin_indentation_m - expected).abs() < 1e-12);
    }
}
#[test]
fn public_cli_pressure_demo_prints_press_and_release_and_rejects_bad_input() {
    use std::process::Command;
    let exe = env!("CARGO_BIN_EXE_rabbit-body");
    let r = Command::new(exe)
        .args(["press", "8", "far"])
        .output()
        .unwrap();
    assert!(r.status.success());
    let out = String::from_utf8(r.stdout).unwrap();
    assert_eq!(out.lines().count(), 9);
    assert!(out.contains("1.00000,8000.0,2.559"));
    assert!(out.contains("2.00000,0.0,0.0000"));
    assert_eq!(
        Command::new(exe)
            .args(["hold", "90", "-1"])
            .output()
            .unwrap()
            .status
            .code(),
        Some(2)
    );
}
