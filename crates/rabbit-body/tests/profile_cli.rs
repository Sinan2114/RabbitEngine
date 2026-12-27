use rabbit_body::{AnatomyProfile, TISSUE_FIXED_STEP_S};
use std::io::Write;
use std::process::{Command, Stdio};
const EXE: &str = env!("CARGO_BIN_EXE_rabbit-body");
#[test]
fn cli_compares_authored_profiles_and_dumps_valid_json() {
    let child = Command::new(EXE).arg("profile-compare").output().unwrap();
    assert!(
        child.status.success(),
        "{:?}",
        String::from_utf8_lossy(&child.stderr)
    );
    let v: serde_json::Value = serde_json::from_slice(&child.stdout).unwrap();
    assert_eq!(v["pass"], true);
    let r = v["results"].as_array().unwrap();
    assert_eq!(r.len(), 2);
    assert_eq!(r[0]["profile"], "reference-adult-v1");
    assert_eq!(r[1]["profile"], "compact-adult-v1");
    assert!(
        r[1]["reference_60fps"]["chest_peak_m"].as_f64().unwrap()
            < r[0]["reference_60fps"]["chest_peak_m"].as_f64().unwrap()
    );
    assert_eq!(r[0]["group_endpoint_max_component_error_m"], 0.0);
    let child = Command::new(EXE)
        .args(["profile-dump", "compact"])
        .output()
        .unwrap();
    assert!(child.status.success());
    assert_eq!(
        AnatomyProfile::from_json(&String::from_utf8(child.stdout).unwrap())
            .unwrap()
            .id,
        "compact-adult-v1"
    );
}
fn replay(payload: &str) -> std::process::Output {
    let mut child = Command::new(EXE)
        .args(["profile-replay", "reference", "-"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(payload.as_bytes())
        .unwrap();
    child.wait_with_output().unwrap()
}
#[test]
fn canonical_pose_replay_uses_actual_motion_and_rejects_bad_time() {
    let head = Command::new(EXE)
        .arg("profile-replay-schema")
        .output()
        .unwrap();
    assert!(head.status.success());
    let mut csv = String::from_utf8(head.stdout).unwrap();
    let p = AnatomyProfile::reference();
    for k in 0..=120 {
        let t = k as f64 * TISSUE_FIXED_STEP_S;
        let shift = 0.02 * (1. - (10. * t).cos());
        csv.push_str(&format!("{t:.10}"));
        for j in p.rest_joints_m {
            csv.push_str(&format!(",{:.10},{:.10},{:.10}", j[0], j[1] + shift, j[2]));
        }
        csv.push('\n');
    }
    let out = replay(&csv);
    assert!(
        out.status.success(),
        "{:?}",
        String::from_utf8_lossy(&out.stderr)
    );
    let out = String::from_utf8(out.stdout).unwrap();
    assert_eq!(out.lines().count(), 122);
    let max = out
        .lines()
        .skip(1)
        .map(|row| row.split(',').nth(1).unwrap().parse::<f64>().unwrap())
        .fold(0., f64::max);
    assert!(max > 0.001 && max < 0.0200001);
    let bad = csv.replacen("\n0.0041666667,", "\n0.0133333333,", 1);
    assert_ne!(bad, csv);
    assert_eq!(replay(&bad).status.code(), Some(2));
}
