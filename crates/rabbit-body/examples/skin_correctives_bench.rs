//! CPU diagnostic microbenchmark. Excludes GPU, mesh updates and simulation.
use rabbit_body::{joint_bend_correctives, measure_edge_strain, AnatomyProfile, Joint};
use std::{hint::black_box, time::Instant};

const BATCHES: usize = 100;
const CALLS: usize = 2000;

fn benchmark(mut sample: impl FnMut()) -> (f64, f64) {
    for _ in 0..CALLS {
        sample();
    }
    let mut ns_per_call = [0.; BATCHES];
    for elapsed in &mut ns_per_call {
        let t = Instant::now();
        for _ in 0..CALLS {
            sample();
        }
        *elapsed = t.elapsed().as_secs_f64() * 1e9 / CALLS as f64;
    }
    ns_per_call.sort_by(f64::total_cmp);
    (ns_per_call[BATCHES / 2], ns_per_call[94])
}

fn main() {
    let rest = AnatomyProfile::reference()
        .rest_joints_m
        .map(|p| p.map(|x| x as f32));
    let mut current = rest;
    // Synthetic perturbations near the canonical joint frame, just to avoid a
    // trivial rest-only benchmark. No reconstructed human mesh is involved.
    current[Joint::LeftWrist as usize][2] += 0.1;
    current[Joint::RightWrist as usize][2] += 0.1;
    current[Joint::LeftAnkle as usize][2] += 0.12;
    current[Joint::RightAnkle as usize][2] += 0.12;
    let (p50, p95) = benchmark(|| {
        black_box(joint_bend_correctives(black_box(&rest), black_box(&current)).unwrap());
    });
    println!("four_hinge_drivers_validated: p50={p50:.2} ns/call p95={p95:.2} ns/call");
    let (p50, p95) = benchmark(|| {
        black_box(measure_edge_strain(black_box(0.01), black_box(0.0075)).unwrap());
    });
    println!("edge_length_strain_validated: p50={p50:.2} ns/call p95={p95:.2} ns/call");
    println!("batches={BATCHES} calls_per_batch={CALLS}, warmup={CALLS}; CPU-only; input and output black-boxed");
}
