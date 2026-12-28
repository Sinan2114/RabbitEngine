# Pose-driven corrective channels (body-only)

## Background and scope

- J. P. Lewis, M. Cordner, N. Fong, *Pose Space Deformation: A Unified
  Approach to Shape Interpolation and Skeleton-Driven Deformation*,
  SIGGRAPH 2000, pp. 165–172. [Author paper](https://scribblethink.org/Work/PSD/PSD.pdf),
  [DOI](https://doi.org/10.1145/344779.344862).
  The method maps pose parameters to local corrective displacements from
  authored example shapes. Here we implement a small one-dimensional pose
  driver, not the paper's general scattered-data interpolation system.
- L. Kavan, S. Collins, J. Žára, C. O'Sullivan, *Skinning with Dual
  Quaternions*, I3D 2007, pp. 39–46.
  [CTU publication](https://dcgi.fel.cvut.cz/publications/2007/kavan-i3d-sdq/),
  Dual-quaternion skinning is a GPU-friendly technique for blending rigid
  transformations and reducing certain linear skinning artifacts. It does
  not supply anatomical fold geometry by itself. This patch does not change
  the project's base skinning method or copy third-party implementation.

These are general computer-graphics techniques, not clinical or patient
biomechanics. No HumanPro code, textures, models, or proprietary data were
used. The new API is stateless and additive; body forces, limits, clocks,
contact, topology, existing skinning, and physical trajectories are unchanged.

## API

```rust
use rabbit_body::{joint_bend_correctives, measure_edge_strain};
// `rest` and `current` are the same rig's canonical 21-joint positions in m.
let drivers = joint_bend_correctives(&rest, &current)?;
let measured_edge = measure_edge_strain(rest_length_m, current_length_m)?;
```

The drivers are always ordered `LeftElbow, RightElbow, LeftKnee, RightKnee`;
`BEND_CORRECTIVE_JOINTS` declares this order. A hinge uses directed vectors
from proximal joint to hinge and hinge to distal joint. After normalization,
`atan2(|a × b|, clamp(a · b, -1, 1))` yields unsigned bend from 0 (straight)
to π (folded). It is invariant to a proper global rigid transformation and
to reflections. It does **not** resolve axial twist, signed hyperextension,
or the direction of local skin displacement.

`JointBendCorrective` exposes the absolute rest and current angle, positive
added flexion `max(current-rest,0)` and `weight`. A neutral or extended pose
relative to rest is an exact no-op, and differences <= 1e-6 rad are ignored
by the weight channel to tolerate f32 roundoff. Added flexion maps through
`smoothstep(x)=x*x*(3-2*x)` to [0,1], with x normalized from that tolerance
to π/2 (90°) and clamped. A 45° added bend is about 0.5; 90° and above 1.
The 90° interval is an engineering driver convention, not a medical limit.

For use by a mesh binding, retain the matching rest pose and author a
local-space delta shape and optional region mask for each relevant joint.
Apply the weighted delta in its documented local/deformed coordinate frame;
never add it to unrelated vertices or the solver state. Disable at neutral,
validate mirrored bindings explicitly, and clamp any bound delta amplitude.
A scalar bend channel cannot know the location, depth, or direction of
creases. A model without authored deltas needs an explicitly labeled
procedural approximation or no correction, not fake anatomical certainty.

`EdgeStrain` measures *actual* length change on the same topological edge
before and after deformation; adapters provide both SI lengths. The raw
`stretch_ratio = current/rest` and `engineering_strain = ratio-1` are
unclipped. `compression = clamp(-strain,0,1)` and
`elongation = clamp(strain,0,1)` are bounded visual channels, and are not
physical pressure, stress, wrinkle amplitude, volumetric strain, or an
inference from hinge angle. An unchanged length gives zero; exact current
collapse gives compression 1. Different meshes/LOD mappings are not
comparable edges. Small edges and f32 large-world translation can amplify
numerical measurement noise; use the local/world frame with adequate precision.

Input validation catches nonfinite positions and lengths, coordinates beyond
1e6 m, hinge segments outside 1e-5..=10 m, rest edges outside 1e-8..=10 m,
and current edge lengths outside 0..=10 m. These are explicit numerical
bounds, not a guarantee of valid anatomy or of correct input units. On error,
keep unchanged geometry and report the invalid binding; do not silently
substitute fake deformation. No GPU or mesh dependencies and no heap
allocations for the fixed four-driver calculation.

## Verification

```powershell
$env:CARGO_TARGET_DIR='target-skin-body'
cargo fmt -p rabbit-body -- --check
cargo test --release --locked --offline -p rabbit-body --test skin_correctives -- --nocapture
cargo test --release --locked --offline -p rabbit-body
cargo clippy --release --locked --offline -p rabbit-body --all-targets -- -D warnings
cargo run --release --locked --offline -p rabbit-body --example skin_correctives_bench
```

The five focused tests cover 0/45/90° and saturation, nonzero rest offsets,
left/right mirrored hinges and per-limb independence, a deterministic 181-angle
sweep with nine rigid transforms plus reflections at each angle, 50 transformed
rest cases with no activation, geometry-derived edge metrics, invalid input,
and matching `BodyDynamics` states for 30/120 Hz grouping during walk, jump,
and stand. At identical ticks the driver output and existing body tissue
positions are exactly equal. These tests contain no private character asset.

Release CPU microbenchmark on the local Windows PC, 100 batches of 2000
calls, 2000 warmup calls, black-boxed inputs/output, p50/p95 of batch
nanoseconds per call:

| Diagnostic | p50 ns/call | p95 ns/call |
|---|---:|---:|
| Four validated joint drivers | 760.35 | 880.95 |
| Validated edge strain from supplied lengths | 9.35 | 10.65 |

The second benchmark excludes fetching mesh vertices and edge lengths; both
exclude scene update, GPU, and renderer. These are not integrated FPS or
render-quality measurements. No asset-specific delta shape, shader response,
cloth/contact, or visual result is validated by this body-only patch.
