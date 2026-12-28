# Barbell squat: procedural canonical pose, two-bone IK

This motion is a **kinematic visual-loading experiment**, not inverse dynamics,
a real strength estimate, a medical motion prescription, or a clinical contact
model. It uses each selected anatomy profile's canonical rest landmarks and
segment lengths, with no imported private asset or proprietary code. The
renderer/retarget adapter owns the actual character bones (including the
Humanoit/Mixamo fingers), mesh collision checks and the visible bar geometry.

## Public body API

- `BodyMotion::BarbellSquat` (CLI `squat`, alias `barbell-squat`).
- `BodyDynamics::prepare_barbell_squat()` and `BodyRig::prepare_barbell_squat()`
  validate every sample of the 240 Hz cycle, set the exact ready pose with a bar,
  reset pose/COM differentiators and reset **only** the motion phase, not global
  time, step count or tissue state. The latter refreshes the surface. Calling
  once when selecting the mode permits a t=0 capture. `advance` calls it on
  entry automatically. Do not call repeatedly during playback.
- `sample_barbell_squat(&AnatomyProfile, elapsed_s)` returns the deterministic
  f64 pose independently of simulation and rendering. Invalid/unreachable
  inputs return `SquatIkError` rather than silently stretching or clipping.
- `solve_two_bone_ik(root_m,target_m,pole_m,l1_m,l2_m)` is a strict, reusable
  analytic solver with endpoint and segment residual in meters.
- `body_metrics().barbell_squat` is `Some(BarbellSquatMetrics)` in the ready
  pose and every squat step, and `None` in other motions. The metrics include
  phase/depth, bar center/axis/mass, left/right grip, wrist and ankle targets,
  virtual grip offsets and IK residuals. Use `[0,1]` for left/right order.

A canonical imported hand endpoint may correspond to the distal Middle3
finger joint, not the palm. The body driver therefore solves the **wrist**
against the virtual grip center on the bar with offset
`min(0.5 * hand_length + BARBELL_RADIUS_M, hand_length)` along the canonical
hand direction. `BARBELL_RADIUS_M=0.014`, shaft axis is world X, and the
canonical wrist-to-hand segment remains its original length. `hand_ik_residual_m`
measures the maximum analytic chain-length and virtual grip error; it does not
assert that actual palm/finger geometry touches the shaft. The adapter can
curl the real finger rig and independently measure rendered contact.

## Motion and IK assumptions

The 4.0 s cycle is evaluated at `step % 960 / 960`. Phase [0,1) bands:

| Phase | Meaning | Depth fraction |
|---|---|---|
| 0.00–0.10 | Ready hold | 0 |
| 0.10–0.40 | Down | 0→1 |
| 0.40–0.55 | Bottom hold | 1 |
| 0.55–0.85 | Up | 1→0 |
| 0.85–1.00 | Ready hold | 0 |

Quintic ease (`6x^5−15x^4+10x^3`) yields zero first/second derivatives at
joins. Arm/hand and leg segment lengths are invariant. Ankles and toes are
held **exactly** at the profile rest anchors, with fixed foot pitch. This is
not a guarantee against garment, sole or imported mesh penetration. Knee pole
points are forward/outward. Both elbow pole points are outward/down/back, hand
direction points up/inward/forward relative to the leaning torso. The ready
height is chosen inside the leg reach limit with a small bend margin; depth
is 0.28 m times profile height scale and torso lean is 0.10→0.68 rad.
Spine and shoulder positions are transformed rigidly relative to the pelvis.
The shaft center is behind/below shoulder midpoint by profile-scaled authored
offsets; the pelvis shifts backward such that the bar follows a vertical path
above the mean of the ankle/toe anchors (horizontal X/Z). This is a geometric
support target, not a balance controller or proof that the whole body center
of mass stays within the actual foot contact polygon.

For each IK chain, with distance `d` from root to target, use the law of cosines
`a=(l1²-l2²+d²)/(2d)`, `h=sqrt(max(0,l1²-a²))`; project the pole into the
plane normal to target direction and put the middle joint at `root + a*axis +
h*pole_direction`. Unreachable targets and nonfinite/degenerate inputs fail
explicitly. The endpoint is not clamped, and both links stay their supplied
length. This is analytical IK, not a full-body optimization or a numerical
physics solver.

Nominal mass is 20 kg (`BARBELL_MASS_KG`). Only the existing kinematic segment
centroid/estimated vertical support path includes that mass at the bar center:
`mass*(g + a_COM_y)` under the existing bounded no-pull rule. It is not a
measured ground reaction, joint torque, clinical effort, or actual barbell
force distributed to the wrists. Arm muscle estimates remain their existing
proxy; the bar is prescribed on the upper back, not dynamically carried by
hands. `equipment_mass_kg` continues to mean existing armor, not bar mass;
bar mass is separate in squat metrics. No solver limits or tissue coefficients
were changed. Selecting/ending the ready scene is an explicit setup cut;
there is no animated bar pickup, release, off-rack, or collision-free entry
from an arbitrary prior motion. Existing pose derivatives are reset on that
cut instead of producing an artificial shock in the tissue solver.

## Verified body-level evidence

All 960 cycle steps checked in f64 on `reference-adult-v1` and
`compact-adult-v1` (no imported character mesh):

| Profile | pelvis top→bottom (m) | bar Y top→bottom (m) | max knee flex | max 16-bone length error (m) | max IK residual (m) | ankle/toe drift |
|---|---|---|---|---|---|---|
| reference | 0.880630→0.600630 | 1.320944→0.986033 | 96.709° | 3.19e-16 | 2.22e-16 | 0 m |
| compact | 0.806807→0.543473 | 1.224868→0.909028 | 97.919° | 2.78e-16 | 2.78e-16 | 0 m |

Virtual grip position error <= 2.33e-16 m, the vertical bar path Z deviation
<= 2.78e-17 m. These are canonical f64 analytic errors, NOT retargeted mesh
or rendered contact precision. `BodyDynamics` and `BodyRig` agree exactly on
matched 30/120 Hz ticks; one cycle is 960 internal steps, 4 s. The nominal
reference bar support estimate is 737.678–921.600 N over the cycle (sampling
30 Hz), not actual biomechanics. A valid SI profile with deliberately short
arms refuses the new mode before changing time/pose; invalid pole/target tests
also reject without stretching.

Tests also cover zero-time ready setup and envelope refresh, C2 phase joins,
loop closure, neutral support, grouped-time invariance, and preservation of
existing solver state on the ready cut. The neutral body CLI is available:

```powershell
$env:CARGO_TARGET_DIR='target-squat-body'
cargo fmt -p rabbit-body -- --check
cargo test --release --locked --offline -p rabbit-body --test barbell_squat -- --nocapture
cargo test --release --locked --offline -p rabbit-body
cargo clippy --release --locked --offline -p rabbit-body --all-targets -- -D warnings
cargo run --release --locked --offline -p rabbit-body -- body squat baseline 4 far
cargo run --release --locked --offline -p rabbit-body -- body squat baseline 0 far
```

The body-only CLI emits the existing CSV shape; actual prop rendering, finger
articulation on 50+ source joints and real mesh contact belong to the separate
retarget/renderer integration. No integrated GPU/frame-rate claim here.
