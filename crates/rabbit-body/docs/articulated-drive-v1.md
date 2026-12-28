# Generic articulated rig drive (v1)

The body crate now exports an arbitrary parent-first rig driver. It does not replace the canonical 21-joint BodyMotion, biomechanics, soft tissue solver, or the source rig's IK. Import adapters can describe every source joint (52 in the current local rig) without the body crate depending on GLB, names, skinning, or an exact count.

## Interface and coordinates

- `ArticulatedJoint`: parent index (only index zero has no parent), rest offset in **parent-local meters** (root offset zero), response, min/max rotation-vector components in radians, speed cap in rad/s.
- `JointResponse::Kinematic`: prescribed target (or projected hard IK); zero reported speed because no inertial response is modeled.
- `JointResponse::Spring {frequency_hz, damping_ratio}`: independently damped, mass-normalized angular coordinates; parameters are engineering settings, not measured human inertia, torque, ligaments or muscle force.
- `ArticulatedDrive::advance(dt_s, targets_rad)`: one local rotation vector per source joint. Rotation vectors are axis-times-angle, not Euler components. Target held constant over this call; caller supplies targets on its fixed physics clock. Components limited independently; limits are not anatomical swing/twist cones. Caller should maintain a continuous branch of the rotation-vector logarithm across the pi boundary.
- `settle(targets_rad)`: setup cut with bounded coordinates, cleared angular rate and step remainder.
- `commit_projected(actual_rad, dt_s)`: external hard IK reconciliation, once after an advance that ran at least one substep, using the same dt. Out-of-bound actual coordinates rejected atomically. No time step or force impulse. Unchanged coordinates preserve exact integrated velocity; externally changed spring coordinates estimate average velocity from prior call start, limit it, remove outward velocity at a bound. Kinematic rates remain zero.
- `evaluate_fk(root_m, base_local_xyzw)`: optional independently verifiable FK; input base quaternions are in the same parent-local basis as rest offsets. Compose base quaternion with rotation-vector exponential; child translation = parent position + parent orientation * rest offset. Caller-owned hard IK and skinning remain separate.

## Integrator and bounds

For each spring coordinate, with step h = 1/240 s, omega = 2*pi*frequency:

    v_next = (v + h*omega^2*(target-x)) / (1 + 2*h*zeta*omega + h*h*omega^2)
    x_next = x + h*v_next

Implicit Euler has numerical dissipation, including when configured damping is zero; it is deliberately not a frictionless rigid-body energy model. Rates are capped and component positions projected; outward rate removed at saturated bounds. Constant targets and same accumulated time yield same fixed-step trajectory independent of grouping. Moving targets require a caller-consistent sample schedule. Input dt in (0,0.25] s; 0.1–60 Hz, damping ratio 0–4, speed (0,100] rad/s for spring joints, component bounds must contain neutral zero and be within ±2*pi; 1–4096 parent-first joints, offsets ≤10m. Target values validated finite and bounded, then limited.

Metrics count kinematic and spring joints, steps in the last advance, internal per-axis limit projections, maximum per-axis speed, post-drive limit violation, target error to clamped command and target clamp amount. Target metrics describe the spring before caller IK; external projection diagnostics report affected joints and maximum Euclidean rotation-coordinate correction, not quaternion geodesic distance or physical impulse. FK output preserves the supplied offset lengths by construction. A stable numerical spring does not prove skin deformation quality, collision handling, grounded gait contact or physical torque distribution.

## Verification

Synthetic full 52-joint tree: 39 spring and 13 kinematic joints, 1 second constant targets at 120 Hz versus 30 Hz call grouping. State and rate arrays exactly equal; max link-length error 1.249e-16m, max component limit violation zero, bounded target tracking residual 7.327e-15rad. Other tests cover FK rotation and nontrivial parent hierarchy, identity projection preserves trajectory exactly, external hard correction and outward speed removal, malformed hierarchy/pose/targets atomic errors, fractional fixed-time accumulation, aggressive 60Hz springs with damping zero and adversarial commands.

    cargo test --release --locked --offline -p rabbit-body --test articulated_drive -- --nocapture

These are synthetic numerical tests, not imported-rig or rendering performance measurements. The lab adapter must separately verify actual hierarchy, skin binding, constrained endpoint residuals, scene and normal editor build.
