# S3a: fixed-step projection diagnostics

This is instrumentation, not a new tissue solver. It does not change the
material, applied force, displacement limit, attachment configuration,
contact tolerance, fixed step, or the pre-existing network energy correction.
No inference about real anatomy is made from the reduced-order displacement.

## API and semantics

`TissueSolver::projection_metrics()`, `BodyDynamics::projection_metrics()` and
`BodyRig::projection_metrics()` return a fixed-size `ProjectionMetrics` value.
It describes the most recent **successful** `advance` call, including all
completed 240-Hz substeps (`steps`). The standard 120-Hz advance includes two
substeps. Invalid advances leave the previous result intact; a valid advance
without a completed substep returns zero counts and maxima. Initialization
pre-roll and configuration-only projections are excluded. There are no
allocations for these counters.

In each zone in canonical `TISSUE_ZONES` order, `radial` counts positive
radial corrections and their per-substep maximum. `attachment` counts the
**additional** correction beyond the radial correction, if the attachment
bound is stricter. For pre-projection norm `n`, radius-only scale `r` and
existing final scale `s = min(r, attachment_scale)`, the two amounts are
`n*(1-r)` and `n*(r-s)`, respectively; the actual one-shot correction is
`n*(1-s)`. A single substep can count for both. `max_total_correction_m`
records the actual combined maximum; it is not the sum of two episode maxima.
`max_removed_outward_speed_m_s` records the material-local speed removed by
the existing combined projection. Distances are in meters, speed in m/s.
`energy_scale` separately records network-wide dissipative scaling events and
the maximum position correction among the modes on those events. It must not
be added to a particular zone's radial or attachment count. These metrics do
not measure pressure, contact force or clinical response.

For an episode, sum successive advance counts and take maxima independently.
Do not sum maxima or assume a final-frame sample describes the first substep.
The existing `BodyMetrics` structure and external CLI/MCP report are unchanged;
editor/CSV integration is a separate task.

## Verified numerical evidence (reference-adult-v1)

Before the change the existing editor headless pulse check (pre-instrumentation
release) gave baseline 20.000000 mm, Cloth support 17.806601 mm,
settling time 0.433333/0.333333 s and `all_checks_pass=true`. An isolated
body test before instrumentation reproduced the strong and weak peaks below.
After instrumentation, the identical `BodyDynamics` protocol (stand, 0.5 s
pre-roll, 0.25 s +X acceleration, 2.5 s settle; 390 advances at 120 Hz, 780
fixed substeps) measured:

| Acceleration | Equipment | peak (mm) | radial count | max radial (mm) | max removed speed (m/s) | attachment count |
|---|---|---:|---:|---:|---:|---:|
| 0.5 m/s² | Baseline | 1.171824371 | 0 | 0 | 0 | 0 |
| 12 m/s² | Baseline | 20.000000000 | 40 | 0.505980 | 0.238185 | 0 |
| 12 m/s² | Cloth support | 17.806601481 | 1 | 0.125899 | 0.058107 | 0 |

The 20-mm peak therefore really is clipped by the modeled radial limit, rather
than an unverified integrator defect. Even the supported pulse clips once;
its dynamic bound is smaller. It is not a measurement of a human tissue limit.

The direct `TissueSolver` reference impulse test used +X impulses of 0.045 and
3.375 N·s (0.1 and 7.5 m/s velocity change for the 0.45 kg effective mode),
identity authored rest kinematics and 1 s of fixed dynamics. Optional coupled
branch uses `reference_couplings()`. Tight attachment cases are deliberately
synthetic *test fixtures* (0.01 m length, .05 strain bounds, zero added
stiffness) and not a new authored profile.

| Case | 120 Hz sampled peak (mm) | 240 Hz peak (mm) | radial count / max (mm) | attachment count / max (mm) |
|---|---:|---:|---:|---:|
| weak, independent | 2.462244 | 2.465274 | 0 / 0 | 0 / 0 |
| strong, independent | 19.836724 | 20.000000 | 1 / 8.721086 | 0 / 0 |
| weak, coupled | 1.641721 | 1.641721 | 0 / 0 | 0 / 0 |
| strong, coupled | 19.735766 | 20.000000 | 1 / 7.167254 | 0 / 0 |
| strong, independent, tight | 0.495918 | 0.500000 | 1 / 8.721086 | 1 / 19.500000 |
| strong, coupled, tight | 0.500000 | 0.500000 | 1 / 7.166933 | 10 / 19.500000 |

The strong bare radial event is only present in the first substep and invisible
in a final-substep-only sample. The tight coupled case also exercises three
common energy-scale corrections. Every two-step diagnostic window equals the
aggregated diagnostics of two individual steps; displacement, velocity and
kinetic energy are identical under those groupings. Zero-tick and invalid input
behavior are also tested. All previous body tests pass without altered
thresholds. No GUI, imported character, or end-to-end rendering timing claim is
made by this body-only patch.

## Commands

From the repository root, in PowerShell:

```powershell
cargo fmt -p rabbit-body -- --check
cargo test --release --locked --offline -p rabbit-body --test projection_diagnostics -- --nocapture
cargo test --release --locked --offline -p rabbit-body
cargo clippy --release --locked --offline -p rabbit-body --all-targets -- -D warnings
```

The historical baseline was obtained before changing the body crate. The equivalent public numerical scenario can be run with:

```powershell
cargo run --release --locked --offline -p rabbit-editor -- --physics-check --physics-profile reference --physics-preset pulse
```
