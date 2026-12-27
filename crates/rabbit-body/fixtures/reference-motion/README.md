# Measured gait reference (aggregate)

**File:** `adult_reference_bands_101.csv`, 35,510 bytes. 909 rows (nine variables × 101 normalized gait phases). This is an unchanged public aggregate of optical-motion-capture-derived joint-angle means and standard deviations, not synthetic motion, individual traces, recordings, force measurements or simulation outputs.

- Publisher: Yusuke Matsui, PhysioGaitNorm 0.2.2, adult_reference dataset version 2.0.0 (generated 2026-08-23), [repository](https://github.com/x-biosignal/PhysioGaitNorm).
- Pinned source commit: d0515106eb093134aa9afce99a087d0b4b6af86a. [Exact CSV](https://raw.githubusercontent.com/x-biosignal/PhysioGaitNorm/d0515106eb093134aa9afce99a087d0b4b6af86a/inst/extdata/adult_reference_bands_101.csv), [manifest](https://raw.githubusercontent.com/x-biosignal/PhysioGaitNorm/d0515106eb093134aa9afce99a087d0b4b6af86a/inst/extdata/MANIFEST.csv), [upstream checksums](https://raw.githubusercontent.com/x-biosignal/PhysioGaitNorm/d0515106eb093134aa9afce99a087d0b4b6af86a/inst/extdata/CHECKSUMS.csv).
- License: [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), confirmed in exact pinned dataset manifest; code's MIT license is separate. Attribution: Matsui, Y. PhysioGaitNorm, adult_reference v2.0.0, derived from Fukuchi CA, Fukuchi RK, Duarte M (2018), *A public dataset of overground and treadmill walking kinematics and kinetics in healthy individuals*, PeerJ 6:e4640, https://doi.org/10.7717/peerj.4640, data https://doi.org/10.6084/m9.figshare.5722711. Manifest also cites Schwartz & Rozumalski (2008), Gait & Posture 28:351–357.
- Published MD5: 4b3da6da3d68455da40e711296ba156a (verified byte-for-byte).
- SHA256: cf23a09af08e4377f8ee1cb07aeeb8839451eb240fff962dd1ca2e24faaf8c68
- Retrieval: download the pinned CSV URL above; verify MD5 and SHA256. On Windows PowerShell, `Invoke-WebRequest -Uri <exact CSV URL> -OutFile adult_reference_bands_101.csv`; no conversion required. Do not fetch the separate per-subject feature data; it is unnecessary.

## Schema and conventions

`variable,percent,point,mean,sd`.

`percent`: 0 through 100 inclusive; `point` = percent + 1 (1-based). `mean` and `sd` in degrees. 24 young healthy adults, right leg, self-selected comfortable overground walking, aggregate time-normalized gait cycle. Dataset manifest defines sagittal angles via the Z-axis convention; frontal/transverse axes mapped by published normative waveform shape; foot_progression = FootAngleY (transverse). Variables: pelvic_tilt, pelvic_obliquity, pelvic_rotation, hip_flexion, hip_adduction, hip_rotation, knee_flexion, ankle_dorsiflexion, foot_progression.

**No physical time in seconds, GRF, forces, torques, contact events or individual trajectories.** Phase cannot be converted to seconds without an independently specified gait-cycle duration. Do not label engine forces as measured because this reference lacks kinetic channels. Coordinate sign/mapping must be checked before computing residuals; compare like anatomical angles rather than assuming Euler axes are interchangeable. An illustrative single cycle generated from means is not any measured person's motion.

Sanity checks computed from actual downloaded values (degrees; phase of min/max in percent):
- hip_flexion: min -7.74633 at 54%, max 31.91948 at 89%.
- knee_flexion: min -1.40772 at 98%, max 62.22485 at 73%.
- ankle_dorsiflexion: min -13.01886 at 65%, max 13.21814 at 45%.

## Validation proposal

1. Read 101 phase samples for each sagittal angle; assert unique ordered phases, finite means, nonnegative SD and a complete 0–100 grid.
2. Run the existing procedural gait, align heel strike/cycle phase and explicitly map engine joint axes and signs to named anatomical flexion/dorsiflexion.
3. Compute per-joint RMSE in degrees and peak phase/amplitude error; report the fraction within published mean ± SD descriptively, not as clinical pass/fail.
4. Keep a separate measured-GRF source for kinetics validation. This fixture establishes an independent measured kinematic comparator, not biological validity of soft tissue or whole-body dynamics.

Fetched only aggregate CSV and checksum/license metadata; no participant-level records or imagery.

