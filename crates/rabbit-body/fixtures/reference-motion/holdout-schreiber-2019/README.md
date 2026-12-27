# Independent gait holdout: Schreiber & Moissenet (2019)

**Freeze any gait calibration and evaluation conventions before inspecting/evaluating this fixture.** WBDS/Fukuchi is the development reference; do not fit to this separate cohort and then report the result as independent validation.

## Provenance and license

- Original cohort: Schreiber, C., & Moissenet, F. (2019), *A multimodal dataset of human gait at different walking speeds established on injury-free adult participants*, Scientific Data 6:111. [Paper](https://doi.org/10.1038/s41597-019-0124-4), [original dataset DOI](https://doi.org/10.6084/m9.figshare.7734767). 50 healthy adult participants, overground walking, comfortable/self-selected condition; right leg.
- Aggregate release: Zhou, J., Zhong, S., Zheng, B., Gao, W., Wang, S., Yuan, Y., Cacchione, P., Johnson, M. J., Zhou, X., & Su, H. (2026), *GaitAtlas: Harmonized Dataset-Level Mean Curves of Human Gait Kinematics, Kinetics, and EMG from 120 Public Datasets*, version 1.0.0, [DOI](https://doi.org/10.5281/zenodo.24016895), [repository](https://github.com/biomechatronics001/gait-atlas), [release metadata](https://zenodo.org/api/records/24016895). Zenodo metadata explicitly declares CC BY 4.0, release NOTICE declares curves are CC BY 4.0 and dataset manifest lists selected Schreiber source CC BY 4.0 with curves released. [License](https://creativecommons.org/licenses/by/4.0/). [NEMAR source attribution/terms](https://nemar.org/dataset/nm001736) also records original dataset v8 CC-BY-4.0. Credit both original and aggregation authors; no original participant records imported.
- Archive `GaitAtlas_release_v1.0.0.zip` downloaded to memory only from [exact file](https://zenodo.org/api/records/24016895/files/GaitAtlas_release_v1.0.0.zip/content), 912,556 bytes, MD5 e6251be939e59818612e00df0da3d0d5 verified against Zenodo. The release contains dataset-level means/SD, **no individual observations or raw data**.
- Conversion: `prepare.ps1` filters `gaitatlas_curves.csv` exactly `key=Schreiber, movement=Level Walking` (not the cross-dataset reference or other speed/condition), splits three angle channels and vertical force; pivot wide 0..100 to long format, renames channels to RabbitEngine terms. No fitting, smoothing, unit conversion or recalibration. Original decimal strings unchanged. `n_participants=50`; validates phase row count, mean/SD availability, finite numbers and nonnegative SD. Execute with PowerShell 7 if refreshing, output defaults to script directory. Only the derived CSVs are stored here.

## Files and schema

| File | Rows | SHA256 |
|---|---:|---|
| schreiber_angles_101.csv | 303 | 5533533a8013ae7f0df2f1a8b3cb0f2aef527daa52870bf09e28cbed7d9fa648 |
| schreiber_vertical_grf_101.csv | 101 | f1dc6fd305812a64bb6a1c37770d1770e06805deb3e72a1b57f3f3eca2d0aa5e |

Both `variable,percent,point,mean,sd`, phase 0..100 inclusive (0% ipsilateral heel strike; gait event from original dataset), point=percent+1. Angles: hip_flexion positive flexion, knee_flexion positive flexion, ankle_dorsiflexion positive dorsiflexion, degrees. Force: vertical_grf positive upward, multiples of body weight (BW), mean/SD in same units. GaitAtlas defines sign conventions and 101-sample harmonization; force may be represented over the cycle with swing zero where source only measures stance. Do not infer measured physical time, speed in m/s (condition is comfortable), muscle forces, lateral GRF, absolute forces in newtons or subject-specific motion. Aggregate GRF normalized by BW permits a dimensionless comparator only.

## Use

Run fixed calibrated gait on this holdout once, with same phase alignment, joint mapping and metrics as development set; separately report RMSE degrees, peak error and phase timing. For GRF, compare modeled total vertical ground force on the **right** foot divided by the modeled body's gravitational weight to the cohort curve, report waveform RMSE in BW and contact timing. Without physical-time duration, do not claim a measured impulse (N·s) comparison. Holdout tests the kinematic/GRF envelope, not clinical validity or regional tissue parameters. Aggregate only; neither training nor whole-person trace reconstruction is intended.

