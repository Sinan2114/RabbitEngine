# Roadmap (proposals, not promises)

## Release gates
- Verify clean asset-independent editor startup on Windows and public CI on each PR.
- Retain MIT source licensing and separate source/data notices; review dependency advisories and enable private reporting.
- Record baseline benchmark matrix, deterministic captures and hardware assumptions using only public assets.

## Good first issues
| Area | Suggested issue and acceptance test |
|---|---|
| rabbit-contracts | Extend validation cases for malformed topology and non-finite frames; deterministic test in lib.rs |
| rabbit-body | Add regression for fixed-step contact energy/invariance and expose clearly documented units; CPU tests |
| rabbit-cloth | Add analytical stretch/bend contact fixture and error-budget reporting; no licensed model needed |
| rabbit-render | Add shader validation for material channels and numerical checks for dielectric IBL; matched synthetic fixture |
| rabbit-lab | Document and test public `--help` and invalid CLI flags; stdout protocol stays valid |
| rabbit-editor | Improve UI affordance and discoverability of debug modes, keyboard navigation; neutral scene smoke |

## Larger milestones
- Asset-neutral importer/rig contract, no character-specific hash pins in public runtime; robust error messages. Expose the face-framing Portrait toggle on neutral assets with camera-state round-trip validation. Connect band/probe and garment/groom experiments to a neutral public fixture.
- Cloth constraints/collisions with real measured strain, stable interaction, sparse/parallel transfer; optional GPU work backed by measurements.
- Hair LOD and coverage, stable roots and collisions, physically meaningful anisotropic scattering.
- Physically based studio light and calibrated exposure, believable skin/eye material and measured performance; optional offline reference path to compare without claiming full path-tracing parity.
- Frame-time profiler, realistic workloads and GPU/CPU quality/performance trade-offs on documented hardware.
- Investigate scientific validation independently from subjective visual realism.
