# Roadmap (proposals, not promises)

This roadmap collects useful directions, not an approved-task backlog. Anyone can propose or implement an improvement anywhere in RabbitEngine. The [open issues](https://github.com/fasster1912/RabbitEngine/issues) are discussion spaces and opportunities; they are neither exclusive assignments nor prerequisites for a pull request.

## Release gates
- Verify clean asset-independent editor startup on Windows and public CI on each PR.
- Retain MIT source licensing and separate source/data notices; review dependency advisories and enable private reporting.
- Record baseline benchmark matrix, deterministic captures and hardware assumptions using only public assets.

## Optional starting points for first-time contributors
| Area | Suggested issue and acceptance test |
|---|---|
| rabbit-contracts | Extend validation cases for malformed topology and non-finite frames; deterministic test in lib.rs |
| rabbit-body | Add regression for fixed-step contact energy/invariance and expose clearly documented units; CPU tests |
| rabbit-cloth | Add analytical stretch/bend contact fixture and error-budget reporting; no licensed model needed |
| rabbit-render | Add shader validation for material channels and numerical checks for dielectric IBL; matched synthetic fixture |
| rabbit-lab | Document and test public `--help` and invalid CLI flags; stdout protocol stays valid |
| rabbit-editor | Improve UI affordance and discoverability of debug modes, keyboard navigation; neutral scene smoke |

## Larger milestones and research opportunities
- Asset-neutral importer/rig contract, no character-specific hash pins in public runtime; robust error messages. Expose the face-framing Portrait toggle on neutral assets with camera-state round-trip validation. Connect band/probe and garment/groom experiments to a neutral public fixture.
- Cloth constraints/collisions with real measured strain, stable interaction, sparse/parallel transfer; optional GPU work backed by measurements.
- Hair LOD and coverage, stable roots and collisions, physically meaningful anisotropic scattering.
- Physically based studio light and calibrated exposure, believable skin/eye material and measured performance; optional offline reference path to compare without claiming full path-tracing parity.
- Frame-time profiler, realistic workloads and GPU/CPU quality/performance trade-offs on documented hardware.
- Investigate scientific validation independently from subjective visual realism.

## How to suggest a new direction

Describe the current problem, proposed improvement, alternatives, and what evidence would demonstrate a benefit. For ambitious architectural changes, open a proposal so contributors can discuss compatibility, cost and validation before implementation. A direction not listed here is equally welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).
