# Contributing to RabbitEngine

Thanks for helping build a transparent, testable character-engine laboratory. Contributions across the entire engine are welcome: no assigned task, existing issue, or roadmap entry is required. New contributions to project code must be submitted with the necessary rights under the MIT license.

## Find your own way to help

- **First-time contributors:** reproduce a bug, add a regression, improve an error message, write a clearer guide, or try a small fix. Include what you tested; ask questions when needed.
- **Experienced contributors:** improve any subsystem, investigate a different algorithm, propose a new capability or redesign an inefficient boundary. Changes can be ambitious when the engineering rationale and evidence are clear.
- **Researchers and artists:** help establish reproducible numerical or visual comparisons on public fixtures, report unexpected behavior, or propose a more accurate method with sources and limitations.

An open issue is an invitation, not an assignment or exclusive claim. Focused pull requests are welcome directly. For broad changes, breakage or a substantial dependency, discuss the problem, alternatives, compatibility and validation first so we can avoid wasted work.

## Practical review criteria

1. Pick any problem worth solving. State the expected improvement and how to verify it. Discuss breaking changes to surface/pose contracts first.
2. Build from the repository root with the checked lockfile. Use `cargo fmt --all -- --check`, `cargo test --workspace --locked --release`, and `cargo clippy --workspace --locked --all-targets -- -D warnings`. Add regressions near touched code.
3. Keep body and render independent. Units are SI; preserve coordinate conventions; avoid unnecessary copies/allocations in the hot path and per-vertex IPC. Test deterministic trajectories and invalid inputs.
4. For rendering changes, attach matched public-asset captures and lighting/material settings. Measure performance-sensitive changes on a documented adapter; report CPU/GPU breakdown and p95/worst where available, separately from FPS. Never conflate simulation with medical validity or headless results with interactive presentation.
5. For cloth/groom/contact changes, show both stability metrics and visible results. Document assumptions, constraints and failure modes; do not mask defects by universal smoothing or hidden quality reduction.
6. Third-party code/data require explicit source, version, license and appropriate attribution. Do not submit copyrighted model exports or derivative meshes/cards, reference photos, device-specific paths, credentials, or binary releases. Use synthetic data or included CC0 assets. Do not upload personal screenshots.
7. Prefer reviewable PRs, add tests and note unverified platforms. Large improvements may land in agreed stages. New dependencies need a clear rationale, licenses and lockfile changes. No destructive history rewrites.

Submit only work you have rights to contribute under MIT. Third-party materials retain their own licenses; if provenance is uncertain, discuss it before opening a PR.
