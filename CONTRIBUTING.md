# Contributing to RabbitEngine

Thanks for helping build a transparent, testable character-engine laboratory. Start with a small issue or a reproducible test. New contributions to project code must be submitted with the necessary rights under the MIT license.

1. Choose a focused issue or propose a minimal testable improvement. Discuss breaking changes to surface/pose contracts first.
2. Build from the repository root with the checked lockfile. Use `cargo fmt --all -- --check`, `cargo test --workspace --locked --release`, and `cargo clippy --workspace --locked --all-targets -- -D warnings`. Add regressions near touched code.
3. Keep body and render independent. Units are SI; preserve coordinate conventions; avoid unnecessary copies/allocations in the hot path and per-vertex IPC. Test deterministic trajectories and invalid inputs.
4. For rendering changes, attach matched neutral-asset captures, lighting/material settings and an actual adapter benchmark. Report CPU/GPU breakdown and p95/worst separately from FPS. Never conflate simulation with medical validity or headless results with interactive presentation.
5. For cloth/groom/contact changes, show both stability metrics and visible results. Document assumptions, constraints and failure modes; do not mask defects by universal smoothing or hidden quality reduction.
6. Third-party code/data require explicit source, version, license and appropriate attribution. Do not submit copyrighted model exports or derivative meshes/cards, reference photos, device-specific paths, credentials, or binary releases. Use synthetic data or included CC0 assets. Do not upload personal screenshots.
7. Keep PRs small, add tests and note unverified platforms. No new dependencies without a clear rationale, licenses and lockfile changes. No destructive history rewrites.

Submit only work you have rights to contribute under MIT. Third-party materials retain their own licenses; if provenance is uncertain, discuss it before opening a PR.
