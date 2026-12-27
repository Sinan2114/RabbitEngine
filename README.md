# RabbitEngine

**A Rust and wgpu research engine for real-time characters, soft-body mechanics, cloth and physically based rendering.**

RabbitEngine is an early, working prototype built around a simple idea: rendering and simulation should be connected by explicit, testable contracts rather than hidden behind a large monolithic game engine.

![PBR material validation in RabbitEngine](docs/media/material-pipeline.png)

*Actual neutral and rim-lit synthetic material fixtures, with roughness and world-normal readbacks. No generated marketing imagery.*

![Neutral CC0 character motion rendered by RabbitEngine](docs/media/character-motion.gif)

*Actual headless GPU frames of the public neutral character, assembled as a short motion preview.* [Short silent MP4 showcase](docs/media/showcase.mp4).

## I could use your help

I am developing RabbitEngine as a solo developer. Building a renderer, a character simulation system, physics tools and an editor alone is difficult. I would love to work with people interested in Rust, computer graphics, numerical simulation, GPU programming, tooling, or simply testing and improving the project.

**Every part of RabbitEngine is open to improvement.** You are welcome to work on any crate, shader, solver, import pipeline, editor feature, benchmark, test, or piece of documentation, even if it is not on the roadmap. There is no need to wait for an assigned issue or ask permission to make a focused fix.

Whether you are writing your first Rust contribution or have years of graphics and physics experience, there is room here for you. Small fixes, new methods, better algorithms, performance work, honest comparisons and ambitious architectural proposals are all welcome. If you can show that a change makes the engine better, I want to hear about it.

- [Browse open issues](https://github.com/fasster1912/RabbitEngine/issues) for opportunities, or start with any problem you discover.
- [Propose an improvement](https://github.com/fasster1912/RabbitEngine/issues/new/choose). For a larger redesign, discuss trade-offs and a validation plan before investing heavily.
- [Open a pull request](https://github.com/fasster1912/RabbitEngine/pulls) with a reproducible fix, test, visual comparison or measurable improvement.

## What is already working

| Area | Current capabilities |
| --- | --- |
| **Rendering** | wgpu renderer, indexed surface deformation, a calibrated linear HDR studio, GGX reflection/diffuse integration, shadow filtering and material diagnostics. |
| **Body mechanics** | Fixed-step reduced-order body dynamics, explicit SI units, pose sources, tissue/contact experiments and aggregate gait comparisons. |
| **Cloth** | Asset-independent XPBD core with shell strain/shear, signed hinge bending, seams, moving contact and graded attachment constraints. |
| **Hair and optics** | Guide-based fibre/groom algorithms and eye/skin material experiments; the fitted local-character integrations are not distributed. |
| **Editor and tools** | Native egui editor, orbit camera, parameter controls, simulation diagnostics, headless captures, CLI and local stdio JSON-RPC/MCP. |

The included neutral CC0 character is a public test fixture, not a reconstruction of a real person. The goal is to make the techniques inspectable and measurable, rather than claim immediate film-quality results.

### Rendering and simulation gallery

![Public CC0 character studio portrait and render diagnostics](docs/media/studio-portrait.png)

*Close LOD of the neutral public character, with calibrated HDR lighting, material and visibility diagnostics. This is an engineering fixture, not a photorealistic character asset.*

![Public CC0 character simulation diagnostics](docs/media/simulation-diagnostics.png)

*The same in-place gait pose in different camera and diagnostic channels, including measured mesh transfer and key-shadow visibility.*

![Synthetic elbow solver experiment](docs/media/solver-demo.gif)

*Actual synthetic mechanics comparison: independently solved static elbow poses, 0 kg versus 3 kg, shown as a forward/reverse angle sweep. This is not a transient recording or a medical simulation.*

### Project status

**Pre-alpha / experimental.** RabbitEngine is not yet a production game engine, medical simulator, or complete character-creation suite. The goal is real-time, physically meaningful character graphics, but numerical models, contact handling, fibre coverage, asset import and rendering quality still need significant improvement.

The repository deliberately excludes licensed private character exports and fitted local-model packets. The public demo opens with a neutral CC0 technical-suit character and includes synthetic mechanical fixtures. Certain model-specific garment, groom, probe and Portrait integrations exist in source but are not fully connected to the public asset; implementing an asset-neutral adapter is a useful contribution.

## Architecture

The engine is divided into small Rust crates. Physics and graphics stay independent; shared frame/topology contracts keep the integration explicit.

```mermaid
flowchart TD
    Editor["rabbit-editor · native UI"] --> Lab["rabbit-lab · integration"]
    CLI["CLI / headless / local MCP"] --> Lab
    Lab --> Body["rabbit-body · mechanics"]
    Lab --> Cloth["rabbit-cloth · XPBD"]
    Lab --> Render["rabbit-render · wgpu"]
    Body --> Contracts["rabbit-contracts · surface & frame"]
    Render --> Contracts
    Lab --> Contracts
```

| Crate | Responsibility |
| --- | --- |
| `rabbit-contracts` | Validated topology and dynamic surface-frame contracts. |
| `rabbit-body` | Reduced-order muscles/tissues, body motion, gait comparisons and contact mechanics. |
| `rabbit-cloth` | Independent particle/constraint-based fabric solver and test fixtures. |
| `rabbit-render` | GPU material, light, shadow, skin and presentation pipelines. |
| `rabbit-lab` | Headless capture, CLI/MCP, benchmarks and service integration. |
| `rabbit-editor` | Interactive inspector, tools and parameter controls. |

The hot path stays in-process. Model-space coordinates use metres, right-handed axes, +Y up, and CCW exterior triangles. Read [rendering](docs/rendering.md) and [cloth](docs/cloth.md) for technical scope and limitations.

## Get started

### Requirements

- Windows x64 (the current verified target).
- A stable Rust/MSVC development toolchain. The tested Rust and Cargo version is **1.97.1**.
- A compatible GPU/driver for interactive or headless GPU modes; numerical and shader-validation tests do not require a proprietary asset.

From the checkout root:

```powershell
cargo build --locked --release -p rabbit-editor -p rabbit-lab
.\target\release\rabbit-editor.exe --asset cc0 --retarget
.\target\release\rabbit-lab.exe --help
```

![RabbitEngine native editor with the neutral CC0 test character](docs/media/engine-ui.png)

*Native RabbitEngine editor with its public neutral character and synchronized Lit/world-normal diagnostic comparison. No private character is bundled.*

See [capture provenance](docs/media/PROVENANCE.md).

### Run experiments

```powershell
# CPU-only elbow mechanics, 90-degree pose and a 1 kg load
cargo run --locked --release -p rabbit-body -- hold 90 1 close

# A neutral full-body GPU capture
cargo run --locked --release -p rabbit-lab -- full-capture --width 1280 --height 720 --detail far --motion stand --out artifacts/full.png

# Compare loaded/unloaded elbow poses using the same view
cargo run --locked --release -p rabbit-lab -- compare --angle-deg 90 --load-kg 1 --out artifacts/arm

# Headless benchmark
cargo run --locked --release -p rabbit-lab -- bench --width 1280 --height 720 --frames 60 --detail close
```

The optional local stdio MCP server runs through the compiled `rabbit-lab mcp` command. It exchanges JSON-RPC messages over standard streams and does not require a network service.

### Verify your build

```powershell
cargo fmt --all -- --check
cargo test --workspace --locked --release
cargo clippy --workspace --locked --all-targets --release -- -D warnings
python scripts/verify-studio-calibration.py
```

The source candidate passed **149 tests**, with no failures and three intentionally ignored tests requiring separately supplied local assets. A real neutral CC0 editor boot and Vulkan headless capture passed on an RTX 3060. These are functional checks, not a claim about sustained interactive frame rate. The included studio calibration maps the 18% matte reference card to scene-linear 0.18.

If you report performance, please include hardware/driver, resolution, LOD, active solver and renderer settings, measured duration and p95/worst frame time. Distinguish headless synchronization from native window presentation.

## Open opportunities across the engine

| Area | High-value contributions |
| --- | --- |
| **Public character pipeline** | Asset-neutral mesh/rig importer, robust public garment and fibre fixtures, editor support for generic assets. |
| **Physics** | Cloth collision and self-contact, better strain constraints, calibrated material parameters, reproducible stress tests. |
| **Rendering** | Light transport and visibility, physically motivated material refinements, anti-aliasing, scalable fibre coverage. |
| **Performance** | GPU/CPU profiling, data-oriented transfer, deterministic solver scheduling and honest benchmark results. |
| **Tools** | Better error states, debug overlays, camera/viewport workflows, clean CI and portable builds. |

These areas are examples, not boundaries. Improvements outside the list are equally welcome when they provide a clear benefit. See the [roadmap](ROADMAP.md), [contribution guide](CONTRIBUTING.md) and [community conduct](CODE_OF_CONDUCT.md) guidelines. Please use redistributable public or synthetic test assets in issues and pull requests, with provenance for any new third-party materials.

## License

RabbitEngine's original source code and project documentation are licensed under the [MIT License](LICENSE).

The included MakeHuman CC0 neutral graphics data, CC BY 4.0 aggregate gait datasets and third-party dependency material retain their respective licenses and attributions. See [Third-party notices](THIRD_PARTY_NOTICES.md) and the included provenance/fixture documentation. This repository does not grant redistribution rights for any private or proprietary character asset.

---

If you are interested in working on RabbitEngine, I would be happy to hear from you. Open an issue, share a test or discuss an improvement. Let's build something we can actually understand, test and improve together.
