# ![RabbitEngine](docs/media/rabbitengine-banner.png)

**Experimental real-time character engine in Rust + wgpu.**

I'm building RabbitEngine to explore how far real-time character graphics and physics can go in a small, modular engine. The renderer and simulation run independently, so each can be studied, tested and improved on its own.

[![CI](https://github.com/fasster1912/RabbitEngine/actions/workflows/ci.yml/badge.svg)](https://github.com/fasster1912/RabbitEngine/actions/workflows/ci.yml) · [MIT License](LICENSE) · [Issues](https://github.com/fasster1912/RabbitEngine/issues) · [Contributing](CONTRIBUTING.md) · [Roadmap](ROADMAP.md)

**Pre-alpha.** The current build is a research prototype, not a production game engine. The public demo uses a neutral CC0 character and synthetic fixtures. A general character importer and model-independent garment and groom integration are still work in progress.

<p align="center">
  <img src="docs/media/character-showcase.png" width="60%" alt="RabbitEngine studio portrait of a separately licensed character" />
  <img src="docs/media/character-scene.png" width="32%" alt="The same dressed character standing on the engine floor" />
</p>

*Actual RabbitEngine look-development captures, using a separately licensed character made in Humanoit. The model and its source maps are not bundled; the public build below uses the CC0 fixture.*

## Get started

Windows x64, Rust/MSVC (tested with Rust 1.97.1), and a compatible GPU/driver. From the repository root:

```powershell
cargo build --locked --release -p rabbit-editor -p rabbit-lab
.\target\release\rabbit-editor.exe --asset cc0 --retarget
```

The character and test fixtures are included; no proprietary model is required. Explore the headless tools with `cargo run --locked --release -p rabbit-lab -- --help`, or run `cargo test --workspace --locked --release` to verify the build.

![RabbitEngine editor showing a neutral character and a synchronized diagnostic viewport](docs/media/engine-ui.png)

*The native editor, running the public neutral character.*

## What's here

- [`rabbit-render`](crates/rabbit-render): physically based wgpu renderer, calibrated HDR lighting, material and visibility diagnostics.
- [`rabbit-body`](crates/rabbit-body): fixed-step, reduced-order body mechanics, motion and contact experiments.
- [`rabbit-cloth`](crates/rabbit-cloth): independent XPBD fabric solver with stretch, shear, bend, seams and contact constraints.
- [`rabbit-editor`](crates/rabbit-editor): native egui editor, camera, inspector and simulation controls.
- [`rabbit-lab`](crates/rabbit-lab): headless captures, benchmarks, CLI and local stdio MCP/JSON-RPC.
- [`rabbit-contracts`](crates/rabbit-contracts): shared validated surface topology and frame contracts.

![Public neutral character walking, rendered by RabbitEngine](docs/media/character-motion.gif)

*Headless GPU capture of the neutral character's motion.*

## Contribute

I'm developing RabbitEngine on my own, and I would love some help. **Any part of the engine is open to improvement.** You don't need an assigned issue or to stick to the roadmap. Fix something that bothers you, try a better algorithm, add a regression test, improve rendering quality, or help make the editor easier to use. Larger redesigns are welcome as proposals.

Start with the [open issues](https://github.com/fasster1912/RabbitEngine/issues), [open a new issue](https://github.com/fasster1912/RabbitEngine/issues/new/choose), or send a [pull request](https://github.com/fasster1912/RabbitEngine/pulls). See the [contribution guide](CONTRIBUTING.md) for tests, performance evidence and asset licensing. Both first-time and experienced contributors are welcome.

<details>
<summary>More captures and experiments</summary>

![Calibrated material pipeline with roughness and normal diagnostics](docs/media/material-pipeline.png)

*Actual material-validation renders from the GPU pipeline.*

![Synthetic elbow solver experiment](docs/media/solver-demo.gif)

*Independently solved static elbow poses, comparing 0 kg and 3 kg loads. The animation illustrates an angle sweep, not transient medical simulation.*

[Studio portrait and render channels](docs/media/studio-portrait.png) · [Gait diagnostics](docs/media/simulation-diagnostics.png) · [Silent MP4 showcase](docs/media/showcase.mp4) · [Capture provenance](docs/media/PROVENANCE.md)

</details>

## Technical notes

[Rendering](docs/rendering.md) · [Cloth](docs/cloth.md) · [Anatomical diagnostics](docs/anatomical-diagnostics.md) · [Elastic-band experiments](docs/elastic-band.md) · [Surface water](docs/surface-water.md) · [Roadmap](ROADMAP.md) · [Change log](CHANGELOG.md)

## License

Original source and documentation are [MIT](LICENSE). The included CC0 graphics, CC BY 4.0 aggregate gait data and third-party material have separate licenses and attributions. See [Third-party notices](THIRD_PARTY_NOTICES.md) and [media provenance](docs/media/PROVENANCE.md). Private and proprietary character assets are not included.
