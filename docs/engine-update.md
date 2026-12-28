# Motion, material and viewport update

The public source includes independent engineering experiments and editor controls; it is still pre-alpha. The `cc0` bundled neutral fixture supports canonical gait and squat, diagnostics and ordinary camera navigation. The source-rig and mounted-cloth pipelines are present in code but fitted input packets are deliberately absent; the disabled local adapter is not a general importer.

- [Generic articulated drive](../crates/rabbit-body/docs/articulated-drive-v1.md), [pose correctives](../crates/rabbit-body/docs/pose-corrective-drivers.md), [squat IK](../crates/rabbit-body/docs/barbell-squat-ik.md).
- [Regional skin](../crates/rabbit-render/REGIONAL_SKIN.md), [optical profiles](../crates/rabbit-render/OPTICAL_QUALITY.md).
- `rabbit-cloth` provides independent mounted-contact and sleeve numerical fixtures, coarse contact, tear/repair and conservative moisture ledger. These are engineering approximations, not measured textile parameters. The local garment adapter demonstrates binding to validated source geometry; no fitted data is distributed.
- `rabbit-lab` separates canonical landmarks from generic articulated sources and keeps source-local solver state separate from world placement. The local adapter's 52-node schema is not a universal rig importer; arbitrary import formats and asset-independent binding remain open work.
- Orbit/Level/Top, zoom and keyboard navigation operate in the orthographic viewport. The route implementation uses actor-local support motion, not force-coupled root dynamics. The shipped neutral asset remains in-place; actual world Roam/Track require a compatible actor adapter. `Scene::set_walk_route` rejects non-local assets because `FullLab` has no runtime `ScenePlacement` or stationary-floor adapter yet. The canonical numerical route is independently tested; enabling real world motion on CC0 requires connecting placement and picking, not merely enabling the switch.

```powershell
cargo build --locked --release -p rabbit-editor -p rabbit-lab
.\target\release\rabbit-editor.exe --asset cc0 --retarget
cargo test --workspace --locked --release
```
