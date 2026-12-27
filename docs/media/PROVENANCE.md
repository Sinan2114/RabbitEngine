# Public media provenance

Unless otherwise stated, these are actual captures of the public neutral CC0 character or synthetic simulation fixtures. The separately licensed character showcase and original banner artwork are explicitly identified below. No imported model files, source maps, reference photographs, desktop/account screens or private file paths are included.
The motion GIFs are sequences of actual GPU-rendered headless stills, not recordings of live editor interaction. The optional silent MP4 combines the two sequences. The editor PNG is a native application screenshot.

## character-motion.gif

54 actual GPU renders captured with the public neutral CC0 fixture, Far LOD, 37,520 triangles. `rabbit-lab full-capture --width 600 --height 600 --detail far --motion walk --time T --yaw 42 --out <frame>` for fixed 120-Hz sample ticks `T = (67 + round(i * 4 / 0.9 * 120 / 54)) / 120`, `i=0..53`. Numerical overlays are taken from the actual CLI reports. In-place procedural walking, not a native screen recording or performance benchmark.

Dimensions: 960 × 600; frames: 54; animation duration: 4440 ms; SHA-256: `e59be787bc0472c27d9898ba58fe8079496aa3b428a3573fb95f0669f93ee836`.

## solver-demo.gif

27 independently solved 1-second static poses, comparing 0 kg versus 3 kg. `rabbit-lab compare --width 448 --height 340 --detail close --angle-deg A --load-kg 3 --out <pose>`, `A = 45 + 65 * (1 - cos(pi * i / 26)) / 2`, `i=0..26`. Frames replay forward and reverse (52 display frames). The overlays display actual numerical CLI metrics; the reverse sequence is a static-angle sweep illustration, not transient physics.

Dimensions: 960 × 600; frames: 52; animation duration: 4330 ms; SHA-256: `7c6a3bbd66df2e431fec3c7e46e0935dd87090b2ecbc42a1c715973d2d4a9772`.

## engine-ui.png

Native public editor screenshot using the neutral CC0 mesh: `rabbit-editor --asset cc0 --retarget --lod far --ui-size 1240x760 --frames 220 --screenshot engine-ui-raw.png --compare`. The synchronized Lit and world-normal views are shown; capture excludes desktop and account screens. PNG sanitized to IHDR/IDAT/IEND with pixel data preserved.

Dimensions: 1240 × 760; frames: 1; animation duration: 0 ms; SHA-256: `50f8ee67150eecf88481766b2673c79a3a159cbe789e18fdb290ebdb12b99f2f`.

## showcase.mp4

Silent H.264 concatenation of the public neutral gait sequence and synthetic static elbow comparison. 211 decoded frames; no additional footage, audio or private asset. Codec/container metadata only. The duration is a presentation sequence, not a realtime benchmark.

Dimensions: 960 × 600; frames: 211; animation duration: 8792 ms; SHA-256: `50d1e4ae8a106ef998775ffeb6ab13c1824618fe93f1e1d6aea820be4d8dc189`.


## studio-portrait.png

Five actual GPU captures of the included CC0 MakeHuman-derived public technical-suit fixture (Close LOD, 150,080 triangles), with the original calibrated HDR studio. Fixed pose, neutral and side key views, world normals and shadow visibility; the portrait framing and exposure are noted on the plate. Compositing is limited to placement, cropping/rescaling and explanatory labels. The fixture provenance is documented in [assets/human/provenance.json](../../assets/human/provenance.json). No Humanoit or other private character asset used.

Dimensions: 1760 × 1130; SHA-256: `1990f8e8b4b73771cc9741817df1ced7e5a74a608ddac1e1e4b47563bec35cd2`.

## simulation-diagnostics.png

Four actual GPU captures of the same public technical-suit fixture, Close LOD, at 0.708 s of fixed-step in-place procedural gait. Lit three-quarter and side views, shaded tissue-transfer palette (fixed 0–20 mm scale), and key-shadow visibility. The captured peak mesh transfer is 8.94 mm; not a medical or performance claim. Labels and layout only.

Dimensions: 1760 × 1032; SHA-256: `31d9a76e03cc536f92d5f203ea6e815a804b3141775a3ba6adc822dbd293e196`.

## material-pipeline.png

Actual public `rabbit-lab material-capture` synthetic PBR swatches rendered with neutral and rim key lighting, roughness channel, and world normals. No character maps or external media. The plate combines original GPU readbacks with captions; no retouching or generated images.

Dimensions: 1760 × 940; SHA-256: `d4dcd49a545fb0c0d982f06a2947d8e85f9d62bba4e7e8b5a9f6fd926029e22d`.

## rabbitengine-banner.png

Original RabbitEngine project identity artwork generated with OpenAI ImageGen. This is branding, not a render from RabbitEngine and not evidence of renderer capabilities. Original provenance metadata retained.

Dimensions: 2172 × 724; SHA-256: `a9886eb6b098406c51c1a12226b871ac4de49c25e57b93c29147d5c1f1538d8a`.

## character-showcase.png and character-scene.png

Actual RabbitEngine GPU captures of a separately licensed character authored with [Humanoit](https://github.com/azakhary/humanoit) using Epic character geometry, rig and studio materials, with locally authored procedural groom and clothing details. Both use Close LOD, studio lighting, neutral standing pose, clothing present and cloth dynamics disabled. Cropping only; no generated enhancement or retouch. These captures demonstrate a local look-development scene; the public executable examples use the included CC0 fixture instead.

Only flat illustrative stills and animations are shared. The character model, rig, source textures, fitted packets and all reference photos remain excluded. These images are not MIT-licensed source assets; no redistribution rights to the underlying model or third-party resources are granted. See [Humanoit licenses](https://github.com/azakhary/humanoit/blob/main/LICENSES.md), [Epic publisher agreement](https://www.unrealengine.com/eula/unrealengine) and [MetaHuman licensing](https://www.metahuman.com/license).

Unreal® is a trademark or registered trademark of Epic Games, Inc. in the United States of America and elsewhere. Unreal® Engine, Copyright 1998 - 2026, Epic Games, Inc. All rights reserved. RabbitEngine renders these frames using its own Rust/wgpu renderer, not Unreal Engine at runtime.

- `character-showcase.png`: 1300 × 1405; SHA-256: `b0031b79d5ac16adccbd2a65b86b979ad91a95f52a052f27ccce2a5f080ff1bc`.
- `character-scene.png`: 900 × 1800; SHA-256: `b04bf4649f1c30422f3f37d834c7a00854298b4bd78cbe5f4c072f7e217fe21a`.

## body-dynamics.gif and softbody-demo.gif

Actual synchronized headless GPU frames of the same separately licensed character disclosed above, fully clothed, with locally authored groom. RTX 3060 / Vulkan; 369,398 rendered triangles in the capture; 120 Hz fixed-step model sampled at 12 FPS. Lit and TissueTransfer views use the same pose/state, with measured visible surface displacement (mm) and reduced-order solver telemetry. Walking: visible limb transfer 1.66–8.33 mm, model quadriceps activation 1.95–100%, calves 1.54–26.97%; forces are simulated actuator values. Jump/landing: 0–12.91 mm visible limb transfer, modeled support 0–2122 N over the captured sequence. No claim of physiological EMG, volumetric muscle fibers, clinical validation, strain or pressure. Cloth dynamics disabled for these tissue-specific experiments. Captions and panel layout only; no generated visuals.

- `body-dynamics.gif`: 840 × 757, 54 sampled frames, 4.500 s; SHA-256 `c3e4882dcefe9d3990919daf3cbf93bca4381776a0c338a19b1c7f882c6a7cf2`.
- `softbody-demo.gif`: 840 × 757, 54 sampled frames, 4.500 s; SHA-256 `18c7431c4c0ce72118e49a6dca3d92048a53cd0e22b7e35ed380fb9722e8acf0`.

## wetness-demo.gif

Three synchronized actual GPU views of the same clothed local character: overall scene, Lit macro of cuff/hand, and WetField diagnostic. Fixed pose, keyframed normalized wetness supply 0→1→0, 60 frames sampled at 12 FPS, absorbency 0.85 and film roughness 0.115. Red encodes free film, green fabric uptake, blue bead height normalized to 1.4 mm. Procedural material field and animated optical response only; not a fluid simulation, actual absorption transport, or garment-to-skin water transfer. Captions and layout only. No external/generated media or retouching.

Dimensions: 1124 × 640, 60 frames, 5.000 s; SHA-256 `965ea4735ccc991f0a85ee69c7cd9fa1ec2f380fae76b19d6c2d0725cb328499`.

The three GIFs are illustrative flat media from the separately licensed local scene, subject to the same asset notices above; no model, maps, reference imagery or fitted source data are included.
