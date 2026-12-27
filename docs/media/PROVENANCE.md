# Public media provenance

These are actual captures of the public neutral CC0 character or synthetic simulation fixtures. They do not depict a private imported model, a real person, desktop/account screens or private file paths.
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