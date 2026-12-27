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
