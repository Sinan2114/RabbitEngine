# Regional skin detail and deformation-driven wrinkles

This original realtime shader layer complements, rather than replaces, the
renderer’s existing glTF maps, dielectric BRDF, skin microstructure, shadow and
screen-space diffuse scattering. There is no imported wrinkle map, sculpt stamp,
third-party shader code, scan or model-specific skin data in this implementation.
It is an appearance approximation, not tissue mechanics or medical calibration.

## Adopt explicitly

Palette opt-in is model independent and uses three weights per vertex:

    use rabbit_render::{SkinRegion, SkinRegionWeights, VertexMaterial};

    let skin = VertexMaterial::gltf([0.49, 0.245, 0.16], 0.5, 0., true)
        .with_character_detail();
    let elbow = skin.with_regional_skin_wrinkles(SkinRegion::Flexion);
    let blended = skin.with_regional_skin_weights(SkinRegionWeights {
        general: 0.20,
        forearm: 0.40,
        flexion: 0.40,
    });
    let off = blended.with_regional_skin_weights(SkinRegionWeights::NONE);

All constructors set the three weights to zero. A finite weight is in [0,1];
their sum may be at most one (with a tiny rounding tolerance for GPU palette
validation). Partial sums fade the new appearance. Each term interpolates across
triangles, without interpolating or reusing the existing material-kind tags.

Only explicit regular skin (kind 1) and character skin (kind 7) opt in. Hair,
eyes, textiles, inherited materials and signed contact/lab materials are
excluded; conversion to those classes clears weights. This avoids applying body
crease details to clothing or disrupting the older instrumented contact fixture.
The usual RenderOptions::micro_normal switch disables all new tint, roughness
and normals as well as its pre-existing microdetail semantics. There is no new
RenderOptions field. No atlas, simulation, skinning, or silhouette is altered.

Importers must select reasonable regions from their own validated rig/profile
rather than hardcoded world Y or guessed sensitive anatomy. Use generalized skin
for neutral areas, forearm for fine elongated creases, and flexion for neutral
joint bend regions such as elbow and knee. These are artistic profiles, not
anatomical segmentation or calibrated material parameters. The renderer does not
infer a model's real anatomy.

## Compute compression, not the pose label

Call OffscreenRenderer::init_material_reference with the same mesh topology
and a known rest SurfaceFrame before animation. For compatibility the old API
still freezes the first drawn surface if no reference was provided. If that first
surface is already bent, all new strain is relative to that snapshot: the
renderer cannot infer the unavailable neutral geometry.

At each rasterized fragment, the shader already has the rest coordinates
r and current world position x. Their screen-space derivatives represent the
same triangle parameterization. Resolve an orthonormal rest tangent basis:

    a = length(dr/dpx)
    u = (dr/dpx) / a
    q = dot(dr/dpy, u)
    w = dr/dpy - q*u
    b = length(w)
    v = w/b

Then map u,v to the current geometry:

    F0 = (dx/dpx) / a
    F1 = ((dx/dpy) - q*F0) / b
    C  = [ dot(F0,F0)  dot(F0,F1)
           dot(F0,F1)  dot(F1,F1) ]

Eigenvalues of C are squared principal stretches. The minimum supplies a
bounded contraction measure and the maximum a bounded extension measure.
Because the metric uses inner products, a rigid rotation of F leaves C
unchanged; translation disappears from derivatives. Skewed charts are handled
by Gram-Schmidt. Finite bounds and relative degeneracy tests reject singular,
collapsed or extreme triangles instead of introducing very large bump slopes.

Dynamic grooves use two independent smooth 3-D gradient fields in frozen rest
coordinates (frequencies 118 and 285 per metre). Take each contour's analytic
gradient, project it onto the rest tangent basis, and normalize to d. Its
specific cross-groove stretch is sqrt(d^T*C*d). Only contracting contours
receive extra contrast and an analytic cubic depression. This samples varying
contour direction without choosing an unstable eigenvector sign or multiplying
an absolute coordinate by a changing direction/frequency. Wrinkles therefore
form preferentially across local contraction and do not follow the screen grid.
Pixel-footprint filtering fades frequencies before aliasing. Mask/strain/filter
derivatives are deliberately omitted: sharp changes in triangle metric should
not themselves create fake raised seams.

The regional layer supplies separate mottling at 48/m, grain at 410/m, bounded
color tint, roughness offsets and restorative directional microgrooves.
Broad maximum art amplitudes are 48/96/270 micrometres for
general/forearm/flexion; fine amplitudes 22/56/77 micrometres, weighted by
compression, region and bandlimit; these values are not measured skin heights.
Compression modestly roughens, extension partly smooths. The existing
surface-gradient composition clamps only pathological/grazing extrapolation.
The original diffuse/scattering pipeline remains in charge; no fabricated
blood-flow, additional occlusion, depth-filter changes or second specular
energy layer are introduced.

Limitations: piecewise-linear triangle strain from the visible surface is noisy
on very coarse/inverted triangles and cannot reproduce an artist's actual
wrinkle shape, hidden anatomy, true displacement, tissue stress or volumetric
skin deformation. There is no temporal texture history, collision force input,
clinical validity or medical usage claim. Existing solver and importer fidelity
determine what deformation the shader receives. Steeply compressed wrinkles may
fade at distance due to bandlimit; this is intentional.

## Reproducible checks

    cargo test --release --locked -p rabbit-render
    cargo test --release --locked -p rabbit-render --test regional_skin -- --ignored --nocapture --test-threads=1

The second command requires a compatible GPU and supported timestamp queries.
Set RABBIT_REGIONAL_SKIN_CAPTURE_DIR to save diagnostic/rest/bend comparisons.
It tests a wholly synthetic neutral curved strip and one independently
compressed bend, not an actual human mesh. It measures the current GPU pass,
not native viewport FPS.

## Primary references (technical inspiration only)

- [HumanPro official feature overview](https://sites.google.com/view/khumanpro/home)
  describes an 8K texture workflow and animation-driven wrinkles; its
  proprietary addon/code/assets are not used or reproduced here.
- [Barrielle et al., Fast Dynamic Facial Wrinkles (Disney Research Studios, 2024)](https://studios.disneyresearch.com/2024/04/26/fast-dynamic-facial-wrinkles/):
  direction-sensitive wrinkle response and GPU-friendly approximations.
- [Skin Microstructure Deformation (USC ICT)](https://vgl.ict.usc.edu/Research/SkinStretch/):
  experimentally observed directional microstructure response to stretching and
  compression. The implementation uses only qualitative principles, not scans
  or measured templates.
- [Procedural Wrinkles (Blender Studio)](https://studio.blender.org/blog/procedural-wrinkles/):
  deformation-derived tension and orientation rather than pose-label-only
  triggering.

No external skin-stamp asset is required, downloaded or distributed. A future
licensed artist-authored map layer could use these same regional masks but is
a distinct addition.
