# Opt-in optical quality

The renderer now has two independent, non-destructive material opt-ins. Existing
materials remain unchanged. No assets, texture sets, or implementation from
HumanPro, MetaHuman, or the legacy engine are distributed or reconstructed.

## Asset authoring

- Skin: use `VertexMaterial::with_skin_scattering_profile(SkinScatteringProfile::Body)`
  for a verified visible skin mesh. Face and Ear are authored artistic profiles
  for explicitly validated semantic masks, not measured thickness. For blends use
  `SkinScatteringWeights` through `with_skin_scattering_weights`.
- Cloth: `with_directional_fabric(strength)` (0–1) opts mapped dielectric textile
  into the UV-aligned fiber-direction BRDF. UV orientation is not proof of actual
  warp/weft orientation: treat it as an artistic parameter and inspect seams.
- Existing skin diffusion option is the master for profile SSS. The fabric flag
  does not alter the micro-normal master or existing normal mapping.
- Builder calls reject incompatible material kinds, leaving contact/lab, eye,
  hair and ordinary textile/skin defaults intact. The optional vertex palette
  attribute is Float32x4 (three profile weights and fabric amount).

## Implementation and limits

The skin pass marks opted-in samples, writes camera-axial depth for them, and
retains the old radial depth convention for the untouched legacy pipeline. The
diffusion pass integrates normalized two-exponential annular mass, with a center
and 16 distributed neighboring taps. Profile radius multipliers are Body 1.30,
Face 0.90 and Ear 0.68; these are dimensionless authored settings, not measured
anatomical properties. A bilateral depth gate reduces bleeding at depth seams.
Legacy and opted-in samples cannot mix because their depth conventions differ.
The unchanged specular contribution remains separate. Current half-float depth
resolution, screen-space visibility, disocclusion and the boundary exclusion
are limitations; this is not finite-slab or true volumetric BSSRDF transport.

Textile direct lighting uses normalized elliptical GGX, height-correlated masking
and the existing Schlick Fresnel, diffuse energy treatment and light softness.
A guarded derivative UV frame falls back to the existing isotropic result for
degenerate charts. IBL redistributes existing isotropic prefilter samples along
the UV tangent with normalized symmetric weights; it is an approximation, not
a fully anisotropically integrated probe or a measured weave scattering model.
The existing water layer remains isotropic. Neither change adds geometry,
simulation, a new pass, or proprietary maps.

## Technical references

- Christensen and Burley, normalized diffusion profiles:
  https://www.seanet.com/~myandper/abstract/memo1504.htm
- Jimenez et al., screen-space separable SSS:
  https://www.iryoku.com/separable-sss/
- Jimenez et al., real-time skin translucency:
  https://pubmed.ncbi.nlm.nih.gov/20650726/
- Burley, physically based shading:
  https://disneyanimation.com/publications/physically-based-shading-at-disney/
- Heitz, masking-shadowing function:
  https://jcgt.org/published/0003/02/03/
- Disney practical volumetric sheen (reference concept only):
  https://www.disneyanimation.com/publications/practical-volumetric-sheen/

## Reproduction

```powershell
cargo test --release --locked --offline -p rabbit-render
cargo test --release --locked --offline -p rabbit-render --test material_quality -- --ignored --nocapture --test-threads=1
```

The latter requires a real GPU, is not ordinary CI, and saves PNGs into the local
artifact folder. Report actual elapsed GPU timestamp separately from editor FPS.
The synthetic profile edge/step tests are engineering regressions, not anatomical
validation. Character-level integration, real material masks and full editor
performance require separate lab/editor tests.
