// Original linear-light material: dielectric GGX and diffuse in separate targets.
struct View { vp:mat4x4<f32>,eye_roughness:vec4<f32>,base_reflectance:vec4<f32>,scatter:vec4<f32>,light_vp:mat4x4<f32>,shadow:vec4<f32>,wet:vec4<f32>,wet_spot:vec4<f32>,display:vec4<f32>,ortho_to_eye:vec4<f32>,actor_placement:vec4<f32> }
@group(0) @binding(0) var<uniform> view:View;
@group(1) @binding(0) var base_color_tex:texture_2d<f32>;
@group(1) @binding(1) var mr_tex:texture_2d<f32>;
@group(1) @binding(2) var normal_tex:texture_2d<f32>;
@group(1) @binding(3) var map_sampler:sampler;
@group(2) @binding(0) var shadow_depth:texture_depth_2d;
@group(2) @binding(1) var shadow_compare:sampler_comparison;
// All five textures are preintegrals of the engine's own linear HDR studio.
@group(3) @binding(0) var room_rad:texture_cube<f32>;
@group(3) @binding(1) var key_rad:texture_cube<f32>;
@group(3) @binding(2) var room_irr:texture_cube<f32>;
@group(3) @binding(3) var key_irr:texture_cube<f32>;
@group(3) @binding(4) var dfg_lut:texture_2d<f32>;
@group(3) @binding(5) var studio_sampler:sampler;
fn probe_frame(a:vec3<f32>)->mat3x3<f32>{
    let x=normalize(cross(vec3<f32>(0.,1.,0.),a));return mat3x3<f32>(x,cross(a,x),a);
}
fn key_probe_dir(d:vec3<f32>,axis:vec3<f32>)->vec3<f32>{
    return probe_frame(normalize(vec3<f32>(-.45,.70,.83)))*(transpose(probe_frame(axis))*d);
}
fn studio_diff(n:vec3<f32>,axis:vec3<f32>,vis:f32)->vec3<f32>{
    return textureSampleLevel(room_irr,studio_sampler,n,0.).rgb+
        vis*textureSampleLevel(key_irr,studio_sampler,key_probe_dir(n,axis),0.).rgb;
}
fn directional_fresnel(nv:f32,r:f32,f0:vec3<f32>)->vec3<f32>{
    let ab=textureSampleLevel(dfg_lut,studio_sampler,clamp(vec2<f32>(nv,r),vec2<f32>(.5/64.),vec2<f32>(1.-.5/64.)),0.).rg;
    // Compensation for missing inter-reflections between GGX microfacets (finite in a white furnace).
    return min(vec3<f32>(1.),(f0*ab.x+ab.y)*(1.+f0*(1./max(ab.x+ab.y,.20)-1.)));
}
fn studio_spec(n:vec3<f32>,v:vec3<f32>,r:f32,f0:vec3<f32>,axis:vec3<f32>,vis:f32)->vec3<f32>{
    let rr=clamp(r,.035,1.);let dir=reflect(-v,n);
    let L=textureSampleLevel(room_rad,studio_sampler,dir,rr*7.).rgb+
        vis*textureSampleLevel(key_rad,studio_sampler,key_probe_dir(dir,axis),rr*7.).rgb;
    return L*directional_fresnel(max(dot(n,v),.001),rr,f0);
}
fn key_shell_mm(world:vec3<f32>)->f32{
    if view.shadow.x<.5{return 100.;}
    let h=view.light_vp*vec4<f32>(world,1.);let q=h.xyz/h.w;
    let uv=q.xy*vec2<f32>(.5,-.5)+.5;
    if any(uv<=vec2<f32>(0.))||any(uv>=vec2<f32>(1.))||q.z<0.||q.z>1.{return 100.;}
    let sz=vec2<i32>(textureDimensions(shadow_depth));
    let z=textureLoad(shadow_depth,clamp(vec2<i32>(uv*vec2<f32>(sz)),vec2<i32>(0),sz-1),0);
    // Orthographic key buffer; convert z clip difference back into world mm.
    let grad=length(vec3<f32>(view.light_vp[0].z,view.light_vp[1].z,view.light_vp[2].z));
    return max(0.,q.z-z)*1000./max(grad,1e-5);
}
struct V { @builtin(position) clip:vec4<f32>, @location(0) world:vec3<f32>, @location(1) normal:vec3<f32>, @location(2) reference:vec3<f32>, @location(3) mat:vec4<f32>, @location(4) props:vec4<f32>, @location(5) uv_mode:vec4<f32>, @location(6) regional_skin:vec3<f32>, @location(7) optical_quality:vec4<f32>, @location(8) @interpolate(flat) ground:u32 }
@vertex fn vs_main(@location(0) p:vec3<f32>,@location(1)n:vec3<f32>,@location(2) ref_p:vec3<f32>, @location(3) mat:vec4<f32>, @location(4) props:vec4<f32>,@location(5) uv_mode:vec4<f32>, @location(6) regional_skin:vec3<f32>, @location(7) optical_quality:vec4<f32>, @builtin(instance_index) instance:u32)->V {
    var wp=p;var wn=n;
    if instance==1u {
        let a=view.actor_placement;
        wp=vec3<f32>(a.w*p.x+a.z*p.z+a.x,p.y,-a.z*p.x+a.w*p.z+a.y);
        wn=vec3<f32>(a.w*n.x+a.z*n.z,n.y,-a.z*n.x+a.w*n.z);
    }
    var o:V;o.clip=view.vp*vec4<f32>(wp,1.);o.world=wp;o.normal=wn;o.reference=ref_p;o.mat=mat;o.props=props;o.uv_mode=uv_mode;o.regional_skin=regional_skin;o.optical_quality=optical_quality;o.ground=select(0u,1u,instance==2u);return o;
}
struct Lobes {diff:vec3<f32>,spec:vec3<f32>}
fn light(n:vec3<f32>,v:vec3<f32>,l:vec3<f32>,r:f32,base:vec3<f32>,f0:vec3<f32>,metal:f32,power:vec3<f32>,angular:f32)->Lobes {
    let nl=max(dot(n,l),0.);let nv=max(dot(n,v),0.0001);let h=normalize(v+l);
    // Approximate finite-size studio soft-box angular spread, not exact area integration.
    let r_spec=sqrt(clamp(r*r+angular*angular,0.0,1.0));
    let nh=clamp(dot(n,h),0.,1.);let vh=clamp(dot(v,h),0.,1.);let a=max(0.0016,r_spec*r_spec);let a2=a*a;
    let d0=nh*nh*(a2-1.)+1.;let d=a2/(3.14159265*d0*d0);
    let vis=0.5/max(0.0001,nl*sqrt(nv*nv*(1.-a2)+a2)+nv*sqrt(nl*nl*(1.-a2)+a2));
    let f=f0+(1.-f0)*pow(1.-vh,5.);
    return Lobes(nl*(1.-f)*(1.-metal)*base*power/3.14159265,nl*(d*vis*f)*power);
}
// Directional textile BRDF: a UV-aligned tangent frame from existing surface
// differentials. Coverage/microgeometry stay on the original material; no
// new mesh or imported weave normal is required.
struct FabricFrame { tangent:vec3<f32>, valid:bool }
fn fabric_frame(n:vec3<f32>,dx:vec3<f32>,dy:vec3<f32>,ux:vec2<f32>,uy:vec2<f32>)->FabricFrame{
    let det=ux.x*uy.y-ux.y*uy.x;
    if !(abs(det)>max(1e-12,1e-4*length(ux)*length(uy))) {
        return FabricFrame(vec3<f32>(0.),false);
    }
    let raw=(dx*uy.y-dy*ux.y)/det;
    let t=raw-n*dot(raw,n);let t2=dot(t,t);
    if !(t2>1e-10 && t2<1e10) {return FabricFrame(vec3<f32>(0.),false);}
    return FabricFrame(t*inverseSqrt(t2),true);
}
// Elliptical normalized GGX + height-correlated Smith masking. Same Schlick
// dielectric energy and softbox broadening as the regular surface. This
// different distribution redirects an existing lobe, rather than adding one.
fn directional_fabric_light(n:vec3<f32>,t:vec3<f32>,v:vec3<f32>,l:vec3<f32>,
                            r:f32,base:vec3<f32>,f0:vec3<f32>,metal:f32,
                            power:vec3<f32>,angular:f32,strength:f32)->Lobes {
    let nl=max(dot(n,l),0.);let nv=max(dot(n,v),.0001);
    let hv=v+l;let h2=dot(hv,hv);
    if nl<=0. || h2<=1e-8 {return Lobes(vec3<f32>(0.),vec3<f32>(0.));}
    let h=hv*inverseSqrt(h2);let b=cross(n,t);
    let a=max(.0016,clamp(r*r+angular*angular,0.,1.));
    let aspect=sqrt(1.-.64*strength);
    let ax=clamp(a/aspect,.0016,1.);let ay=clamp(a*aspect,.0016,1.);
    let tx=dot(t,h)/ax;let ty=dot(b,h)/ay;let nh=clamp(dot(n,h),0.,1.);
    let a2=tx*tx+ty*ty+nh*nh;
    let d=1./max(3.14159265*ax*ay*a2*a2,1e-8);
    let vt=ax*dot(t,v);let vb=ay*dot(b,v);
    let lt=ax*dot(t,l);let lb=ay*dot(b,l);
    let sv=sqrt(nv*nv+vt*vt+vb*vb);
    let sl=sqrt(nl*nl+lt*lt+lb*lb);
    let vis=.5/max(.0001,nl*sv+nv*sl);
    let f=f0+(1.-f0)*pow(1.-clamp(dot(v,h),0.,1.),5.);
    return Lobes(nl*(1.-f)*(1.-metal)*base*power/3.14159265,nl*(d*vis*f)*power);
}
// The studio cubemap is prefiltered isotropically. Approximate a wider lobe in
// one tangent direction with two symmetric samples and normalized weights.
// It is not a full anisotropic environment convolution.
fn directional_fabric_studio(n:vec3<f32>,t:vec3<f32>,v:vec3<f32>,r:f32,f0:vec3<f32>,
                             key:vec3<f32>,visibility:f32,strength:f32,
                             center:vec3<f32>)->vec3<f32>{
    let ray=reflect(-v,n);
    let lateral=t-ray*dot(t,ray);let l2=dot(lateral,lateral);
    if !(l2>1e-6) {return center;}
    let across=lateral*inverseSqrt(l2);
    let rr=clamp(r,.035,1.);
    let spread=.72*rr;
    let side_r=clamp(rr*.82,.035,1.);
    let a=normalize(ray+spread*across);let b=normalize(ray-spread*across);
    let La=textureSampleLevel(room_rad,studio_sampler,a,side_r*7.).rgb+
        visibility*textureSampleLevel(key_rad,studio_sampler,key_probe_dir(a,key),side_r*7.).rgb;
    let Lb=textureSampleLevel(room_rad,studio_sampler,b,side_r*7.).rgb+
        visibility*textureSampleLevel(key_rad,studio_sampler,key_probe_dir(b,key),side_r*7.).rgb;
    let F=directional_fresnel(max(dot(n,v),.001),rr,f0);
    return mix(center,.5*center+.25*F*(La+Lb),strength);
}
fn hash(p:vec3<f32>)->f32{
    var t=fract(p*vec3<f32>(0.1237,0.1183,0.1371));t=t+dot(t,t.zxy+19.71);return fract((t.x+t.y)*t.z);
}
fn noise(p:vec3<f32>)->f32{
    let b=floor(p);let f=fract(p);let u=f*f*(3.-2.*f);
    let a=mix(hash(b),hash(b+vec3<f32>(1.,0.,0.)),u.x);
    let c=mix(hash(b+vec3<f32>(0.,1.,0.)),hash(b+vec3<f32>(1.,1.,0.)),u.x);
    let d=mix(hash(b+vec3<f32>(0.,0.,1.)),hash(b+vec3<f32>(1.,0.,1.)),u.x);
    let e=mix(hash(b+vec3<f32>(0.,1.,1.)),hash(b+vec3<f32>(1.,1.,1.)),u.x);
    return mix(mix(a,c,u.y),mix(d,e,u.y),u.z);
}
// Procedural skin detail in metre-scale frozen bind coordinates. No atlas, UV
// repeats, screen-space texel grid or trigonometric hash. A tetrahedral
// gradient lattice with compact C2 kernels supplies analytic derivatives;
// randomized pore locations/radii are independent of the gradient octaves.
// Legacy diagnostic fixtures retain their own procedural materials.
struct SkinField { value:f32, slope:vec3<f32> }
struct CharacterSkin { tint:vec3<f32>, roughness:f32, slope:vec3<f32> }
const SKIN_ROT = mat3x3<f32>(
    vec3<f32>(.8,.6,0.),
    vec3<f32>(-.36,.48,.8),
    vec3<f32>(.48,-.64,.6)
);
fn skin_hash(id:vec3<i32>, salt:u32)->u32 {
    var h=bitcast<u32>(id.x)*0x9e3779b9u ^ bitcast<u32>(id.y)*0x85ebca6bu ^ bitcast<u32>(id.z)*0xc2b2ae35u ^ salt;
    h=(h^(h>>16u))*0x7feb352du;
    h=(h^(h>>15u))*0x846ca68bu;
    return h^(h>>16u);
}
fn skin_random(h:u32)->vec3<f32>{
    return vec3<f32>(f32(h&1023u),f32((h>>10u)&1023u),f32((h>>20u)&1023u))*(2./1023.)-1.;
}
fn skin_corner(id:vec3<i32>, x:vec3<f32>, salt:u32)->SkinField{
    let t=max(.5-dot(x,x),0.);
    let t2=t*t;let t3=t2*t;let t4=t2*t2;
    let r=skin_random(skin_hash(id,salt));
    let g=r*inverseSqrt(max(dot(r,r),1e-6));
    let a=dot(g,x);
    return SkinField(t4*a,t4*g-8.*t3*a*x);
}
fn skin_simplex(q:vec3<f32>, salt:u32)->SkinField{
    let cell=floor(q+dot(q,vec3<f32>(1./3.)));
    let x=q-cell+dot(cell,vec3<f32>(1./6.));
    var a:vec3<f32>;var b:vec3<f32>;
    if x.x>=x.y {
        if x.y>=x.z {a=vec3<f32>(1.,0.,0.);b=vec3<f32>(1.,1.,0.);}
        else if x.x>=x.z {a=vec3<f32>(1.,0.,0.);b=vec3<f32>(1.,0.,1.);}
        else {a=vec3<f32>(0.,0.,1.);b=vec3<f32>(1.,0.,1.);}
    } else {
        if x.y<x.z {a=vec3<f32>(0.,0.,1.);b=vec3<f32>(0.,1.,1.);}
        else if x.x<x.z {a=vec3<f32>(0.,1.,0.);b=vec3<f32>(0.,1.,1.);}
        else {a=vec3<f32>(0.,1.,0.);b=vec3<f32>(1.,1.,0.);}
    }
    let id=vec3<i32>(cell);
    let s0=skin_corner(id,x,salt);
    let s1=skin_corner(id+vec3<i32>(a),x-a+1./6.,salt);
    let s2=skin_corner(id+vec3<i32>(b),x-b+1./3.,salt);
    let s3=skin_corner(id+vec3<i32>(1),x-.5,salt);
    return SkinField(48.*(s0.value+s1.value+s2.value+s3.value),48.*(s0.slope+s1.slope+s2.slope+s3.slope));
}
fn skin_band(p:vec3<f32>,frequency:f32,footprint:f32,salt:u32)->SkinField{
    // Fade high spatial frequencies out BEFORE they alias. Do not differentiate
    // the screen-dependent filter: that would invent relief at grazing angles.
    let f=1.-smoothstep(.24,.62,footprint*frequency);
    if f<=0. {return SkinField(0.,vec3<f32>(0.));}
    let s=skin_simplex(SKIN_ROT*p*frequency,salt);
    return SkinField(s.value*f,transpose(SKIN_ROT)*s.slope*(frequency*f));
}
// Narrow irregular furrows follow contours of a continuous warped-looking
// gradient field, not painted parallel stripes or square cells. Each contour
// is a smooth depression with its own analytic slope.
fn skin_furrows(p:vec3<f32>,footprint:f32)->SkinField {
    let freq=690.;
    let visible=1.-smoothstep(.10,.30,footprint*freq);
    if visible<=0. {return SkinField(0.,vec3<f32>(0.));}
    let s=skin_simplex(transpose(SKIN_ROT)*p*freq+vec3<f32>(.2,6.7,13.2),0x6da912e3u);
    let halfwidth=.22;
    let t=max(1.-s.value*s.value/(halfwidth*halfwidth),0.);
    let dh=6.*t*t*s.value/(halfwidth*halfwidth);
    return SkinField(-t*t*t*visible,SKIN_ROT*s.slope*(dh*freq*visible));
}
fn skin_pores(p:vec3<f32>,footprint:f32,density:f32)->SkinField{
    // Each jittered candidate lies within .29 of its lattice vertex, with
    // compact support < .27. Only the eight enclosing corners can contribute;
    // no discontinuity when crossing a grid boundary. Slices of this 3D field
    // have irregularly spaced, varied ellipsoidal depressions rather than stamps.
    let frequency=1740.;
    let bandlimit=1.-smoothstep(.09,.30,footprint*frequency);
    if bandlimit<=0. {return SkinField(0.,vec3<f32>(0.));}
    let q=transpose(SKIN_ROT)*p*frequency+vec3<f32>(17.3,9.1,43.7);
    let cell=floor(q);
    var height=0.;
    var slope=vec3<f32>(0.);
    for(var k=0u;k<8u;k++){
        let o=vec3<f32>(f32(k&1u),f32((k>>1u)&1u),f32((k>>2u)&1u));
        let id=vec3<i32>(cell+o);
        let h=skin_hash(id,0xace47f35u);
        let r=skin_random(h);
        let random2=skin_hash(id,0xc125dd31u);
        // Smooth a density threshold to keep a pore from popping at a
        // regional boundary. Radius and shape are random, not globally equal.
        let occupancy=smoothstep(f32(random2&1023u)/1023.-.08,f32(random2&1023u)/1023.+.08,density);
        let radius=.14+.095*f32((random2>>10u)&1023u)/1023.;
        let shape=vec3<f32>(.9+.20*f32((random2>>20u)&255u)/255.,1.10,1.);
        let offset=q-(cell+o+.29*r);
        let v=offset*shape;
        let t=max(1.-dot(v,v)/(radius*radius),0.);
        let weight=occupancy*(.70+.30*f32(h>>30u)/3.);
        height-=weight*t*t*t;
        slope+=weight*6.*t*t*offset*shape*shape/(radius*radius);
    }
    return SkinField(height*bandlimit,SKIN_ROT*slope*(frequency*bandlimit));
}
fn character_skin_field(p:vec3<f32>,footprint:f32)->CharacterSkin{
    // Regional weight fields use the imported rest anatomy in metres. Broad
    // transitions leave no seams; never control phase by a spatially varying
    // UV scale. Heights below are art-directed micrometre-scale priors, not
    // a scan or an individually calibrated model of dermal topography.
    let head=smoothstep(1.40,1.52,p.y);
    let hand=smoothstep(.39,.46,abs(p.x))*smoothstep(.72,.86,p.y)*(1.-head);
    let leg=(1.-smoothstep(.76,.93,p.y))*(1.-hand);
    let shin=leg*(1.-smoothstep(.43,.58,p.y));
    let distal=max(leg,hand);
    let medium=skin_band(p,42.,footprint,0x154ca219u);
    let meso=skin_band(p,540.,footprint,0x7a92f5b1u);
    let fine=skin_band(p,1510.,footprint,0x532fd2a9u);
    let furrow=skin_furrows(p,footprint);
    let density=mix(mix(mix(.68,.53,leg),.37,shin),.34,hand);
    let pores=skin_pores(p,footprint,mix(density,.76,head));
    // Regional depth priors in metres: abdomen, thigh, shin, dorsal hand,
    // neck/face. Detail is finer in the face to protect its baked identity.
    let meso_amp=mix(mix(mix(mix(38e-6,32e-6,leg),24e-6,shin),35e-6,hand),9e-6,head);
    let fine_amp=mix(mix(mix(mix(13e-6,12e-6,leg),10e-6,shin),15e-6,hand),4e-6,head);
    let furrow_amp=mix(mix(mix(mix(16e-6,14e-6,leg),12e-6,shin),18e-6,hand),4e-6,head);
    let pore_amp=mix(mix(mix(mix(35e-6,33e-6,leg),30e-6,shin),25e-6,hand),11e-6,head);
    let tint_gain=mix(mix(1.,.82,distal),.25,head);
    let tint=vec3<f32>(1.)+tint_gain*(medium.value*vec3<f32>(.06,.115,.09)+meso.value*vec3<f32>(.030,.060,.044)+vec3<f32>(.032*fine.value+.048*pores.value+.015*furrow.value));
    let rough=mix(1.,.35,head)*(.036*medium.value+.040*meso.value+.024*fine.value-.024*pores.value-.009*furrow.value);
    return CharacterSkin(tint,rough,meso_amp*meso.slope+fine_amp*fine.slope+furrow_amp*furrow.slope+pore_amp*pores.slope);
}
// Model-independent surface metric from the rest and deformed first derivatives.
// Gram-Schmidt resolves the reference tangent plane, F maps its basis to the
// current world surface, and C=transpose(F)*F removes rigid translation and
// rotation. No finite differences of strain or shared screen-pixel patterns.
struct SkinStrain {
    u:vec3<f32>, v:vec3<f32>, metric:vec3<f32>,
    compression:f32, extension:f32, valid:bool
}
fn neutral_strain()->SkinStrain {
    return SkinStrain(vec3<f32>(0.),vec3<f32>(0.),vec3<f32>(1.,0.,1.),0.,0.,false);
}
fn skin_surface_strain(rx:vec3<f32>,ry:vec3<f32>,dx:vec3<f32>,dy:vec3<f32>)->SkinStrain {
    let a2=dot(rx,rx); let b2=dot(ry,ry);
    // Reject degenerate reference charts and extremely foreshortened derivatives.
    if !(a2>1e-14 && b2>1e-14) {return neutral_strain();}
    let a=sqrt(a2); let u=rx/a; let along=dot(ry,u);
    let ortho=ry-u*along; let b_ortho2=dot(ortho,ortho);
    if !(b_ortho2>max(a2,b2)*1e-8) {return neutral_strain();}
    let b=sqrt(b_ortho2); let v=ortho/b;
    let f0=dx/a; let f1=(dy-f0*along)/b;
    let c=vec3<f32>(dot(f0,f0),dot(f0,f1),dot(f1,f1));
    // Bounds also reject NaN/Inf or pathological imported triangles. Folds
    // are cosmetic and should disappear gracefully rather than blow up.
    if !(c.x>=0. && c.x<=16. && c.z>=0. && c.z<=16. && abs(c.y)<=16.) {
        return neutral_strain();
    }
    let trace=c.x+c.z;
    let delta=sqrt(max((c.x-c.z)*(c.x-c.z)+4.*c.y*c.y,0.));
    let large=.5*(trace+delta);
    let small=max(c.x*c.z-c.y*c.y,0.)/max(large,1e-8);
    if !(small>=.01 && large<=16.) {return neutral_strain();}
    return SkinStrain(u,v,c,clamp(1.-sqrt(small),0.,.7),clamp(sqrt(large)-1.,0.,1.),true);
}

// Grooves are contours of original smooth 3-D gradient fields evaluated in
// frozen rest coordinates, with local normal direction set by their analytic
// tangent gradient. Only contours whose cross-groove direction actually
// contracts are raised in contrast/depth. This avoids eigenvector sign flips
// and unstable phase when the principal direction rotates between triangles.
struct RegionalGroove { slope:vec3<f32>, presence:f32 }
fn compression_groove(p:vec3<f32>,footprint:f32,s:SkinStrain,
                      frequency:f32,salt:u32,amplitude:f32)->RegionalGroove {
    let visible=1.-smoothstep(.10,.34,footprint*frequency);
    if visible<=0. || amplitude<=1e-8 {return RegionalGroove(vec3<f32>(0.),0.);}
    let f=skin_simplex(SKIN_ROT*p*frequency,salt);
    let g=transpose(SKIN_ROT)*f.slope;
    let tangent=vec2<f32>(dot(g,s.u),dot(g,s.v));
    let g2=dot(tangent,tangent);
    if g2<=1e-8 {return RegionalGroove(vec3<f32>(0.),0.);}
    let d=tangent*inverseSqrt(g2);
    let lambda=sqrt(max(s.metric.x*d.x*d.x+2.*s.metric.y*d.x*d.y+s.metric.z*d.y*d.y,0.));
    let activate=smoothstep(.035,.32,clamp(1.-lambda,0.,.7));
    let strength=visible*activate;
    let halfwidth=.29;
    let t=max(1.-f.value*f.value/(halfwidth*halfwidth),0.);
    // A compact cubic depression; differentiating neither mask nor contraction
    // avoids coarse triangle seams turning into fictitious normal spikes.
    let slope=amplitude*strength*frequency*(6.*t*t*f.value/(halfwidth*halfwidth))*g;
    return RegionalGroove(slope,strength*t*t*t);
}
fn regional_skin_field(p:vec3<f32>,footprint:f32,w:vec3<f32>,
                       rx:vec3<f32>,ry:vec3<f32>,dx:vec3<f32>,dy:vec3<f32>)->CharacterSkin {
    let clipped=clamp(w,vec3<f32>(0.),vec3<f32>(1.));let weights=clipped/max(dot(clipped,vec3<f32>(1.)),1.);
    let mask=dot(weights,vec3<f32>(1.));
    // Layers share the original rest-space analytic filter. Their individual
    // frequencies stay fixed under blends, so interpolating region weights
    // cannot slide the fine surface phase over a model.
    let mottle=skin_band(p,48.,footprint,0x8e32a917u);
    let grain=skin_band(p,410.,footprint,0x51c4bd27u);
    let tint_gain=dot(weights,vec3<f32>(.035,.051,.041));
    var tint=vec3<f32>(1.)+mottle.value*tint_gain*vec3<f32>(.55,1.,.75)
                    +grain.value*mask*vec3<f32>(.008,.013,.011);
    var roughness=dot(weights,vec3<f32>(-.008,.015,.022))
                 +mask*(mottle.value*.012+grain.value*.014);
    var slope=grain.slope*dot(weights,vec3<f32>(8e-6,18e-6,13e-6));
    let s=skin_surface_strain(rx,ry,dx,dy);
    if s.valid {
        let compressed=smoothstep(.025,.30,s.compression);
        let stretched=smoothstep(.035,.28,s.extension);
        // Original bounded appearance priors: compressed microgeometry
        // roughens while stretched microgeometry partly smooths. Existing
        // diffuse radiance/skin diffusion and dielectric energy stay in charge.
        roughness+=compressed*dot(weights,vec3<f32>(.035,.045,.065))-.023*stretched*mask;
        slope*=1.-.40*stretched;
        if s.compression>.035 {
            let broad= compression_groove(p,footprint,s,118.,0x192f653du,
                dot(weights,vec3<f32>(48e-6,96e-6,270e-6)));
            let fine= compression_groove(p,footprint,s,285.,0x33175a09u,
                dot(weights,vec3<f32>(22e-6,56e-6,77e-6)));
            slope+=broad.slope+fine.slope;
            let groove=clamp(broad.presence+.45*fine.presence,0.,1.)*mask;
            // Small diffuse tint in the groove, not fake cast shadows or a
            // claim of pressure-dependent physiology.
            tint*=1.-groove*vec3<f32>(.013,.028,.024);
            roughness+=.012*groove;
        }
    }
    return CharacterSkin(tint,roughness,slope);
}
// Material-space water: flat-patch film, absorbed pore water and resolved free-surface
// height are deliberately independent. A future solver can sample a field here.
// Radial raised caps die to zero before a cell boundary (no neighbour search).
fn water_bead(p:vec2<f32>,size_m:f32,load:f32,pixel_m:f32,salt:f32)->f32 {
    let q=p/size_m;
    let id=vec3<f32>(floor(q),salt);
    let seed=hash(id);
    let center=vec2<f32>(0.31)+0.38*vec2<f32>(hash(id+11.1),hash(id+37.8));
    let radius=mix(0.083,0.255,seed*seed);
    let local=(fract(q)-center)/radius;
    let h=max(1.-dot(local,local),0.);
    let resolve=1.-smoothstep(0.65,2.4,pixel_m/(size_m*radius));
    return h*h*radius*size_m*0.49*resolve*smoothstep(hash(id+83.6)*0.82,hash(id+83.6)*0.82+0.18,load);
}
// Fixed crooked lanes in upright bind space. Height pulses travel down (-Y).
// Passing the same point + time always yields the same water sample, even after camera cuts.
fn water_run(p:vec2<f32>,time:f32,pixel_m:f32)->vec2<f32>{
    let column=p.x/0.021;
    let seed=hash(vec3<f32>(floor(column),9.2,3.8));
    let lateral=fract(column)-(.30+.40*seed+.07*sin(p.y*59.+seed*21.)+.037*sin(p.y*141.+seed*9.));
    let width=mix(.022,.075,seed);
    let aa=min(.09,pixel_m/0.021);
    let track=(1.-smoothstep(width*.18,width+aa,abs(lateral)))*smoothstep(.30,.73,seed);
    let freq=mix(65.,126.,seed);
    let phase=p.y*freq+time*(.015+.012*seed)*freq+seed*45.;
    let head=pow(.5+.5*cos(phase),10.);
    let tail=smoothstep(-.84,.85,cos(phase-.65));
    return vec2<f32>(track*(.13+.61*tail+.26*head),track*head*.00074)*(1.-smoothstep(.0012,.004,pixel_m));
}
struct WaterField{film:f32, uptake:f32, height_m:f32}
fn water_field(p:vec3<f32>,axis:vec3<f32>,pixel_m:f32,cloth:bool)->WaterField {
    var load=view.wet.x;let time=view.wet.y;
    let large=noise(p*vec3<f32>(10.9,6.1,10.9)+vec3<f32>(13.8,19.1,5.7));
    let small=noise(p*vec3<f32>(47.,31.,47.)+vec3<f32>(3.1,0.,4.));
    if view.wet_spot.w>0. {
        let q=(p-view.wet_spot.xyz)/view.wet_spot.w;
        let edge=length(q)+.23*(large-.5)+.095*(small-.5);
        load*=1.-smoothstep(.42,1.,edge);
    }
    // Broad, irregular pore fronts persist at a fixed rest coordinate. Below saturation,
    // a porous fabric can be visibly damp without acquiring a smooth dielectric shell.
    let damp=smoothstep(.03,.46,load-(.88-large*.79)+(small-.5)*.24);
    let uptake=select(0.,damp*view.wet.z,cloth);
    let available=load*select(1.,1.-.84*view.wet.z,cloth);
    let beads=vec3<f32>(water_bead(p.zy,.011,available,pixel_m,2.),water_bead(p.xz,.009,available,pixel_m,7.),water_bead(p.xy,.011,available,pixel_m,5.));
    let fine=vec3<f32>(water_bead(p.zy+.07,.0048,available,pixel_m,8.),water_bead(p.xz+.03,.0048,available,pixel_m,9.),water_bead(p.xy+.04,.0048,available,pixel_m,10.));
    let run=water_run(p.zy,time,pixel_m)*axis.x+water_run(p.xy,time,pixel_m)*axis.z;
    let streams=damp*smoothstep(.22,.83,available);
    let bead_m=(dot(beads,axis)+dot(fine,axis))*(.36+.64*damp);
    let height=bead_m+streams*run.y;
    let free_film=damp*select(.48,.23,cloth)*(1.-uptake*.80)+run.x*streams*.85+smoothstep(.000015,.00026,bead_m);
    return WaterField(clamp(free_film,0.,1.),uptake,height);
}
fn tangent_normal(n:vec3<f32>,nx:vec3<f32>,dx:vec3<f32>,dy:vec3<f32>,u:vec2<f32>,w:vec2<f32>)->vec3<f32>{
    let det=u.x*w.y-u.y*w.x;
    if abs(det)<1e-10{return n;}
    let t0=(dx*w.y-dy*u.y)*sign(det);let b0=(dy*u.x-dx*w.x)*sign(det);
    let t=t0-n*dot(n,t0);
    if dot(t,t)<1e-12||dot(b0,b0)<1e-12{return n;}
    let t1=normalize(t);let b=cross(n,t1)*sign(dot(cross(n,t1),b0));
    let q=t1*nx.x+b*nx.y+n*nx.z;
    if dot(q,q)<1e-8{return n;}return normalize(q);
}
// UV V is the longitudinal fiber direction, not a screen-aligned fake tangent.
fn strand_tangent(n:vec3<f32>,dx:vec3<f32>,dy:vec3<f32>,ux:vec2<f32>,uy:vec2<f32>)->vec3<f32>{
    let det=ux.x*uy.y-ux.y*uy.x;
    var tangent=(dy*ux.x-dx*uy.x)*sign(det);
    tangent=tangent-n*dot(n,tangent);
    if abs(det)<1e-10||dot(tangent,tangent)<1e-12 {
        let axis=select(vec3<f32>(0.,1.,0.),vec3<f32>(1.,0.,0.),abs(n.y)>0.9);
        tangent=cross(n,axis);
    }
    return normalize(tangent);
}
// Kajiya-Kay-inspired tangent lobes with distinct longitudinal shift/width;
// a bounded card approximation, not a measured Marschner fiber BSDF.
fn hair_light(n:vec3<f32>,t:vec3<f32>,v:vec3<f32>,l:vec3<f32>,r:f32,base:vec3<f32>,power:vec3<f32>,gain:f32)->Lobes{
    let h=normalize(v+l);
    let tl=dot(t,l);let incidence=sqrt(clamp(1.-tl*tl,0.,1.));
    let coverage=0.27+0.73*abs(dot(n,l));
    let t_primary=normalize(t+n*0.055);let t_secondary=normalize(t-n*0.11);
    let ta=dot(t_primary,h);let tb=dot(t_secondary,h);
    let a=sqrt(clamp(1.-ta*ta,0.,1.));
    let b=sqrt(clamp(1.-tb*tb,0.,1.));
    let primary=pow(a,mix(78.,18.,r));
    let secondary=pow(b,mix(32.,7.,r));
    let fresnel=0.036+0.07*pow(1.-clamp(dot(v,h),0.,1.),5.);
    let diff=base*power*(incidence*coverage*0.32);
    let spec=(vec3<f32>(fresnel)*primary+base*0.12*secondary)*power*incidence*coverage*0.78*gain;
    return Lobes(diff,spec);
}
// Apply an additional height field as a surface gradient, composing with
// the existing mapped normal. The base tangent plane is geometric, not
// already tilted by the normal map. Clamp only singular/grazing extrapolation.
fn character_gradient(n:vec3<f32>,geom_n:vec3<f32>,world_dx:vec3<f32>,world_dy:vec3<f32>,hx:f32,hy:f32)->vec3<f32>{
    let r1=cross(world_dy,geom_n); let r2=cross(geom_n,world_dx);
    let area=dot(world_dx,r1);
    if abs(area)<1e-10 {return n;}
    var g=(hx*r1+hy*r2)/area;
    g*=min(1.,.75/max(length(g),1e-6));
    return normalize(n-max(dot(n,geom_n),0.)*g);
}
fn surface_gradient(n:vec3<f32>,dpdx:vec3<f32>,dpdy:vec3<f32>,hx:f32,hy:f32)->vec3<f32>{
    let r1=cross(dpdy,n);let r2=cross(n,dpdx);let d=dot(dpdx,r1);
    if abs(d)<1e-10{return n;}
    let gradient=(hx*r1+hy*r2)/d;
    return normalize(n-gradient);
}
// Antialiased 5 cm lines in a frozen material coordinate frame. The tangent-plane
// blend prevents line crowding when viewing the envelope from the side or rear.
fn grid_ink(p:vec3<f32>,w:vec3<f32>,axis:vec3<f32>)->f32{
    let d=abs(fract(p*20.+0.5)-0.5);
    let lines=1.-smoothstep(vec3<f32>(0.018),max(vec3<f32>(0.021),w*20.*0.8),d);
    let triplanar=vec3<f32>(max(lines.y,lines.z),max(lines.x,lines.z),max(lines.x,lines.y));
    return dot(triplanar,axis);
}
// Real directional occlusion from current geometry. Receiver normal offset
// is in metres; comparison depth bias follows projection scale. 3x3 PCF,
// using comparison filtering. Outside the bounded light volume is unshadowed.
fn key_visibility(world:vec3<f32>,geom_n:vec3<f32>,l:vec3<f32>,world_dx:vec3<f32>,world_dy:vec3<f32>,softbox:bool)->f32{
    if view.shadow.x<0.5 {return 1.;}
    let bias=view.shadow.y*(1.-clamp(dot(geom_n,l),0.,1.));
    let clip=view.light_vp*vec4<f32>(world+geom_n*bias,1.);
    let ndc=clip.xyz/clip.w;
    let uv=vec2<f32>(ndc.x*0.5+0.5,0.5-ndc.y*0.5);
    if ndc.z<0.||ndc.z>1.||any(uv<vec2<f32>(0.))||any(uv>vec2<f32>(1.)){return 1.;}
    // Receiver-plane depth gradient in light UV coordinates. A PCF neighbour
    // is compared to the receiver plane at that neighbour, rather than to the
    // center pixel's depth. This avoids diagonal self-shadow banding.
    let px=(view.light_vp*vec4<f32>(world_dx,0.)).xyz/clip.w;
    let py=(view.light_vp*vec4<f32>(world_dy,0.)).xyz/clip.w;
    let dx=vec2<f32>(px.x,-px.y)*0.5;let dy=vec2<f32>(py.x,-py.y)*0.5;
    let determinant=dx.x*dy.y-dx.y*dy.x;
    var gradient=vec2<f32>(0.);
    if abs(determinant)>1e-10 {
        gradient=vec2<f32>(px.z*dy.y-py.z*dx.y,dx.x*py.z-dy.x*px.z)/determinant;
        gradient=clamp(gradient,vec2<f32>(-3.),vec2<f32>(3.));
    }
    // A hardware bilinear compare touches four texels at the same reference;
    // a small bounded residual bias covers the half-texel receiver gradient.
    let filter_bias=min(0.0015,0.75*view.shadow.w*dot(abs(gradient),vec2<f32>(1.)));
    let depth=ndc.z-view.shadow.z-filter_bias;
    // Bounded single-map softbox visibility for opaque surfaces. Estimate emitter
    // penumbra from actual light-space blocker separation in metres. Near-contact
    // creases keep the footprint of the original 3x3 comparison filter.
    if view.display.x>.5 && softbox && dot(geom_n,l)>.06 {
        let dims=vec2<i32>(textureDimensions(shadow_depth));
        let z_per_m=max(1e-5,length(vec3<f32>(view.light_vp[0].z,view.light_vp[1].z,view.light_vp[2].z)));
        let uv_per_m=.5*length(vec3<f32>(view.light_vp[0].x,view.light_vp[1].x,view.light_vp[2].x));
        let search=min(.008*uv_per_m,14.*view.shadow.w);
        var disc=array<vec2<f32>,12>(
            vec2<f32>(.13,.11),vec2<f32>(-.27,.27),vec2<f32>(-.06,-.44),vec2<f32>(.47,.24),
            vec2<f32>(-.53,.00),vec2<f32>(.36,-.51),vec2<f32>(.01,.70),vec2<f32>(-.56,-.44),
            vec2<f32>(.80,-.13),vec2<f32>(-.43,.72),vec2<f32>(-.29,-.86),vec2<f32>(.68,.67));
        var distance_sum=0.;var count=0.;
        for(var j=0u;j<6u;j++){
            let off=disc[j*2u]*search;
            let cell=clamp(vec2<i32>((uv+off)*vec2<f32>(dims)),vec2<i32>(0),dims-1);
            let gap=(depth+dot(gradient,off)-textureLoad(shadow_depth,cell,0))/z_per_m;
            if gap>.0012 {distance_sum+=min(.055,gap);count+=1.;}
        }
        let radius=min(min(.011*uv_per_m,20.*view.shadow.w),
                       .36*distance_sum/max(count,1.)*uv_per_m);
        if radius>1.3*view.shadow.w {
            var soft_visibility=0.;
            // Stable area quadrature; no per-frame noise. The first, sparse blocker
            // search is not reused as the actual area filter over visible penumbrae.
            var penumbra=array<vec2<f32>,32>(
                vec2<f32>(0.125000,0.000000),vec2<f32>(-0.159645,0.146248),vec2<f32>(0.024436,-0.278438),vec2<f32>(0.201222,0.262459),
                vec2<f32>(-0.369268,-0.065318),vec2<f32>(0.349802,-0.222516),vec2<f32>(-0.117002,0.435242),vec2<f32>(-0.223136,-0.429634),
                vec2<f32>(0.484115,0.176798),vec2<f32>(-0.503641,0.207896),vec2<f32>(0.242788,-0.518824),vec2<f32>(0.179414,0.572001),
                vec2<f32>(-0.540757,-0.313380),vec2<f32>(0.634370,-0.139464),vec2<f32>(-0.387146,0.550675),vec2<f32>(-0.089440,-0.690200),
                vec2<f32>(0.549072,0.462758),vec2<f32>(-0.738878,0.030555),vec2<f32>(0.538955,-0.536332),vec2<f32>(-0.036058,0.779792),
                vec2<f32>(-0.512818,-0.614527),vec2<f32>(0.812360,0.109302),vec2<f32>(-0.688311,0.478909),vec2<f32>(0.188086,-0.836061),
                vec2<f32>(0.435033,0.759191),vec2<f32>(-0.850448,-0.271316),vec2<f32>(0.826102,-0.381680),vec2<f32>(-0.357888,0.855156),
                vec2<f32>(-0.319407,-0.888034),vec2<f32>(0.849909,0.446688),vec2<f32>(-0.944035,0.248845),vec2<f32>(0.536596,-0.834530));
            for(var j=0u;j<32u;j++){
                let off=penumbra[j]*radius;
                soft_visibility+=textureSampleCompareLevel(shadow_depth,shadow_compare,uv+off,depth+dot(gradient,off));
            }
            return soft_visibility/32.;
        }
    }

    var visibility=0.;
    for(var y=-1;y<=1;y++){for(var x=-1;x<=1;x++){
        let offset=vec2<f32>(f32(x),f32(y))*view.shadow.w;
        visibility+=textureSampleCompareLevel(shadow_depth,shadow_compare,uv+offset,depth+dot(gradient,offset));
    }}
    return visibility/9.;
}
struct GBuffer { @location(0) diffuse_coverage:vec4<f32>, @location(1) spec_distance:vec4<f32> }
@fragment fn fs_main(i:V,@builtin(front_facing) front:bool)->GBuffer{
    var n=normalize(i.normal)*select(-1.,1.,front);let geom_n=n;let v=view.ortho_to_eye.xyz;
    let dx=dpdx(i.world);let dy=dpdy(i.world);let ux=dpdx(i.uv_mode.xy);let uy=dpdy(i.uv_mode.xy);
    // Material coordinates are frozen at bind time: no camera/world-space texture swimming.
    let low=noise(i.reference*72.)-0.5;let high=noise(i.reference*510.)-0.5;
    let ref_dx=dpdx(i.reference);let ref_dy=dpdy(i.reference);
    let pixel_m=max(length(ref_dx),length(ref_dy));
    let detail=1.-smoothstep(0.00045,0.0018,pixel_m);
    let use_mat=i.props.w>0.5;
    let raw_kind=select(1.,i.props.z,use_mat);
    let lab_skin=raw_kind>4.5&&raw_kind<5.5;
    let lab_textile=raw_kind>5.5&&raw_kind<6.5;
    let character_skin=raw_kind>6.5&&raw_kind<7.5;
    let character_knit=raw_kind>7.5&&raw_kind<8.5;
    let kind=select(select(select(raw_kind,raw_kind-4.,lab_skin),1.,character_skin),3.,lab_textile||character_knit);
    let optical_eye=raw_kind>8.5&&raw_kind<10.5;let hair=kind>1.5&&kind<2.5;let cloth=kind>2.5&&!optical_eye;let skin=select(0.,1.,kind>0.5&&kind<1.5);var metal=select(0.,i.props.y,use_mat);
    let albedo=select(view.base_reflectance.xyz,i.mat.xyz,use_mat);
    let var_amp=select(0.35,1.,skin>0.5);
    var base=albedo*(1.+vec3<f32>(0.07,0.12,0.10)*low*var_amp+0.045*high*detail*var_amp);
    var r=clamp(select(view.eye_roughness.w,i.mat.w,use_mat)+(0.04*low+0.035*high*detail)*var_amp,0.,1.);
    if i.ground==1u {
        // A fixed metric grid on the stationary plane. Adaptive antialiasing and
        // fade remove high frequency shimmer at distant/grazing views.
        let gfoot=max(abs(dx.xz),abs(dy.xz));
        let minor_dist=abs(fract(i.world.xz*4.+.5)-.5)*.25;
        let major_dist=abs(fract(i.world.xz+.5)-.5);
        let gfilter=max(gfoot,vec2<f32>(.00002));
        let gminor=(1.-smoothstep(vec2<f32>(.00125),vec2<f32>(.00125)+gfilter,minor_dist))*(1.-smoothstep(vec2<f32>(.014),vec2<f32>(.10),gfoot));
        let gmajor=(1.-smoothstep(vec2<f32>(.0025),vec2<f32>(.0025)+gfilter,major_dist))*(1.-smoothstep(vec2<f32>(.05),vec2<f32>(.35),gfoot));
        let g=max(gminor.x,gminor.y)*.28+max(gmajor.x,gmajor.y)*.45;
        base=mix(vec3<f32>(.095,.112,.12),vec3<f32>(.17,.193,.20),clamp(g,0.,1.));
        r=.82;
    }

    // The contact fixture supplies a signed deformation field in the skin-kind
    // interval. Raised edges acquire shallow material-space folds; compression
    // flattens the pore field. Legacy skin (kind 1) has exactly zero added relief.
    let compression=clamp((kind-1.)/0.4,0.,1.)*skin;
    let relief=clamp((1.-kind)/0.35,0.,1.)*skin;
    let fold_detail=1.-smoothstep(.0008,.002,pixel_m);
    let folds=sin(i.reference.y*1570.8+low*1.6)*fold_detail*0.000040*relief;
    var micro_height=(high*detail*0.000045*(1.-0.42*compression)+folds)*skin*view.scatter.w;
    // Material-space details exclusively for the close-range contact fixture.
    // These are procedural appearance parameters, not measured skin anatomy.
    if lab_skin {
        let p=i.reference;
        let macro_mottle=noise(p*vec3<f32>(31.,24.,32.)+vec3<f32>(2.7,1.3,9.1))-.5;
        let middle=noise(p*vec3<f32>(190.,115.,175.)+vec3<f32>(7.1,2.4,1.1))-.5;
        let fine=noise(p*870.+vec3<f32>(1.4,4.7,9.1));
        let pore_filter=1.-smoothstep(.00045,.00135,pixel_m);
        let follicles=smoothstep(.71,.91,fine)*pore_filter;
        let fine_mottle=(fine-.5)*pore_filter;
        base*=1.+macro_mottle*vec3<f32>(.10,.22,.26)+middle*vec3<f32>(.05,.11,.08)+vec3<f32>(.06*fine_mottle-.14*follicles);
        r=clamp(r+middle*.10+high*detail*.075+follicles*.07,0.39,.76);
        micro_height+=(middle*.00010+high*detail*.00010-follicles*.000085)*(1.-.55*compression)*view.scatter.w;
    }
    if lab_textile {
        let p=i.reference;
        // A continuous woven structure around the local band, not painted stripes.
        let theta=atan2(p.z,p.x);
        let grain=noise(p*850.)-.5;
        let weave_filter=1.-smoothstep(.00065,.0021,pixel_m);
        let warp=cos(theta*136.+low*.8);
        let weft=cos(p.y*2600.+low*1.1);
        let interlace=warp*weft;
        let yarn=(.48*warp+.40*weft+.12*interlace)*weave_filter;
        base*=1.+yarn*.24+grain*.14+low*.12;
        r=clamp(r-yarn*.11+grain*.07,.45,.90);
        micro_height=(.00014*interlace*weave_filter+.00006*grain*detail)*view.scatter.w;
    }
    // Character skin uses a physical rest-space height field and analytic
    // derivatives, independent of the source glTF UV atlas. Never finite-
    // difference this high-frequency field across a 2x2 screen pixel quad.
    var character_color=vec3<f32>(1.); var character_r=0.;
    var character_slope=vec3<f32>(0.);
    if character_skin {
        micro_height=0.;
        if view.scatter.w>0.5 {
            let material=character_skin_field(i.reference,pixel_m);
            character_color=material.tint;
            character_r=material.roughness;
            character_slope=material.slope;
        }
    }
    if character_knit {
        // Wale and course coordinates follow each panel's authored UV rotation.
        let q=i.uv_mode.xy*vec2<f32>(16.,12.);
        let footprint=max(abs(ux),abs(uy))*vec2<f32>(16.,12.);
        let fu=1.-smoothstep(.20,.55,footprint.x);
        let fv=1.-smoothstep(.20,.55,footprint.y);
        let course=cos(6.2831853*q.y)*fv;
        let wale=cos(6.2831853*q.x+course*1.65)*fu;
        let knit_relief=.60*wale+.23*course+.17*wale*course;
        let nap=(noise(i.reference*118.+3.7)-.5)*(1.-smoothstep(.002,.006,pixel_m));
        let gain=view.scatter.w;
        character_color+=vec3<f32>(gain*(knit_relief*.075+nap*.075));
        character_r=gain*(nap*.035-knit_relief*.050);
        micro_height+=gain*(knit_relief*.000063+nap*.000045);
    }
    let hx=dpdx(micro_height);let hy=dpdy(micro_height);
    let double_sided=i.uv_mode.z>4.;let map_mode=i.uv_mode.z-select(0.,4.,double_sided);
    var water=WaterField(0.,0.,0.);
    if view.wet.x>0. {
        let area=abs(cross(ref_dx,ref_dy)); let a=area/max(max(area.x,area.y),max(area.z,1e-18));
        let weights=a*a*a*a;
        water=water_field(i.reference,weights/max(dot(weights,vec3<f32>(1.)),1e-9),pixel_m,cloth);
        if !(skin>0.5||cloth) {water=WaterField(0.,0.,0.);}
    }
    let dhx=dpdx(water.height_m);let dhy=dpdy(water.height_m);
    if !front && !double_sided {discard;}
    let mode=u32(view.scatter.y+0.5);
    // Keep an optically distinct iris substrate. The outer globe efficiently
    // describes the limbus and cornea but must not shade like pigmented stroma.
    var pigment_n=n;var iris_opacity=0.;
    // Diagnostic output never exposes any photographic base color/normal/specular
    // maps; only a MASK's alpha is needed to preserve the same visible geometry.
    if mode==9u {
        if map_mode>=2. && textureSampleGrad(base_color_tex,map_sampler,i.uv_mode.xy,ux,uy).a<map_mode-2. {discard;}
        let ref_area=abs(cross(ref_dx,ref_dy));let axis=ref_area/max(dot(ref_area,vec3<f32>(1.)),1e-10);
        let ink=grid_ink(i.reference,abs(ref_dx)+abs(ref_dy),axis);
        let technical_shade=0.46+0.42*max(dot(n,normalize(vec3<f32>(-0.5,0.65,0.65))),0.)+0.12*abs(n.z);
        let technical=mix(i.mat.xyz*technical_shade,vec3<f32>(0.025,0.047,0.07),0.66*ink);
        return GBuffer(vec4<f32>(technical,1.),vec4<f32>(0.));
    }
    if map_mode>0.5 {
        // glTF textures: hardware sRGB decode for base colour, data maps sampled linearly.
        var sample_uv=i.uv_mode.xy;
        // The glTF eye surface is continuous and convex. Refract the pigment lookup
        // through a separate analytic convex optical interface; don't shift specular catches.
        if optical_eye && view.display.x>0.5 && (mode==0u || mode==5u || mode==6u) {
            let center=vec2<f32>(select(.486,.514,raw_kind<9.5),.455);
            let radial=(sample_uv-center)/.235;
            let cap=max(0.,1.-dot(radial,radial));
            let iris_radius=length(radial);
            iris_opacity=1.-smoothstep(.88,1.02,iris_radius);
            // Counter the smooth convex globe over the iris aperture. Keep
            // this shallow concavity and scatter response off the clear cornea.
            let dish_slope=.0065*radial; // m per UV unit, bounded at limbus
            pigment_n=surface_gradient(n,dx,dy,dot(dish_slope,ux),dot(dish_slope,uy));
            let dh=-4.*.00095/.235*cap*radial;
            let cornea=surface_gradient(n,dx,dy,dot(dh,ux),dot(dh,uy));
            let t=refract(-v,cornea,1./1.376);
            let txy=(t-dot(t,n)*n)*(.00235*cap/max(.32,-dot(t,n)));
            let ax=dot(dx,dx);let ay=dot(dy,dy);let b=dot(dx,dy);let det=ax*ay-b*b;
            if det>1e-22 {
                let w=vec2<f32>(ay*dot(txy,dx)-b*dot(txy,dy),ax*dot(txy,dy)-b*dot(txy,dx))/det;
                sample_uv+=clamp(w.x*ux+w.y*uy,vec2<f32>(-.065),vec2<f32>(.065));
            }
            n=cornea;
        }
        let c=textureSampleGrad(base_color_tex,map_sampler,sample_uv,ux,uy);
        if map_mode>=2. && c.a<map_mode-2. {discard;}
        let mr=textureSampleGrad(mr_tex,map_sampler,i.uv_mode.xy,ux,uy);
        let sample_n=textureSampleGrad(normal_tex,map_sampler,i.uv_mode.xy,ux,uy).xyz*2.-1.;
        base=albedo*c.rgb;r=clamp(i.mat.w*mr.g,0.,1.);metal=clamp(i.props.y*mr.b,0.,1.);
        let local=normalize(vec3<f32>(sample_n.xy*i.uv_mode.w,max(sample_n.z,0.001)));
        if abs(i.uv_mode.w)>0.0001 {n=tangent_normal(n,local,dx,dy,ux,uy);}
    }
    base*=character_color; r=clamp(r+character_r,0.,1.);
    if view.scatter.w>0.5 {
        if character_skin {
            n=character_gradient(n,geom_n,dx,dy,dot(character_slope,ref_dx),dot(character_slope,ref_dy));
        } else if skin>0.5||lab_textile||character_knit {
            n=surface_gradient(n,dx,dy,hx,hy);
        }
    }
    // New layer is completely opt-in. Non-skin, signed contact/lab tags and
    // masks cleared by the material builder never execute it. The existing
    // master micro-normal control disables all new tint/roughness/detail.
    let regional_enabled=(abs(raw_kind-1.)<1e-4 || character_skin) && skin>0.5
        && view.scatter.w>0.5 && dot(i.regional_skin,vec3<f32>(1.))>0.;
    if regional_enabled {
        let regional=regional_skin_field(i.reference,pixel_m,i.regional_skin,ref_dx,ref_dy,dx,dy);
        base*=regional.tint; r=clamp(r+regional.roughness,0.,1.);
        n=character_gradient(n,geom_n,dx,dy,dot(regional.slope,ref_dx),dot(regional.slope,ref_dy));
    }
    var top_n=n;var top_r=r;
    if view.wet.x>0. && (skin>0.5 || cloth) {
        // Pore filling reduces diffuse return (achromatic change in *linear* radiance).
        base*=1.-.54*water.uptake-.034*water.film;
        r=mix(r,max(.37,r*.76),water.uptake);
        n=normalize(mix(n,geom_n,.32*water.uptake));
        top_r=clamp(view.wet.w+select(0.,.11,cloth),.04,.71);
        top_n=surface_gradient(normalize(mix(n,geom_n,.62)),dx,dy,dhx,dhy);
    }
    let f0=mix(vec3<f32>(select(view.base_reflectance.w,i.props.x,use_mat)),base,metal);
    var key_l=vec3<f32>(-0.45,0.70,0.83);var key_e=vec3<f32>(2.7,2.52,2.34);var fill_e=vec3<f32>(0.66,0.73,0.87);var rim_e=vec3<f32>(0.58,0.62,0.71);
    if view.display.x>.5 && view.scatter.z<.5 {key_l=vec3<f32>(-.64,.40,.85);}
    if view.scatter.z>0.5 && view.scatter.z<1.5 {key_l=vec3<f32>(-0.97,0.19,0.32);key_e=vec3<f32>(2.8,2.65,2.50);fill_e*=0.46;}
    if view.scatter.z>1.5 {key_l=vec3<f32>(-0.32,0.66,-0.65);key_e=vec3<f32>(2.8,2.55,2.32);fill_e*=0.75;rim_e*=0.35;}
    let key_dir=normalize(key_l);let visibility=key_visibility(i.world,geom_n,key_dir,dx,dy,!hair);
    let fill_dir=normalize(vec3<f32>(0.62,0.21,0.76));let rim_dir=normalize(vec3<f32>(0.31,0.53,-0.79));
    let fabric_strength=clamp(i.optical_quality.w,0.,1.);
    var fabric_tangent=FabricFrame(vec3<f32>(0.),false);
    if (abs(raw_kind-3.)<1e-4 || character_knit) && cloth && map_mode>.5
        && metal<.2 && fabric_strength>0. {
        fabric_tangent=fabric_frame(n,dx,dy,ux,uy);
    }
    var fiber=vec3<f32>(0.,1.,0.);var key:Lobes;var fill:Lobes;var rim:Lobes;
    if hair{
        fiber=strand_tangent(n,dx,dy,ux,uy);
        key=hair_light(n,fiber,v,key_dir,r,base,key_e,select(1.,0.42,kind>2.1));
        fill=hair_light(n,fiber,v,fill_dir,r,base,fill_e,select(1.,0.42,kind>2.1));
        rim=hair_light(n,fiber,v,rim_dir,r,base,rim_e,select(1.,0.42,kind>2.1));
    }else if fabric_tangent.valid && view.display.x<.5{
        key=directional_fabric_light(n,fabric_tangent.tangent,v,key_dir,r,base,f0,metal,key_e,.34,fabric_strength);
        fill=directional_fabric_light(n,fabric_tangent.tangent,v,fill_dir,r,base,f0,metal,fill_e,.42,fabric_strength);
        rim=directional_fabric_light(n,fabric_tangent.tangent,v,rim_dir,r,base,f0,metal,rim_e,.18,fabric_strength);
    }else{
        key=light(n,v,key_dir,r,base,f0,metal,key_e,0.34);
        fill=light(n,v,fill_dir,r,base,f0,metal,fill_e,0.42);
        rim=light(n,v,rim_dir,r,base,f0,metal,rim_e,0.18);
    }
    let hemi=base*(1.-metal)*mix(vec3<f32>(0.049,0.042,0.041),vec3<f32>(0.20,0.23,0.28),n.y*0.5+0.5);
    // Analytic studio reflection gradient (not environment ray tracing or an HDR map).
    let refl=reflect(-v,n);let strip=exp(-pow((refl.x+0.35)/0.38,4.0))*smoothstep(-0.4,0.45,refl.y);
    let env=metal*base*(vec3<f32>(0.13,0.16,0.21)+strip*vec3<f32>(1.4,1.35,1.24));
    let grazing=pow(1.-max(dot(n,v),0.),4.0);let sheen=base*(1.-metal)*(1.-skin)*0.14*grazing*select(1.,0.,hair);
    var dl=key.diff*visibility+fill.diff+rim.diff+hemi+sheen;var sl=key.spec*visibility+fill.spec+rim.spec+env;
    if view.display.x>.5 {
        var fresnel=f0;var rr=r;
        if optical_eye { fresnel=vec3<f32>(.02504); rr=.069; }
        if character_skin { fresnel=vec3<f32>(.028); }
        let irradiance=studio_diff(n,key_dir,visibility);
        let es=directional_fresnel(max(dot(n,v),.001),rr,fresnel);
        dl=base*(1.-metal)*(1.-es)*irradiance;
        if optical_eye && iris_opacity>.001 {
            // The source pigment, not a generated iris texture. Outer interface
            // and concave pigment receive the same calibrated studio separately.
            let transmitted=studio_diff(pigment_n,key_dir,visibility);
            dl=base*(1.-es)*mix(irradiance,transmitted,iris_opacity);
        }
        sl=studio_spec(n,v,rr,fresnel,key_dir,visibility);
        if fabric_tangent.valid {sl=directional_fabric_studio(n,fabric_tangent.tangent,v,rr,fresnel,key_dir,visibility,fabric_strength,sl);}
        if optical_eye {
            // Small studio card reflected in the cornea. Its center moves
            // with the reflected ray, independently of the pigment UV.
            let card=normalize(vec3<f32>(-.42,.36,.83));
            let delta=(refl-card)*vec3<f32>(6.2,9.,5.);
            let catchlight=exp(-dot(delta,delta));
            sl+=vec3<f32>(1.75,1.87,2.)*catchlight*(.48+.52*visibility);
        }
        if character_skin{
            // Two normalized oil/surface microfacet lobes over the donor diffuse layer,
            // not two independent layers each with the full dielectric energy.
            // Continuous chroma proxy for redder areas of the donor map.
            // A roughness bias only; no painted-in facial highlights.
            let red=smoothstep(.57,.78,(base.r-base.g)/max(base.r,.03));
            let r0=clamp(rr*.51,.145,.38)*(1.-.24*red);
            let r1=clamp(rr*1.05,.28,.89);
            let weight=.44+.26*red;
            sl=mix(studio_spec(n,v,r1,fresnel,key_dir,visibility),
                   studio_spec(n,v,r0,fresnel,key_dir,visibility),weight);
            let coupled=mix(directional_fresnel(max(dot(n,v),.001),r1,fresnel),
                            directional_fresnel(max(dot(n,v),.001),r0,fresnel),weight);
            dl=base*(1.-coupled)*irradiance*vec3<f32>(1.055,1.,.992);
            let edge=pow(1.-clamp(dot(n,v),0.,1.),2.)*max(dot(n,rim_dir),0.);
            sl+=vec3<f32>(.17,.25,.34)*edge;
            // Small opposite-side leakage. Shell is inferred from nearest key depth,
            // not a subject scan; reject near-coincident/implausibly thick blockers.
            let back=max(-dot(geom_n,key_dir),0.);
            if back>.08 && view.shadow.x>.5{
                let mm=key_shell_mm(i.world);
                let gate=smoothstep(.35,1.5,mm)*(1.-smoothstep(12.,18.,mm))*back;
                let transmit=exp(-mm/vec3<f32>(4.1,1.7,.83));
                let reverse=textureSampleLevel(key_irr,studio_sampler,key_probe_dir(-n,key_dir),0.).rgb;
                dl+=base*(1.-coupled)*gate*transmit*.34*reverse;
            }
        }
        if hair {
            // Keep fiber response anisotropic, not a second isotropic plastic clear coat.
            // Dominant fiber light lobes approximate explicit softboxes. Replace old
            // hemispherical ambient with the diffuse studio response.
            dl=key.diff*visibility+fill.diff+rim.diff+base*.42*textureSampleLevel(room_irr,studio_sampler,n,0.).rgb;
            let edge=pow(1.-clamp(abs(dot(n,v)),0.,1.),2.)*max(dot(n,rim_dir),0.);
            sl=1.38*(key.spec*visibility+fill.spec+rim.spec)+.16*sl+vec3<f32>(.055,.084,.12)*edge;
        }
    }
    let dry_spec=sl;
    if water.film>0. {
        let w=water.film;
        // IOR ~1.333: F0=((1.333-1)/(1.333+1))^2. Replace (do not add to) the old
        // substrate highlight on the coated area; keep all water specular out of SSS.
        let wf=vec3<f32>(.02037);
        let fview=.02037+.97963*pow(1.-clamp(dot(top_n,v),0.,1.),5.);
        let top_spec=light(top_n,v,key_dir,top_r,vec3<f32>(0.),wf,0.,key_e,.17).spec*visibility+
                     light(top_n,v,fill_dir,top_r,vec3<f32>(0.),wf,0.,fill_e,.31).spec+
                     light(top_n,v,rim_dir,top_r,vec3<f32>(0.),wf,0.,rim_e,.13).spec;
        let reflection=reflect(-v,top_n);
        let studio_bar=exp(-pow(abs((reflection.x+.35)/(.20+top_r*.6)),4.))*smoothstep(-.25,.58,reflection.y);
        let sky=mix(vec3<f32>(.065,.070,.080),vec3<f32>(.33,.39,.45),clamp(.5+.5*reflection.y,0.,1.));
        sl=mix(sl,sl*.11+top_spec+fview*(sky+studio_bar*vec3<f32>(1.8,1.71,1.57)),w);
        if view.display.x>.5 {
            // Water replaces substrate reflectance with IOR 1.333 at the wet interface.
            let p=studio_spec(top_n,v,top_r,wf,key_dir,visibility);
            sl=mix(dry_spec,p,w);
        }
        dl*=1.-w*fview;
        n=normalize(mix(n,top_n,w)); r=mix(r,top_r,w);
    }
    var debug=vec3<f32>(0.);
    switch mode {case 1u:{debug=base;}case 2u:{debug=vec3<f32>(r);}case 3u:{debug=vec3<f32>(metal);}case 4u:{debug=n*0.5+0.5;}case 5u:{debug=dl/(dl+1.);}case 6u:{debug=sl/(sl+1.);}case 7u:{debug=vec3<f32>(skin);}case 8u:{debug=i.mat.xyz;}case 10u:{debug=vec3<f32>(visibility);}case 11u:{debug=select(vec3<f32>(0.02),fiber*0.5+0.5,hair);}case 12u:{debug=vec3<f32>(water.film,water.uptake,clamp(water.height_m/.0014,0.,1.));}case 13u:{debug=i.mat.xyz;}default:{}}
    if mode!=0u{return GBuffer(vec4<f32>(debug,1.),vec4<f32>(0.));}
    // The profiled pass uses distance along the orthographic camera axis, not
    // distance to a point eye. Its alpha >1.2 encodes the radius and identifies
    // that depth convention; legacy/non-skin depths are never mixed with it.
    let sss_mask=clamp(i.optical_quality.xyz,vec3<f32>(0.),vec3<f32>(1.));
    let sss_total=dot(sss_mask,vec3<f32>(1.));
    if (abs(raw_kind-1.)<1e-4 || character_skin) && skin>0.5
        && view.scatter.x>.3 && sss_total>0. {
        let w=sss_mask/max(sss_total,1.);
        // Artistic lateral diffusion distances, not inferred tissue thickness.
        let radius=clamp(1.+dot(w,vec3<f32>(.30,-.10,-.32)),.68,1.30);
        let axial_depth=max(dot(view.eye_roughness.xyz-i.world,view.ortho_to_eye.xyz),0.);
        return GBuffer(vec4<f32>(dl,1.25+.125*radius),vec4<f32>(sl,axial_depth));
    }
    // Reserve 0.625 for fibers so the resolve can soften subpixel wisps.
    return GBuffer(vec4<f32>(dl,select(0.75+0.25*skin,.625,hair)),vec4<f32>(sl,length(view.eye_roughness.xyz-i.world)));
}
