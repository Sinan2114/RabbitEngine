// Bounded 2-D screen-space approximation, not volumetric transport.
// Reject background and depth discontinuities. Diffuse radiance only; specular remains sharp.
struct View { vp:mat4x4<f32>,eye_roughness:vec4<f32>,base_reflectance:vec4<f32>,scatter:vec4<f32>,light_vp:mat4x4<f32>,shadow:vec4<f32>,wet:vec4<f32>,wet_spot:vec4<f32>,display:vec4<f32>,ortho_to_eye:vec4<f32> }
@group(0) @binding(0) var diffuse:texture_2d<f32>;
@group(0) @binding(1) var spec:texture_2d<f32>;
@group(0) @binding(2) var<uniform> view:View;
@vertex fn vs(@builtin(vertex_index) i:u32)->@builtin(position) vec4<f32>{
    var pts=array<vec2<f32>,3>(vec2<f32>(-1.,-1.),vec2<f32>(3.,-1.),vec2<f32>(-1.,3.));return vec4<f32>(pts[i],0.,1.);
}
@fragment fn fs(@builtin(position) pos:vec4<f32>)->@location(0) vec4<f32>{
    let p=vec2<i32>(pos.xy);let center=textureLoad(diffuse,p,0);let probe=textureLoad(spec,p,0);
    if center.a<0.5{return vec4<f32>(0.026,0.035,0.048,0.);}
    if view.scatter.y>0.5{return vec4<f32>(center.rgb,1.);}
    var sum=center.rgb;var total=vec3<f32>(1.);
    let px_mm=view.scatter.x;let limit=vec2<i32>(textureDimensions(diffuse))-1;
    // 12 actual neighbours. Colour-dependent variance (red spreads farther).
    // Physical radii are art parameters in mm, not an estimate of this subject's tissue.
    let offsets=array<vec2<f32>,12>(
       vec2<f32>(1.,0.),vec2<f32>(0.,1.),vec2<f32>(-1.,0.),vec2<f32>(0.,-1.),
       vec2<f32>(1.,1.),vec2<f32>(-1.,1.),vec2<f32>(-1.,-1.),vec2<f32>(1.,-1.),
       vec2<f32>(2.6,0.),vec2<f32>(0.,2.6),vec2<f32>(-2.6,0.),vec2<f32>(0.,-2.6));
    var axis=offsets;
    if view.display.x>.5 {
        var soft=center.rgb;
        if px_mm>.3 && center.a>.99 {
            // Integrated radial mass of normalized two-exponential diffusion.
            // 3 annular strata + center, redistributed over 4 directions/ring.
            // Distances in mm; the bounded tail is renormalized after bilateral gating.
            let d=vec3<f32>(.87,.36,.19);
            var radius=array<f32,4>(.38,1.12,2.65,6.);
            var sample_r=array<f32,3>(.71,1.74,3.98);
            var cdf=vec3<f32>(1.)-.25*exp(-radius[0]/d)-.75*exp(-radius[0]/(3.*d));
            var weights=cdf;var gathered=cdf*center.rgb;
            for(var ring=0u;ring<3u;ring++){
                let rc=radius[ring+1u];let next=vec3<f32>(1.)-.25*exp(-rc/d)-.75*exp(-rc/(3.*d));
                let w=(next-cdf)*.25;cdf=next;
                for(var j=0u;j<4u;j++){
                    var t=axis[j];if ring==1u {t=normalize(axis[4u+j]);}
                    let q=clamp(p+vec2<i32>(round(t*sample_r[ring]*px_mm)),vec2<i32>(0),limit);
                    let h=textureLoad(diffuse,q,0);let z=textureLoad(spec,q,0).w;
                    let g=select(0.,1.,h.a>.99)*(1.-smoothstep(.0012,.0045,abs(z-probe.w)));
                    gathered+=w*g*h.rgb;weights+=w*g;
                }
            }
            soft=gathered/max(weights,vec3<f32>(.0001));
        }
        let x=max((soft+probe.rgb)*view.display.y,vec3<f32>(0.));
        // Original neutral-display transform: linear toes/shadows; smooth luminance-
        // preserving shoulder above the knee, progressive highlight desaturation.
        let peak=max(x.r,max(x.g,x.b)); let knee=.76;
        if peak<=knee {return vec4<f32>(x,1.);}
        let white=1.-(1.-knee)*(1.-knee)/(peak+1.-2.*knee);
        let c=x*(white/max(peak,1e-7));
        let sat=1.-1./(1.+.22*(peak-white));
        return vec4<f32>(mix(c,vec3<f32>(white),sat),1.);
    }
    if px_mm>0.3 && center.a>0.99 {
        for(var i=0u;i<12u;i++){
            let delta=vec2<i32>(round(axis[i]*px_mm));let neighbor_px=clamp(p+delta,vec2<i32>(0),limit);
            let d=textureLoad(diffuse,neighbor_px,0);let z=textureLoad(spec,neighbor_px,0).w;
            let mm=vec2<f32>(delta)/px_mm;let r2=dot(mm,mm);
            let gate=(1.-smoothstep(0.002,0.007,abs(z-probe.w)))*select(0.,1.,d.a>0.99);
            let weight=exp(-0.5*r2/vec3<f32>(2.25,0.49,0.16))*gate;
            sum+=weight*d.rgb;total+=weight;
        }
    }
    let radiance=(sum/total+probe.rgb)*view.display.y;
    return vec4<f32>(radiance/(1.+radiance),1.);
}
