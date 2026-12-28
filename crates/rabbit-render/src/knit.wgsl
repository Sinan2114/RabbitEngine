struct View { vp:mat4x4<f32>,eye_roughness:vec4<f32>,base_reflectance:vec4<f32>,scatter:vec4<f32>,light_vp:mat4x4<f32>,shadow:vec4<f32>,wet:vec4<f32>,wet_spot:vec4<f32>,display:vec4<f32>,ortho_to_eye:vec4<f32>,actor_placement:vec4<f32> }
@group(0) @binding(0) var<uniform> view:View;
@group(0) @binding(1) var<uniform> control:vec4<f32>;
struct V { @builtin(position) clip:vec4<f32>, @location(0) n:vec3<f32>, @location(1) m:vec4<f32>, @location(2) run:f32, @location(3) saturation:f32, @location(4) strain:f32 }
@vertex fn vs(@location(0) pos:vec3<f32>,@location(1) n:vec3<f32>,@location(2) m:vec4<f32>,@location(3) run:f32,@location(4) saturation:f32,@location(5) strain:f32)->V {
    // Mounted and isolated knit share the opaque view uniform. The isolated
    // fixture renders identity, preserving its original bit-exact path.
    let a=view.actor_placement;
    var wp=pos;var wn=n;
    if any(a!=vec4<f32>(0.,0.,0.,1.)) {
        wp=vec3<f32>(a.w*pos.x+a.z*pos.z+a.x,pos.y,-a.z*pos.x+a.w*pos.z+a.y);
        wn=vec3<f32>(a.w*n.x+a.z*n.z,n.y,-a.z*n.x+a.w*n.z);
    }
    return V(view.vp*vec4<f32>(wp,1.),wn,m,run,saturation,strain);
}
fn wave(x:f32)->f32{
    return cos(6.283185*x)*(1.-smoothstep(.20,.60,fwidth(x)));
}
// A small droplet in material space, with a reflective cap, a dark
// meniscus and a trail that fades out behind the moving contact patch.
fn bead(uv:vec2<f32>, origin:vec2<f32>, radius:f32, color:vec4<f32>)->vec4<f32>{
    let delta=uv-origin;
    let d=vec2<f32>(delta.x+.00065*sin(175.*uv.y),delta.y);
    let y=d.y/(radius*1.40);
    let p=vec2<f32>(d.x/radius*(1.+.22*clamp(y,-1.,1.)),y);
    let trail=(1.-smoothstep(.11,.42,abs(p.x)))*smoothstep(0.,1.4,p.y)*(1.-smoothstep(.01,.067,d.y));
    let wet=color.rgb*(1.-trail*.55)+vec3<f32>(.024)*trail;
    let r=length(p);
    let cover=1.-smoothstep(.9,1.08,r);
    let cap=normalize(vec3<f32>(p,sqrt(max(.0,1.-r*r))));
    let glint=pow(max(0.,dot(cap,normalize(vec3<f32>(-.42,.55,.72)))),85.);
    let caustic=exp(-105.*pow(abs(r-.73),2.))*smoothstep(.12,.78,-p.y+.26*p.x);
    let rim=smoothstep(.84,1.,r)*(.35+.65*max(p.x,0.));
    let c=wet*(1.25-.96*smoothstep(.47,.86,r))+vec3<f32>(.80,.92,1.)*(glint*2.7+caustic*.43+.37*rim);
    let opacity=mix(.33,.86,smoothstep(.45,.86,r))+glint+caustic*.4;
    return vec4<f32>(mix(wet,c,cover),mix(color.a+.1*trail,min(1.,opacity),cover));
}
@fragment fn fs(i:V,@builtin(front_facing) front:bool)->@location(0) vec4<f32>{
    let n=normalize(i.n)*select(-1.,1.,front);
    let v=view.ortho_to_eye.xyz;
    let facing=clamp(dot(n,v),0.,1.);
    let uv=vec2<f32>((i.m.x-.5)*.30,i.m.y);
    let hem=min(uv.y,i.m.w-uv.y);
    let band=1.-smoothstep(.0175,.0185,hem);
    let stripe=1.-smoothstep(.00045,.001,abs(hem-.014));
    let warp=i.m.x*184.;
    let weft=uv.y*830.;
    let a=wave(weft);
    let b=wave(warp+.18*a);
    let rib=wave(i.m.x*104.);
    let thread=mix(.21*b+.115*a+.09*a*b,.10*rib,band);
    let ivory=control.y;
    let density=control.x*mix(1.,1.95,band)*(1.+thread-.40*stripe);
    let alpha=1.-exp(-density/(max(.18,pow(facing,.68))*max(.84,i.m.z)));
    let l=normalize(vec3<f32>(-.58,.66,.48));
    let diffuse=.32+.68*max(0.,dot(n,l));
    let base=mix(vec3<f32>(.014,.011,.021),vec3<f32>(.88,.79,.69),ivory);
    let h=normalize(l+v);
    let halfXZ=normalize(vec3<f32>(h.x,0.,h.z));
    let shine=pow(max(0.,dot(n,halfXZ)),38.)*.54+pow(max(0.,dot(n,h)),22.);
    let rim=pow(1.-facing,3.)*smoothstep(-.4,.95,n.x);
    let fuzz=(.012+.28*shine+.73*rim)*(.55+thread)*(1.-.46*band);
    let col=base*diffuse*(1.+thread)+mix(vec3<f32>(.85,.85,1.),vec3<f32>(.36,.74,1.),rim)*fuzz;
    var out=vec4<f32>(col,alpha);
    // Mounted mode uses only actual water stored on the garment. The
    // standalone legacy demo retains its decorative bead for compatibility.
    if control.z>1.5 {
        let saturation=clamp(i.saturation,0.,1.);
        let damp=smoothstep(.02,.90,saturation);
        // Dye-free wet textile: darker diffuse, reduced dry fuzz and a
        // narrow film highlight on the damp portion only.
        let film=pow(max(0.,dot(n,h)),mix(24.,85.,damp));
        let wet_col=out.rgb*(1.-.33*damp)+vec3<f32>(.25,.28,.31)*film*damp*.42;
        out=vec4<f32>(wet_col,mix(out.a,min(.98,out.a+.14*damp),damp));
        if control.w < -1.5 {
            let heat=mix(vec3<f32>(.08,.27,.39),vec3<f32>(.15,.88,1.),sqrt(saturation));
            out=vec4<f32>(heat,.95);
        } else if control.w < -0.5 {
            let t=clamp(i.strain/.35,0.,1.);
            let heat=mix(vec3<f32>(.08,.55,.31),vec3<f32>(1.,.24,.08),t);
            out=vec4<f32>(heat,.95);
        }
    } else if control.z>0. {
        out=bead(uv,vec2<f32>(-.012,control.w),.0035,out);
        out=bead(uv,vec2<f32>(-.008,control.w+.014),.0014,out);
        out=bead(uv,vec2<f32>(.018,.034+.8*control.w),.0023,out);
    }
    let rimAA=max(.009,fwidth(i.run));
    if i.run<1.42 {
        let edge=i.run+.033*sin(weft*1.6)+.016*a+.026*b;
        let threads=pow(max(0.,a),6.)*smoothstep(.59,.96,edge);
        let fibers=max(threads,smoothstep(.94-rimAA,1.04+rimAA,edge));
        let roll=1.-smoothstep(.95,1.38,edge);
        out=vec4<f32>(mix(out.rgb,base*(.44+thread)+.26*fuzz,roll),mix(out.a,.97,roll)*fibers);
    }
    return out;
}
