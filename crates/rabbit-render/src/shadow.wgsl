// Depth-only caster: identical current geometry; honor glTF alpha MASK coverage.
struct View { vp:mat4x4<f32>,eye_roughness:vec4<f32>,base_reflectance:vec4<f32>,scatter:vec4<f32>,light_vp:mat4x4<f32>,shadow:vec4<f32>,wet:vec4<f32>,wet_spot:vec4<f32>,display:vec4<f32>,ortho_to_eye:vec4<f32>,actor_placement:vec4<f32> }
@group(0) @binding(0) var<uniform> view:View;
@group(1) @binding(0) var base_color_tex:texture_2d<f32>;
@group(1) @binding(3) var map_sampler:sampler;
struct V { @builtin(position) clip:vec4<f32>, @location(0) uv_mode:vec4<f32> }
@vertex fn vs_main(@location(0) p:vec3<f32>,@location(5) uv_mode:vec4<f32>,@builtin(instance_index) instance:u32)->V {
    var wp=p;
    if instance==1u {
        let a=view.actor_placement;
        wp=vec3<f32>(a.w*p.x+a.z*p.z+a.x,p.y,-a.z*p.x+a.w*p.z+a.y);
    }
    var o:V;o.clip=view.light_vp*vec4<f32>(wp,1.);o.uv_mode=uv_mode;return o;
}
@fragment fn fs_main(i:V) {
    let uv=i.uv_mode.xy;
    let ux=dpdx(uv);let uy=dpdy(uv);
    let double_sided=i.uv_mode.z>4.;
    let mode=i.uv_mode.z-select(0.,4.,double_sided);
    if mode>=2. {
        if textureSampleGrad(base_color_tex,map_sampler,uv,ux,uy).a < mode-2. {discard;}
    }
}
