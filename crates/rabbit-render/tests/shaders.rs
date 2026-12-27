#[test]
fn material_shaders_parse_and_validate_without_a_gpu() {
    for (name, source) in [
        ("surface", include_str!("../src/surface.wgsl")),
        ("diffusion", include_str!("../src/diffusion.wgsl")),
        ("shadow", include_str!("../src/shadow.wgsl")),
    ] {
        let module = naga::front::wgsl::parse_str(source)
            .unwrap_or_else(|e| panic!("{name}: {}", e.emit_to_string(source)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .unwrap_or_else(|e| panic!("{name}: {e:#?}"));
    }
}
