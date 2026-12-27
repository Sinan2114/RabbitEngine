# RabbitEngine contributor guidance

- This is an engine/research sandbox. Use explicit contracts, composition and clear ownership. Keep body and render dependency-independent; integrate through rabbit-lab.
- Metres, SI units, right-handed +Y up, CCW exterior triangles. Preserve topology/frame conventions and validate non-finite/out-of-range input. Do not copy per-vertex data across network boundaries.
- Keep numerical algorithms deterministic where possible; state assumptions and limitations. Do not describe a mechanics model as a clinical measurement or visual quality as parity with another renderer.
- Run fmt, locked release tests and strict Clippy. Add tests for invalid inputs and matched conditions. Report actual frame timing with backend, adapter, LOD, frame count and whether presentation/readback is included. Target 50 ms frame budget only where measured.
- Safety: use only explicitly licensed public assets, synthetic fixtures and acknowledged aggregate datasets. Don't include private models, photographs, tokens, pairing data, local user paths, builds or capture output. License data separately from code.
- Coordinate shared manifests, public interfaces, editor integration and release steps. Don't overwrite a running executable, perform destructive Git operations or publish without maintainer approval.
