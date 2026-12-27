# Elastic band experiment

The included engine contains a constrained elastic cuff/contact experiment for a neutral surface. This is a technical test of collision and deformation, not a medical model or instructions for applying a physical cuff to a person.

The reduced-order band and probe mechanics are covered by asset-independent CPU tests. The visual `band-*` and `probe-*` labs presently require a locally prepared neutral-model packet which is deliberately not distributed or enabled here. The public contribution target is to connect those mechanics to a neutral generic CC0 fixture, not to recover a missing private asset. The relevant integration is `rabbit-lab/src/elastic_band.rs` and `band_protocol.rs`, with mechanics in rabbit-body.

A useful contribution measures penetration, recovery, strain/contact pressure and deterministic time behavior against a simple reproducible fixture. Preserve quality and record actual p95 frame time; don't interpret simulation forces as measured human tissue properties. This draft does not claim that every optional local-model tool is available in the public scene.
