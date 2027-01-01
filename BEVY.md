[Back to README](README.md)

# Embedded Bevy in Simivo

## Provenance and Scope

Simivo builds directly from [vendor/bevy](vendor/bevy) without Git submodules, build-time download scripts, or machine-specific Bevy paths. Upstream crates keep their original package names so proc-macro dependency resolution remains intact. Simivo and Bevy remain two separate Cargo workspaces while sharing a single set of ECS runtime types.

| Item | Source |
| --- | --- |
| Official baseline | [bevyengine/bevy · dcba428](https://github.com/bevyengine/bevy/tree/dcba42879860faf8513a4b53c1cc2b8b04567c04) |
| Imported snapshot | [Jimmyyu725/bevy · cc5d64a](https://github.com/Jimmyyu725/bevy/tree/cc5d64a2ce2523dcaceb3f7eccd975fe716bc254), matching the revision previously pinned by Simivo |
| Diff against official baseline | [Camera precision, screenshot row alignment, GPU timing, and cascaded shadow caching](https://github.com/bevyengine/bevy/compare/dcba42879860faf8513a4b53c1cc2b8b04567c04...Jimmyyu725:cc5d64a2ce2523dcaceb3f7eccd975fe716bc254) |
| Optional mesh tangent algorithm | [bevy_mikktspace 1.0.0](https://crates.io/crates/bevy_mikktspace/1.0.0), archive SHA-256 `bff34eb29ff4b8a8688bc7299f14fb6b597461ca80fec03ed7d22939ab33e48f` |

The embedded tree includes the Bevy 0.20.0-dev umbrella crate, 67 direct crate directories, nested proc-macro crates, shaders, runtime lookup tables, and fonts. This describes the available source tree; actual compilation scope is controlled by Cargo feature flags. Upstream Git history, CI workflows, root examples, demo asset repositories, benchmarks, and any game projects are not included.

## Changes Relative to the Imported Snapshot

- Retained `src/`, `crates/`, `constants/`, `docs/cargo_features.md`, README, licenses, and formatting configs. Excluded three `compile_fail` directories, `bevy_ecs/fuzz`, and `bevy_color/crates/gen_tests`; kept examples declared by individual engine crates. For links in the upstream README pointing to omitted files, refer to the imported snapshot.
- Trimmed dev-dependencies, root examples, tooling, and release metadata from the [Bevy workspace manifest](vendor/bevy/Cargo.toml), and disabled publishing on the umbrella crate. Preserved runtime features and upstream lint rules. Added an empty event config for the optional WebAssembly CI test plugin.
- Repointed the optional tangent dependency of [bevy_mesh](vendor/bevy/crates/bevy_mesh/Cargo.toml) to the vendored [bevy_mikktspace](vendor/bevy/third_party/bevy_mikktspace), keeping the library, cube example, original attribution, and license while removing standalone test and benchmark dependencies.
- Simivo's own [workspace manifest](Cargo.toml) references nine Bevy crates via relative paths. General third-party dependencies (such as `wgpu`, `glam`, and `rayon`) are still resolved from crates.io and require internet access when not already cached.

## Host Integration

If you need terrain but do not own a Bevy app, use [PlanetRuntime](docs/ADAPTER.md)
through `simivo::prelude`. It owns the ECS, asset storage and streaming plugin internally.

If you need direct access to the underlying engine, import `app`, `ecs`, `asset`, `math`, `mesh`, `camera`, and `transform` directly from `simivo::bevy`. Enabling the `render` feature also exposes `light`, `render`, and the graphics helpers. See the [single-dependency example](examples/embedded.rs).

When your host needs Bevy derive macros, the full `bevy` umbrella crate, or additional components, declare both dependencies from the same Simivo repository. Below is a minimal headless configuration:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }
bevy = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false, features = ["std"] }
```

When pinning a commit, both entries must specify the exact same `rev`. When using local paths, point `simivo` to the Simivo root directory and `bevy` to `vendor/bevy` under that root. Do not mix Bevy crates from another Git repository or crates.io in the same application, or identically named types such as `App`, `Plugin`, and `Component` may fail to unify.

### Integrating `PlanetLodPlugin` and `RenderHost`

1. Add `PlanetLodPlugin` after `TaskPoolPlugin`, `AssetPlugin`, and `MeshPlugin`, passing a `Globe`, a surface implementing `Relief`, and a `rayon::ThreadPool` (see [minimal setup](crates/bevy/examples/support/mod.rs)).
2. Update the `PlanetView` resource before the `PlanetStreaming` system set. Positions are in metres, planet north is `+Z`, and Bevy's camera looks along local `-Z`. Build it with `PlanetView::from_view` using the camera view, local origin, and predicted displacement.
3. Attach materials to newly spawned `PlanetTile` entities after `PlanetStreaming`. Zero-sized viewports pause streaming, and removing `PlanetView` despawns visible tiles. The plugin currently targets one planet and one viewpoint.
4. Hosts that already own a `wgpu` device can enable the `render` feature and use `RenderHost` ([graph.rs](crates/bevy/src/graph.rs)) to drive `prepare`, `draw`, `composite`, and `submitted` callbacks while keeping window and presentation ownership. Pixel readback ([gpu.rs](crates/bevy/src/gpu.rs)) blocks the calling thread and should be reserved for offline capture.

## Updating and Verification

Before updating the embedded source, review upstream commits, the four local adjustments above, and the provenance of any newly added assets; verify that no external Bevy dependency paths were introduced; then synchronize the vendored sources and manifests. Do not merge Bevy's Git history directly into the Simivo repository root.

```sh
cargo fetch --locked
python3 tools/check_bevy.py
cargo run --frozen --example embedded
cargo run --frozen -p simivo-bevy --example flyby
cargo test --frozen --workspace --all-features --all-targets
```

The verification script requires Python 3.11+ and inspects manifests across all targets and optional dependencies, cross-checking Cargo's resolved dependency graph on the current host. It does not replace platform-specific build and runtime tests.

The [orbital reference dataset](crates/orbit/tests/truth.txt) is generated by an [independent high-precision solver](crates/orbit/tests/truth.py). On machines with a working graphics adapter, run the additional GPU tests:

```sh
cargo test --locked -p simivo-gpu --test readback -- --ignored --nocapture
cargo test --locked -p simivo-bevy --features render --test device --test graph -- --ignored --nocapture
```

## Licenses and Attributions

Upstream [MIT](vendor/bevy/LICENSE-MIT), [Apache-2.0](vendor/bevy/LICENSE-APACHE), [CREDITS](vendor/bevy/CREDITS.md), per-crate notices, and source file headers are preserved; see also [supplemental third-party notices](vendor/bevy/THIRD_PARTY_NOTICES.txt). Simivo is not an official Bevy distribution.

- The mesh tangent module carries an additional [Zlib notice](vendor/bevy/third_party/bevy_mikktspace/src/mikktspace.rs) and [license agreement](vendor/bevy/third_party/bevy_mikktspace/README.md#license-agreement).
- For bundled fonts, see the [FiraMono license](vendor/bevy/assets/fonts/FiraMono-LICENSE) and the [Feathers font directory](vendor/bevy/crates/bevy_feathers/src/assets/fonts); for icons, see [Inspector credits](vendor/bevy/crates/bevy_inspector/src/assets/icons/CREDITS.md).
- Tonemapping LUT data follows the [upstream conversion notes](vendor/bevy/crates/bevy_core_pipeline/src/tonemapping/luts/info.txt). PBR lookup tables retain their original files; see the [STBN introduction commit](https://github.com/bevyengine/bevy/commit/7b866ee4c31f54ae2dfcd510a83b6e03825ba91a) and [LTC / DFG provenance](vendor/bevy/crates/bevy_pbr/src/lib.rs).
