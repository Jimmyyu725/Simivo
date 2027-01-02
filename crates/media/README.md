# `simivo-media` — Generic Deterministic Asset, Animation, and Audio Core (API v1)

Pure-simulation, headless-safe media subsystem for Simivo (`#![forbid(unsafe_code)]`,
no window/GPU/audio-hardware requirement, no wall-clock reads, no game-specific rules).
Bevy hosts reuse the single embedded `vendor/bevy` (`bevy_asset`) via `simivo-bevy::media`.

## Contract (`MEDIA_API_VERSION = 1`)

- **Crate**: `simivo-media` (`crates/media`, depends only on `std` + `serde`, zero `simivo-core` / Bevy / GPU / OS audio deps).
- **Modules**:
  1. `asset`: Generational `AssetId` / typed `AssetHandle<T>`, sandboxed `validate_asset_key` (rejects `..`, absolute paths, backslashes, control chars, oversize), `AssetStore<T>` with keyed deduplication, refcounting, bounded async background loading (`load_async`) committed deterministically at tick boundaries (`poll_completions`), explicit synchronous/async `reload` with monotonic `version` + `AssetEvent::Reloaded`, error states (`NotFound`, `PathTraversal`, `Oversized`, `InvalidFormat`, `TypeMismatch`, `Cancelled`), unloading, late completion discard, and stale-handle rejection.
  2. `animation`: Validated `AnimationClip` (`Step`/`Linear`/`SmoothStep` curves + sorted `AnimationMarker` events), serializable `AnimationMixer` with play/crossfade blending (`Override`/`Additive`), pause/resume, variable speed (`0.0..=16.0`), deterministic fixed-step microsecond accumulation (`advance`), unloaded-clip retirement, and zero duplicate events on pause or wrap boundaries.
  3. `audio`: Pure-Rust PCM/WAV codec + procedural tone synthesis (`AudioClip`), serializable `AudioMixer` with bus groups (`AudioBusId`, `BusConfig`), master/bus gain & mute, voice & bus fade-in/fade-out, stop-voice/stop-bus/stop-all, per-key duplicate cooldown suppression, voice-cap priority stealing, offline PCM soft-mix (`render_pcm_step`), explicit 4-layer status accounting (`event_triggered` / `scheduled_voice` / `rendered_pcm_frames` / `device_output_voices`), unloaded-clip retirement, and graceful zero-device degradation (`NullAudioBackend` + `RecordingAudioBackend`).
  4. `runtime`: Unified `MediaRuntime` facade coordinating asset stores, animation mixer, audio mixer, generation resets, and deterministic digests.
