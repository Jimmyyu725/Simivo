# simivo-media

Use `simivo::media` to manage assets, blend animation and mix sound without
a window, GPU or audio device. The [crate](Cargo.toml) uses `std` and `serde`.
The [Bevy adapter](../bevy/src/media.rs) is optional and lives in `simivo-bevy`.

## One update

Call [`MediaRuntime::step`](src/runtime.rs) with the step duration in milliseconds,
the simulation tick, a completion budget per asset store and an audio backend.
It collects asset events, advances animation and audio, then returns the sampled
properties and events. The host controls the step length; the shared scenes use
20 ms. On a scene change, `reset_generation` clears playback state and lets
the host decide whether to unload assets.

| Module | Responsibility |
| --- | --- |
| [`asset`](src/asset.rs) | Validate asset keys, deduplicate requests, count references and reject stale handles. Call `reload` or `reload_async` to replace an asset. This is not a file watcher. |
| [`animation`](src/animation.rs) | Sample step, linear or smooth-step curves, blend clips and emit marker events. The mixer state is serializable. |
| [`audio`](src/audio.rs) | Load WAV data or synthesize tones, group voices into buses, apply gain and fades, and mix PCM with `render_pcm_step`. |

`poll_completions` sorts the batch it receives. It cannot predict which
background jobs will finish on a particular tick. Keep simulation decisions
independent of asset arrival times or record the activation tick explicitly.

## What the counters mean

An event (`event_triggered`) may be suppressed before it schedules a voice
(`scheduled_voice`). Offline PCM frames (`rendered_pcm_frames`) are not
device output (`device_output_voices`). `NullAudioBackend` needs no device,
and `RecordingAudioBackend` is a test double. Neither proves audible playback.

The [Mac Playground](../playground/README.md) sends cues to a
[Swift client](../playground/mac/MediaAudio.swift), which synthesizes and plays
them with AVAudioEngine. The client does not stream the Rust mixer’s PCM buffer.

## Examples

Run [evacuation feedback](examples/evacuation_feedback.rs) or
[battle feedback](examples/battle_feedback.rs) from the workspace root:

```sh
cargo run --locked -p simivo-media --example evacuation_feedback
cargo run --locked -p simivo-media --example battle_feedback
```
