//! Round 8 independent black-box and adversarial verification suite for `simivo-media`.
//!
//! Uses only the frozen public API exported from `simivo_media::*` (API v1) across
//! generational asset lifecycle, fixed-step animation blending and events, grouped
//! headless-safe audio mixing with 4-layer playback-claim honesty, unified `MediaRuntime`,
//! and two genuinely distinct gameplay harnesses sharing the exact same public API.

#![forbid(unsafe_code)]

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::thread;
use std::time::Duration;

use simivo_media::animation::{
    AnimInstanceId, AnimPlayConfig, AnimPlaybackState, AnimationClip, AnimationCurve, AnimationEventFired,
    AnimationMarker, AnimationMixer, BlendMode, Interpolation, Keyframe, PropertyTarget, RepeatMode,
};
use simivo_media::asset::{
    AssetError, AssetEvent, AssetHandle, AssetId, AssetKind, AssetStats, AssetStore, LoadState, validate_asset_key,
};
use simivo_media::audio::{
    AudioBackend, AudioBusId, AudioClip, AudioDecision, AudioEvent, AudioMixer, AudioPlayParams, AudioStatus,
    BusConfig, NullAudioBackend, RecordedBackendOp, RecordingAudioBackend, StopReason, VoiceId,
};
use simivo_media::runtime::{
    MediaRuntime, MediaStepOutput, ProceduralToneSpec, build_procedural_wav, build_pulse_clip,
};
use simivo_media::{Hasher64, MAX_ASSET_KEY_LEN, MAX_WAV_BYTES, MEDIA_API_VERSION, MediaError};

const STEP_MS: u32 = 20;
const EPS: f32 = 1e-5;
const SAMPLE_RATE: u32 = 16_000;
const FRAMES_PER_STEP: usize = (SAMPLE_RATE as usize * STEP_MS as usize) / 1_000;

// ============================================================================
// Shared Black-Box Helpers
// ============================================================================

fn assert_approx(actual: f32, expected: f32, tol: f32, label: &str) {
    assert!(actual.is_finite(), "{label}: expected finite value near {expected}, got {actual}");
    let diff = (actual - expected).abs();
    assert!(diff <= tol, "{label}: expected {expected} +/- {tol}, got {actual} (diff = {diff})");
}

fn assert_maps_bit_equal(
    actual: &BTreeMap<PropertyTarget, f32>,
    expected: &BTreeMap<PropertyTarget, f32>,
    label: &str,
) {
    assert_eq!(actual.len(), expected.len(), "{label}: sampled property count mismatch");
    for (target, expected_val) in expected {
        let actual_val = actual.get(target).copied().unwrap_or_else(|| panic!("{label}: missing target {target:?}"));
        let a_canon = if actual_val == 0.0 { 0.0_f32 } else { actual_val };
        let e_canon = if *expected_val == 0.0 { 0.0_f32 } else { *expected_val };
        assert_eq!(
            a_canon.to_bits(),
            e_canon.to_bits(),
            "{label}: target {target:?} bit mismatch (actual={actual_val}, expected={expected_val})"
        );
    }
}

fn assert_stale_or_unloaded<T: std::fmt::Debug>(result: Result<T, MediaError>, label: &str) {
    match result {
        Err(MediaError::StaleHandle | MediaError::AlreadyUnloaded) => {}
        other => panic!("{label}: expected StaleHandle or AlreadyUnloaded, got {other:?}"),
    }
}

fn assert_invalid_key_err<T: std::fmt::Debug>(result: Result<T, MediaError>, label: &str) {
    match result {
        Err(
            MediaError::InvalidKey | MediaError::AssetFailed(AssetError::PathTraversal | AssetError::Oversized { .. }),
        ) => {}
        other => panic!("{label}: expected key-validation error, got {other:?}"),
    }
}

fn assert_wav_decode_err(result: Result<AudioClip, AssetError>, label: &str) {
    match result {
        Err(AssetError::InvalidFormat | AssetError::DecodeError) => {}
        other => panic!("{label}: expected InvalidFormat or DecodeError, got {other:?}"),
    }
}

fn store_bytes_digest(store: &AssetStore<Vec<u8>>) -> u64 {
    store.digest_with(|h, payload| h.mix_bytes(payload))
}

fn poll_until_count<T: Send + 'static>(
    store: &mut AssetStore<T>,
    min_events: usize,
    max_per_poll: usize,
) -> Vec<AssetEvent> {
    let mut collected = Vec::new();
    for _ in 0..1_000 {
        let mut batch = store.poll_completions(max_per_poll);
        collected.append(&mut batch);
        if collected.len() >= min_events {
            break;
        }
        thread::sleep(Duration::from_millis(2));
    }
    collected
}

fn make_raw_wav(
    format_tag: u16,
    channels: u16,
    sample_rate: u32,
    bits_per_sample: u16,
    declared_data_len: u32,
    data_bytes: &[u8],
) -> Vec<u8> {
    let block_align = channels.saturating_mul(bits_per_sample / 8);
    let byte_rate = sample_rate.saturating_mul(u32::from(block_align));
    let riff_size = 36_u32.saturating_add(declared_data_len);
    let mut out = Vec::with_capacity(44 + data_bytes.len());
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&riff_size.to_le_bytes());
    out.extend_from_slice(b"WAVE");
    out.extend_from_slice(b"fmt ");
    out.extend_from_slice(&16_u32.to_le_bytes());
    out.extend_from_slice(&format_tag.to_le_bytes());
    out.extend_from_slice(&channels.to_le_bytes());
    out.extend_from_slice(&sample_rate.to_le_bytes());
    out.extend_from_slice(&byte_rate.to_le_bytes());
    out.extend_from_slice(&block_align.to_le_bytes());
    out.extend_from_slice(&bits_per_sample.to_le_bytes());
    out.extend_from_slice(b"data");
    out.extend_from_slice(&declared_data_len.to_le_bytes());
    out.extend_from_slice(data_bytes);
    out
}

fn make_constant_clip(name: &str, target: PropertyTarget, duration_ms: u32, value: f32) -> AnimationClip {
    AnimationClip {
        name: name.into(),
        duration_ms,
        curves: vec![AnimationCurve {
            target,
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value }, Keyframe { time_ms: duration_ms, value }],
        }],
        markers: Vec::new(),
    }
}

fn make_ramp_clip(
    name: &str,
    target: PropertyTarget,
    duration_ms: u32,
    start_val: f32,
    end_val: f32,
    interpolation: Interpolation,
) -> AnimationClip {
    AnimationClip {
        name: name.into(),
        duration_ms,
        curves: vec![AnimationCurve {
            target,
            interpolation,
            keyframes: vec![
                Keyframe { time_ms: 0, value: start_val },
                Keyframe { time_ms: duration_ms, value: end_val },
            ],
        }],
        markers: Vec::new(),
    }
}

fn pcm_peak(samples: &[i16]) -> u16 {
    samples.iter().map(|&s| s.unsigned_abs()).max().unwrap_or(0)
}

fn extract_voice(decision: AudioDecision, label: &str) -> VoiceId {
    match decision {
        AudioDecision::Played(voice) => voice,
        other => panic!("{label}: expected AudioDecision::Played, got {other:?}"),
    }
}

// ============================================================================
// 1. Core Constants, Hasher64 & Asset Lifecycle
// ============================================================================

#[test]
fn core_constants_handles_and_hasher64_canonical_determinism() {
    assert_eq!(MEDIA_API_VERSION, 1);
    assert_eq!(MAX_WAV_BYTES, 16 * 1024 * 1024);
    assert_eq!(MAX_ASSET_KEY_LEN, 256);

    let id = AssetId::from_parts(7, 42);
    assert_eq!(id.generation(), 7);
    assert_eq!(id.slot(), 42);
    assert_eq!(id.raw(), (7_u64 << 32) | 42_u64);

    let handle: AssetHandle<Vec<u8>> = AssetHandle::from_id(id);
    assert_eq!(handle.id(), id);
    assert_eq!(handle.generation(), 7);
    assert_eq!(handle.slot(), 42);

    let handle_b: AssetHandle<Vec<u8>> = AssetHandle::from_id(AssetId::from_parts(8, 1));
    assert!(handle < handle_b);

    let kinds = [
        AssetKind::AudioClip,
        AssetKind::AnimationClip,
        AssetKind::SpriteSheet,
        AssetKind::RawBytes,
        AssetKind::Custom(0),
        AssetKind::Custom(99),
    ];
    for (idx, a) in kinds.iter().enumerate() {
        for b in &kinds[idx + 1..] {
            assert_ne!(a.tag(), b.tag(), "AssetKind tags must be distinct: {a:?} vs {b:?}");
        }
    }

    // Hasher64 canonicalizes -0.0 and +0.0 identically and length-prefixes byte slices.
    let mut h_pos = Hasher64::new();
    h_pos.mix_u64(99);
    h_pos.mix_i64(-12);
    h_pos.mix_u32(123);
    h_pos.mix_i32(-7);
    h_pos.mix_u16(512);
    h_pos.mix_u8(3);
    h_pos.mix_bool(true);
    h_pos.mix_f32(0.0_f32);

    let mut h_neg = Hasher64::default();
    h_neg.mix_u64(99);
    h_neg.mix_i64(-12);
    h_neg.mix_u32(123);
    h_neg.mix_i32(-7);
    h_neg.mix_u16(512);
    h_neg.mix_u8(3);
    h_neg.mix_bool(true);
    h_neg.mix_f32(-0.0_f32);
    assert_eq!(h_pos.finish(), h_neg.finish());

    let mut h_split_a = Hasher64::new();
    h_split_a.mix_bytes(b"ab");
    h_split_a.mix_bytes(b"c");
    let mut h_split_b = Hasher64::new();
    h_split_b.mix_bytes(b"a");
    h_split_b.mix_bytes(b"bc");
    assert_ne!(h_split_a.finish(), h_split_b.finish());
}

#[test]
fn asset_key_validation_rejects_adversarial_inputs_without_mutating_digest() {
    let mut store: AssetStore<Vec<u8>> = AssetStore::new(8).expect("valid capacity");
    let baseline_handle =
        store.insert_loaded("audio/fx/valid_01.wav", AssetKind::RawBytes, vec![1, 2, 3, 4]).expect("valid seed asset");
    let _ = store.drain_events();

    // Boundary check: exact MAX_ASSET_KEY_LEN key must be accepted.
    let exact_max_key = "k".repeat(MAX_ASSET_KEY_LEN);
    assert!(validate_asset_key(&exact_max_key).is_ok());
    assert!(validate_asset_key("scenes/alpha/clip_v2.anim").is_ok());

    let meta_digest_before = store.digest();
    let payload_digest_before = store_bytes_digest(&store);
    let stats_before: AssetStats = store.stats();

    assert_eq!(validate_asset_key(""), Err(MediaError::InvalidKey));
    assert_eq!(store.insert_loaded("", AssetKind::RawBytes, vec![9]), Err(MediaError::InvalidKey));
    assert_eq!(store.request_load("", AssetKind::RawBytes), Err(MediaError::InvalidKey));
    assert_eq!(store.load_async("", AssetKind::RawBytes, || Ok(vec![9])), Err(MediaError::InvalidKey));

    let traversal_and_control_keys = [
        "/etc/passwd",
        "/",
        "/leading/slash.wav",
        "..",
        "../escape.wav",
        "sub/../escape.wav",
        "sub/dir/..",
        "win\\path.wav",
        "\\root_backslash",
        "dir\\..\\up",
        "nul\0byte.wav",
        "newline\nkey.wav",
        "carriage\rkey.wav",
        "tab\tkey.wav",
        "ctrl\x1fkey.wav",
        "del\x7fkey.wav",
    ];
    for bad_key in traversal_and_control_keys {
        assert_invalid_key_err(validate_asset_key(bad_key), &format!("validate_asset_key({bad_key:?})"));
        assert_invalid_key_err(
            store.insert_loaded(bad_key, AssetKind::RawBytes, vec![7]),
            &format!("insert_loaded({bad_key:?})"),
        );
        assert_invalid_key_err(store.request_load(bad_key, AssetKind::RawBytes), &format!("request_load({bad_key:?})"));
        assert_invalid_key_err(
            store.load_async(bad_key, AssetKind::RawBytes, || Ok(vec![7])),
            &format!("load_async({bad_key:?})"),
        );
    }

    let oversized_key = "a".repeat(MAX_ASSET_KEY_LEN + 1);
    let huge_key = "z".repeat(MAX_ASSET_KEY_LEN + 128);
    for long_key in [oversized_key.as_str(), huge_key.as_str()] {
        assert_invalid_key_err(validate_asset_key(long_key), "oversized validate_asset_key");
        assert_invalid_key_err(store.insert_loaded(long_key, AssetKind::RawBytes, vec![8]), "oversized insert_loaded");
        assert_invalid_key_err(store.request_load(long_key, AssetKind::RawBytes), "oversized request_load");
        assert_invalid_key_err(store.load_async(long_key, AssetKind::RawBytes, || Ok(vec![8])), "oversized load_async");
    }

    // Store digests, stats, events, and active asset must remain completely unchanged.
    assert_eq!(store.digest(), meta_digest_before);
    assert_eq!(store_bytes_digest(&store), payload_digest_before);
    assert_eq!(store.stats(), stats_before);
    assert!(store.drain_events().is_empty());
    assert_eq!(store.get(baseline_handle).map(Vec::as_slice), Ok([1_u8, 2, 3, 4].as_slice()));
}

#[test]
fn asset_store_capacity_zero_exhaustion_and_duplicate_key_rejection() {
    assert!(matches!(AssetStore::<Vec<u8>>::new(0), Err(MediaError::InvalidCapacity)));

    let mut store: AssetStore<Vec<u8>> = AssetStore::new(2).expect("capacity 2");
    assert_eq!(store.capacity(), 2);

    let h1 = store.insert_loaded("asset/one", AssetKind::RawBytes, vec![10]).expect("slot 0");
    let h2 = store.request_load("asset/two", AssetKind::RawBytes).expect("slot 1");
    assert_eq!(store.stats().loaded, 1);
    assert_eq!(store.stats().loading, 1);
    let digest_full = store_bytes_digest(&store);

    // Duplicate active key on insert_loaded must fail without mutating digest.
    assert_eq!(store.insert_loaded("asset/one", AssetKind::RawBytes, vec![99]), Err(MediaError::DuplicateKey));
    assert_eq!(store.insert_loaded("asset/two", AssetKind::RawBytes, vec![99]), Err(MediaError::DuplicateKey));
    assert_eq!(store_bytes_digest(&store), digest_full);

    // Capacity exceeded on all insertion paths must fail without mutating digest.
    assert_eq!(store.insert_loaded("asset/three", AssetKind::RawBytes, vec![30]), Err(MediaError::CapacityExceeded));
    assert_eq!(store.request_load("asset/three", AssetKind::RawBytes), Err(MediaError::CapacityExceeded));
    assert_eq!(
        store.load_async("asset/three", AssetKind::RawBytes, || Ok(vec![30])),
        Err(MediaError::CapacityExceeded)
    );
    assert_eq!(store_bytes_digest(&store), digest_full);
    assert_eq!(store.get(h1).map(Vec::as_slice), Ok([10_u8].as_slice()));
    assert_eq!(store.state(h2), LoadState::Loading);

    // Freeing one slot allows a new asset to load.
    store.unload(h2).expect("unload loading handle");
    assert_eq!(store.stats().unloaded_total, 1);
    let h3 = store.insert_loaded("asset/three", AssetKind::RawBytes, vec![30]).expect("slot recycled");
    assert_eq!(store.get(h3).map(Vec::as_slice), Ok([30_u8].as_slice()));
}

#[test]
fn asset_dedup_refcount_unload_and_stale_handle_after_slot_recycle() {
    let mut store: AssetStore<Vec<u8>> = AssetStore::new(1).expect("capacity 1 forces slot reuse");
    let h1 = store.insert_loaded("shared/unit_sheet", AssetKind::SpriteSheet, vec![1, 2, 3]).expect("insert");
    assert_eq!(store.ref_count(h1), 1);
    assert_eq!(store.version(h1), Some(1));
    assert_eq!(store.handle_by_key("shared/unit_sheet"), Some(h1));

    // request_load deduplicates active key+kind and increments refcount.
    let h1_dup = store.request_load("shared/unit_sheet", AssetKind::SpriteSheet).expect("dedup request_load");
    assert_eq!(h1_dup, h1);
    assert_eq!(store.ref_count(h1), 2);

    // load_async deduplicates active key+kind without spawning a duplicate worker.
    let worker_calls = Arc::new(AtomicUsize::new(0));
    let calls_clone = Arc::clone(&worker_calls);
    let h1_async_dup = store
        .load_async("shared/unit_sheet", AssetKind::SpriteSheet, move || {
            calls_clone.fetch_add(1, Ordering::SeqCst);
            Ok(vec![9, 9, 9])
        })
        .expect("dedup load_async");
    assert_eq!(h1_async_dup, h1);
    assert_eq!(store.ref_count(h1), 3);
    assert_eq!(worker_calls.load(Ordering::SeqCst), 0);

    // Explicit acquire/release manages refcount and unloads exactly at zero.
    assert_eq!(store.acquire(h1), Ok(4));
    assert_eq!(store.ref_count(h1), 4);
    assert_eq!(store.release(h1), Ok(false));
    assert_eq!(store.release(h1), Ok(false));
    assert_eq!(store.release(h1), Ok(false));
    assert_eq!(store.ref_count(h1), 1);
    assert_eq!(store.state(h1), LoadState::Loaded);

    let _ = store.drain_events();
    assert_eq!(store.release(h1), Ok(true));
    assert_eq!(store.state(h1), LoadState::Unloaded);
    assert_eq!(store.ref_count(h1), 0);
    assert_eq!(store.version(h1), None);
    assert_eq!(store.handle_by_key("shared/unit_sheet"), None);
    assert_eq!(store.stats().unloaded_total, 1);
    assert!(
        store.drain_events().contains(&AssetEvent::Unloaded { id: h1.id(), kind: AssetKind::SpriteSheet }),
        "releasing final reference must emit AssetEvent::Unloaded"
    );

    // Double-unload and stale operations before recycle are rejected.
    assert_stale_or_unloaded(store.unload(h1), "double unload");
    assert_stale_or_unloaded(store.get(h1), "get unloaded");
    assert_stale_or_unloaded(store.acquire(h1), "acquire unloaded");
    assert_stale_or_unloaded(store.release(h1), "release unloaded");

    // Reuse slot 0 with a new asset: generation MUST increment.
    let h2 = store.insert_loaded("fresh/terrain_sheet", AssetKind::SpriteSheet, vec![42, 43]).expect("recycled slot");
    assert_eq!(h2.slot(), h1.slot());
    assert!(h2.generation() > h1.generation(), "recycled slot must bump generation");

    // Every mutating and read operation with old handle MUST be rejected without harming h2.
    assert_eq!(store.state(h1), LoadState::Unloaded);
    assert_eq!(store.ref_count(h1), 0);
    assert_eq!(store.version(h1), None);
    assert_stale_or_unloaded(store.get(h1), "get stale after recycle");
    assert_stale_or_unloaded(store.acquire(h1), "acquire stale after recycle");
    assert_stale_or_unloaded(store.release(h1), "release stale after recycle");
    assert_stale_or_unloaded(store.unload(h1), "unload stale after recycle");
    assert_stale_or_unloaded(store.reload(h1, vec![0]), "reload stale after recycle");
    assert_stale_or_unloaded(store.reload_async(h1, || Ok(vec![0])), "reload_async stale after recycle");

    assert!(store.stats().stale_rejections > 0);
    assert_eq!(store.stats().loaded, 1);
    assert_eq!(store.state(h2), LoadState::Loaded);
    assert_eq!(store.ref_count(h2), 1);
    assert_eq!(store.get(h2).map(Vec::as_slice), Ok([42_u8, 43].as_slice()));
    assert_eq!(store.handle_by_key("fresh/terrain_sheet"), Some(h2));
}

#[test]
fn asset_sync_async_canonical_poll_and_versioned_reload() {
    let mut store: AssetStore<Vec<u8>> = AssetStore::new(8).expect("valid capacity");

    // Synchronous request_load + complete_load + explicit sync reload.
    let sync_h = store.request_load("sync/blob", AssetKind::RawBytes).expect("request_load");
    assert_eq!(store.state(sync_h), LoadState::Loading);
    assert_eq!(store.get(sync_h), Err(MediaError::AssetNotLoaded));
    let start_events = store.drain_events();
    assert!(start_events.contains(&AssetEvent::LoadStarted { id: sync_h.id(), kind: AssetKind::RawBytes }));

    store.complete_load(sync_h, Ok(vec![1, 2])).expect("complete_load");
    assert_eq!(store.state(sync_h), LoadState::Loaded);
    assert_eq!(store.get(sync_h).map(Vec::as_slice), Ok([1_u8, 2].as_slice()));
    let v1 = store.version(sync_h).expect("version after load");
    let loaded_events = store.drain_events();
    assert!(loaded_events.contains(&AssetEvent::Loaded { id: sync_h.id(), kind: AssetKind::RawBytes, version: v1 }));

    let v2 = store.reload(sync_h, vec![3, 4, 5]).expect("sync reload");
    assert!(v2 > v1);
    assert_eq!(store.version(sync_h), Some(v2));
    assert_eq!(store.get(sync_h).map(Vec::as_slice), Ok([3_u8, 4, 5].as_slice()));
    assert_eq!(store.stats().reloaded_total, 1);
    let reload_events = store.drain_events();
    assert!(reload_events.contains(&AssetEvent::Reloaded { id: sync_h.id(), kind: AssetKind::RawBytes, version: v2 }));

    // Async reload increments version and emits AssetEvent::Reloaded on poll_completions.
    store.reload_async(sync_h, || Ok(vec![6, 7, 8, 9])).expect("reload_async");
    let async_reload_events = poll_until_count(&mut store, 1, 8);
    let v3 = store.version(sync_h).expect("version after async reload");
    assert!(v3 > v2);
    assert_eq!(store.get(sync_h).map(Vec::as_slice), Ok([6_u8, 7, 8, 9].as_slice()));
    assert_eq!(store.stats().reloaded_total, 2);
    assert!(async_reload_events.contains(&AssetEvent::Reloaded {
        id: sync_h.id(),
        kind: AssetKind::RawBytes,
        version: v3
    }));

    // Verify max_completions cap on poll_completions(1) with two ready async loads.
    let (cap_done_tx, cap_done_rx) = mpsc::channel::<()>();
    let cd1 = cap_done_tx.clone();
    let cap_a = store
        .load_async("async/cap_a", AssetKind::RawBytes, move || {
            let _ = cd1.send(());
            Ok(vec![1])
        })
        .expect("cap_a");
    let cap_b = store
        .load_async("async/cap_b", AssetKind::RawBytes, move || {
            let _ = cap_done_tx.send(());
            Ok(vec![2])
        })
        .expect("cap_b");
    assert_eq!(cap_done_rx.recv_timeout(Duration::from_secs(2)), Ok(()));
    assert_eq!(cap_done_rx.recv_timeout(Duration::from_secs(2)), Ok(()));
    thread::sleep(Duration::from_millis(25));
    let single_batch = poll_until_count(&mut store, 1, 1);
    assert_eq!(single_batch.len(), 1, "poll_completions(1) must commit at most 1 result per call");
    let second_batch = poll_until_count(&mut store, 1, 8);
    assert_eq!(second_batch.len(), 1);
    assert_eq!(store.get(cap_a).map(Vec::as_slice), Ok([1_u8].as_slice()));
    assert_eq!(store.get(cap_b).map(Vec::as_slice), Ok([2_u8].as_slice()));

    // Concurrent async loads gated to complete in reverse order (h3 -> h2 -> h1);
    // a single poll_completions batch commits ready items in canonical ascending AssetId order.
    let (gate3_tx, gate3_rx) = mpsc::channel::<()>();
    let (gate2_tx, gate2_rx) = mpsc::channel::<()>();
    let (gate1_tx, gate1_rx) = mpsc::channel::<()>();
    let (done_tx, done_rx) = mpsc::channel::<u8>();

    let d1 = done_tx.clone();
    let h1 = store
        .load_async("async/a", AssetKind::RawBytes, move || {
            let _ = gate1_rx.recv();
            let _ = d1.send(1);
            Ok(vec![11])
        })
        .expect("async h1");
    let d2 = done_tx.clone();
    let h2 = store
        .load_async("async/b", AssetKind::RawBytes, move || {
            let _ = gate2_rx.recv();
            let _ = d2.send(2);
            Ok(vec![22])
        })
        .expect("async h2");
    let h3 = store
        .load_async("async/c", AssetKind::RawBytes, move || {
            let _ = gate3_rx.recv();
            let _ = done_tx.send(3);
            Ok(vec![33])
        })
        .expect("async h3");
    assert!(h1.id() < h2.id() && h2.id() < h3.id());

    // Release in reverse order so the channel receives h3 first, then h2, then h1.
    let _ = gate3_tx.send(());
    assert_eq!(done_rx.recv_timeout(Duration::from_secs(2)), Ok(3));
    thread::sleep(Duration::from_millis(10));
    let _ = gate2_tx.send(());
    assert_eq!(done_rx.recv_timeout(Duration::from_secs(2)), Ok(2));
    thread::sleep(Duration::from_millis(10));
    let _ = gate1_tx.send(());
    assert_eq!(done_rx.recv_timeout(Duration::from_secs(2)), Ok(1));
    thread::sleep(Duration::from_millis(30));

    let single_poll = store.poll_completions(16);
    let batch_ids: Vec<AssetId> = single_poll
        .iter()
        .filter_map(|ev| match *ev {
            AssetEvent::Loaded { id, .. } => Some(id),
            _ => None,
        })
        .collect();
    for pair in batch_ids.windows(2) {
        assert!(pair[0] < pair[1], "poll_completions must commit in ascending AssetId order: {batch_ids:?}");
    }
    if batch_ids.len() < 3 {
        let _ = poll_until_count(&mut store, 3 - batch_ids.len(), 8);
    }

    assert_eq!(store.get(h1).map(Vec::as_slice), Ok([11_u8].as_slice()));
    assert_eq!(store.get(h2).map(Vec::as_slice), Ok([22_u8].as_slice()));
    assert_eq!(store.get(h3).map(Vec::as_slice), Ok([33_u8].as_slice()));
}

#[test]
fn asset_late_completion_after_unload_is_discarded_and_never_resurrects() {
    let mut store: AssetStore<Vec<u8>> = AssetStore::new(1).expect("capacity 1");
    let (gate_tx, gate_rx) = mpsc::channel::<()>();
    let (done_tx, done_rx) = mpsc::channel::<()>();

    let stale_h = store
        .load_async("ephemeral/late", AssetKind::RawBytes, move || {
            let _ = gate_rx.recv();
            let _ = done_tx.send(());
            Ok(vec![0xDE, 0xAD])
        })
        .expect("start async load");
    assert_eq!(store.state(stale_h), LoadState::Loading);

    // Cancel/unload before the worker finishes, then recycle slot 0 for a new asset.
    store.unload(stale_h).expect("unload pending async handle");
    assert_eq!(store.state(stale_h), LoadState::Unloaded);

    let live_h = store.insert_loaded("active/owner", AssetKind::RawBytes, vec![0xAA, 0xBB]).expect("reuse slot 0");
    assert_eq!(live_h.slot(), stale_h.slot());
    assert!(live_h.generation() > stale_h.generation());
    let _ = store.drain_events();

    // Unblock worker and poll until late completion is observed and discarded.
    let _ = gate_tx.send(());
    assert_eq!(done_rx.recv_timeout(Duration::from_secs(2)), Ok(()));
    let events = poll_until_count(&mut store, 1, 8);
    assert!(
        events.contains(&AssetEvent::LateCompletionDiscarded { id: stale_h.id() }),
        "expected LateCompletionDiscarded for {:?}, got {events:?}",
        stale_h.id()
    );
    assert_eq!(store.stats().late_discards, 1);

    // Stale handle remains unloaded and recycled slot's live asset is completely untouched.
    assert_eq!(store.state(stale_h), LoadState::Unloaded);
    assert_stale_or_unloaded(store.get(stale_h), "late completion must not resurrect stale handle");
    assert_eq!(store.state(live_h), LoadState::Loaded);
    assert_eq!(store.get(live_h).map(Vec::as_slice), Ok([0xAA_u8, 0xBB].as_slice()));

    // Direct synchronous late complete_load on the stale handle is also safely discarded.
    let _ = store.complete_load(stale_h, Ok(vec![0xFF]));
    assert!(store.stats().late_discards >= 2);
    assert!(store.drain_events().contains(&AssetEvent::LateCompletionDiscarded { id: stale_h.id() }));
    assert_eq!(store.get(live_h).map(Vec::as_slice), Ok([0xAA_u8, 0xBB].as_slice()));
}

#[test]
fn asset_failed_loads_and_failed_reloads_do_not_corrupt_active_assets_or_digest() {
    let run_failure_matrix = || {
        let mut store: AssetStore<Vec<u8>> = AssetStore::new(16).expect("capacity 16");
        let good_a = store.insert_loaded("core/good_a", AssetKind::AudioClip, vec![1, 3, 5, 7]).expect("good_a");
        let good_b = store.insert_loaded("core/good_b", AssetKind::AnimationClip, vec![2, 4, 6, 8]).expect("good_b");
        let version_a = store.version(good_a).expect("version_a");
        let version_b = store.version(good_b).expect("version_b");
        let _ = store.drain_events();

        let baseline_meta_digest = store.digest();
        let baseline_payload_digest = store_bytes_digest(&store);

        // 1. TypeMismatch on active key rejects immediately without mutating digest or refcount.
        assert_eq!(
            store.request_load("core/good_a", AssetKind::AnimationClip),
            Err(MediaError::AssetFailed(AssetError::TypeMismatch {
                expected: AssetKind::AudioClip,
                got: AssetKind::AnimationClip,
            }))
        );
        assert_eq!(
            store.load_async("core/good_a", AssetKind::RawBytes, || Ok(vec![0])),
            Err(MediaError::AssetFailed(AssetError::TypeMismatch {
                expected: AssetKind::AudioClip,
                got: AssetKind::RawBytes,
            }))
        );
        assert_eq!(store.ref_count(good_a), 1);
        assert_eq!(store.digest(), baseline_meta_digest);
        assert_eq!(store_bytes_digest(&store), baseline_payload_digest);

        // 2. Failed reload_async across error kinds preserves active payload, version, and digest.
        let reload_errors = [
            AssetError::NotFound,
            AssetError::PathTraversal,
            AssetError::Oversized { bytes: 2048, max_bytes: 1024 },
            AssetError::InvalidFormat,
            AssetError::DecodeError,
            AssetError::IoError,
            AssetError::Cancelled,
        ];
        for err in reload_errors {
            store.reload_async(good_a, move || Err(err)).expect("schedule failing reload_async");
            let evs = poll_until_count(&mut store, 1, 8);
            assert!(
                evs.contains(&AssetEvent::Failed { id: good_a.id(), kind: AssetKind::AudioClip, error: err }),
                "expected Failed({err:?}) event, got {evs:?}"
            );
            assert_eq!(store.state(good_a), LoadState::Loaded);
            assert_eq!(store.version(good_a), Some(version_a));
            assert_eq!(store.get(good_a).map(Vec::as_slice), Ok([1_u8, 3, 5, 7].as_slice()));
            assert_eq!(store.digest(), baseline_meta_digest);
            assert_eq!(store_bytes_digest(&store), baseline_payload_digest);
        }

        // 3. Fresh failed loads (both sync complete_load and async load_async) record Failed
        //    state cleanly without corrupting active assets.
        let fresh_errors = [
            ("fail/not_found", AssetError::NotFound),
            ("fail/path_traversal", AssetError::PathTraversal),
            ("fail/oversized", AssetError::Oversized { bytes: MAX_WAV_BYTES + 1, max_bytes: MAX_WAV_BYTES }),
            ("fail/invalid_format", AssetError::InvalidFormat),
            ("fail/decode_error", AssetError::DecodeError),
            (
                "fail/type_mismatch",
                AssetError::TypeMismatch { expected: AssetKind::AudioClip, got: AssetKind::RawBytes },
            ),
            ("fail/io_error", AssetError::IoError),
            ("fail/cancelled", AssetError::Cancelled),
        ];
        for (idx, (key, err)) in fresh_errors.iter().copied().enumerate() {
            let h = if idx % 2 == 0 {
                let h = store.request_load(key, AssetKind::RawBytes).expect("request_load");
                store.complete_load(h, Err(err)).expect("complete_load Err");
                let evs = store.drain_events();
                assert!(evs.contains(&AssetEvent::Failed { id: h.id(), kind: AssetKind::RawBytes, error: err }));
                h
            } else {
                let h = store.load_async(key, AssetKind::RawBytes, move || Err(err)).expect("load_async Err");
                let evs = poll_until_count(&mut store, 1, 8);
                assert!(evs.contains(&AssetEvent::Failed { id: h.id(), kind: AssetKind::RawBytes, error: err }));
                h
            };
            assert_eq!(store.state(h), LoadState::Failed(err));
            assert_eq!(store.get(h), Err(MediaError::AssetFailed(err)));
        }

        assert_eq!(store.stats().failed, fresh_errors.len());
        assert_eq!(store.stats().loaded, 2);
        assert_eq!(store.get(good_a).map(Vec::as_slice), Ok([1_u8, 3, 5, 7].as_slice()));
        assert_eq!(store.get(good_b).map(Vec::as_slice), Ok([2_u8, 4, 6, 8].as_slice()));
        assert_eq!(store.version(good_a), Some(version_a));
        assert_eq!(store.version(good_b), Some(version_b));

        let final_digest = store_bytes_digest(&store);

        // 4. reset_generation unloads everything and bumps generation_epoch.
        let epoch_before = store.stats().generation_epoch;
        store.reset_generation();
        assert_eq!(store.stats().generation_epoch, epoch_before + 1);
        assert_eq!(store.stats().loaded, 0);
        assert_eq!(store.stats().failed, 0);
        assert_eq!(store.state(good_a), LoadState::Unloaded);
        assert_eq!(store.state(good_b), LoadState::Unloaded);
        assert_stale_or_unloaded(store.get(good_a), "good_a invalidated after reset_generation");

        final_digest
    };

    // Twin runs must produce bit-identical digests across the full failure matrix.
    let digest_run_1 = run_failure_matrix();
    let digest_run_2 = run_failure_matrix();
    assert_eq!(digest_run_1, digest_run_2);
}

// ============================================================================
// 2. Animation Timing, Blending, Events & Save/Load
// ============================================================================

#[test]
fn animation_validation_rejects_degenerate_clips_and_invalid_parameters() {
    assert_eq!(AnimationMixer::new(0), Err(MediaError::InvalidCapacity));

    // Zero duration clip.
    let zero_dur = AnimationClip {
        name: "zero".into(),
        duration_ms: 0,
        curves: vec![AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: 1.0 }],
        }],
        markers: Vec::new(),
    };
    assert_eq!(zero_dur.validate(), Err(MediaError::InvalidDuration));

    // Empty keyframes.
    let empty_kf_curve =
        AnimationCurve { target: PropertyTarget(1), interpolation: Interpolation::Linear, keyframes: Vec::new() };
    assert_eq!(empty_kf_curve.validate(), Err(MediaError::InvalidKeyframeOrder));
    let empty_kf_clip =
        AnimationClip { name: "empty_kf".into(), duration_ms: 100, curves: vec![empty_kf_curve], markers: Vec::new() };
    assert_eq!(empty_kf_clip.validate(), Err(MediaError::InvalidKeyframeOrder));

    // Duplicate and decreasing keyframe timestamps.
    let dup_kf = AnimationCurve {
        target: PropertyTarget(1),
        interpolation: Interpolation::Linear,
        keyframes: vec![
            Keyframe { time_ms: 0, value: 0.0 },
            Keyframe { time_ms: 40, value: 1.0 },
            Keyframe { time_ms: 40, value: 2.0 },
        ],
    };
    assert_eq!(dup_kf.validate(), Err(MediaError::InvalidKeyframeOrder));

    let dec_kf = AnimationCurve {
        target: PropertyTarget(1),
        interpolation: Interpolation::Step,
        keyframes: vec![Keyframe { time_ms: 50, value: 1.0 }, Keyframe { time_ms: 20, value: 2.0 }],
    };
    assert_eq!(dec_kf.validate(), Err(MediaError::InvalidKeyframeOrder));

    // Non-finite keyframe values.
    for bad_val in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let bad_curve = AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: bad_val }],
        };
        assert_eq!(bad_curve.validate(), Err(MediaError::NonFiniteValue));
    }

    // Marker past clip duration.
    let bad_marker_clip = AnimationClip {
        name: "bad_marker".into(),
        duration_ms: 100,
        curves: vec![AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 100, value: 1.0 }],
        }],
        markers: vec![AnimationMarker { time_ms: 101, event_id: 1, tag: "oob".into() }],
    };
    assert_eq!(bad_marker_clip.validate(), Err(MediaError::InvalidMarkerTime));

    // Mixer runtime parameter validation without mutating digest.
    let mut clips: AssetStore<AnimationClip> = AssetStore::new(8).expect("clip store");
    let valid_h = clips
        .insert_loaded("valid", AssetKind::AnimationClip, make_constant_clip("valid", PropertyTarget(1), 100, 1.0))
        .expect("insert valid clip");
    let bad_h = clips.insert_loaded("zero", AssetKind::AnimationClip, zero_dur).expect("insert invalid clip");
    let loading_h = clips.request_load("pending", AssetKind::AnimationClip).expect("loading handle");

    let mut mixer = AnimationMixer::new(2).expect("mixer cap 2");
    assert_eq!(mixer.max_instances(), 2);

    // Invalid clip and non-loaded clip rejections.
    assert_eq!(mixer.play(bad_h, AnimPlayConfig::default(), &clips), Err(MediaError::InvalidDuration));
    assert_eq!(mixer.play(loading_h, AnimPlayConfig::default(), &clips), Err(MediaError::AssetNotLoaded));

    let inst = mixer.play(valid_h, AnimPlayConfig::looping(), &clips).expect("play valid");
    let digest_before = mixer.digest();

    // Speed out of range or non-finite.
    for bad_speed in [-0.01_f32, -5.0, 16.01, 100.0] {
        assert_eq!(
            mixer.play(valid_h, AnimPlayConfig::default().with_speed(bad_speed), &clips),
            Err(MediaError::InvalidSpeed)
        );
        assert_eq!(mixer.set_speed(inst, bad_speed), Err(MediaError::InvalidSpeed));
    }
    for non_finite in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert!(matches!(
            mixer.play(valid_h, AnimPlayConfig::default().with_speed(non_finite), &clips),
            Err(MediaError::InvalidSpeed | MediaError::NonFiniteValue)
        ));
        assert!(matches!(
            mixer.set_speed(inst, non_finite),
            Err(MediaError::InvalidSpeed | MediaError::NonFiniteValue)
        ));
    }

    // Negative or non-finite weights.
    assert_eq!(
        mixer.play(valid_h, AnimPlayConfig::default().with_weight(-0.1), &clips),
        Err(MediaError::InvalidWeight)
    );
    assert_eq!(mixer.set_weight(inst, -1.0), Err(MediaError::InvalidWeight));
    for non_finite in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert!(matches!(
            mixer.play(valid_h, AnimPlayConfig::default().with_weight(non_finite), &clips),
            Err(MediaError::InvalidWeight | MediaError::NonFiniteValue)
        ));
        assert!(matches!(
            mixer.set_weight(inst, non_finite),
            Err(MediaError::InvalidWeight | MediaError::NonFiniteValue)
        ));
    }

    // Missing instance errors.
    let missing = AnimInstanceId(99_999);
    assert_eq!(mixer.pause(missing), Err(MediaError::InstanceNotFound));
    assert_eq!(mixer.resume(missing), Err(MediaError::InstanceNotFound));
    assert_eq!(mixer.set_speed(missing, 1.0), Err(MediaError::InstanceNotFound));
    assert_eq!(mixer.set_weight(missing, 1.0), Err(MediaError::InstanceNotFound));
    assert_eq!(mixer.stop(missing), Err(MediaError::InstanceNotFound));
    assert_eq!(
        mixer.crossfade(missing, valid_h, AnimPlayConfig::default(), 40, &clips),
        Err(MediaError::InstanceNotFound)
    );

    assert_eq!(mixer.digest(), digest_before);

    // Capacity exceeded.
    let _inst2 = mixer.play(valid_h, AnimPlayConfig::default(), &clips).expect("second slot");
    assert_eq!(mixer.play(valid_h, AnimPlayConfig::default(), &clips), Err(MediaError::CapacityExceeded));
}

#[test]
fn animation_interpolation_modes_clamping_and_clip_digest() {
    let step_curve = AnimationCurve {
        target: PropertyTarget(1),
        interpolation: Interpolation::Step,
        keyframes: vec![
            Keyframe { time_ms: 0, value: 1.0 },
            Keyframe { time_ms: 40, value: 5.0 },
            Keyframe { time_ms: 100, value: 9.0 },
        ],
    };
    assert!(step_curve.validate().is_ok());
    assert_approx(step_curve.sample(-10.0), 1.0, EPS, "step clamp low");
    assert_approx(step_curve.sample(0.0), 1.0, EPS, "step t=0");
    assert_approx(step_curve.sample(39.5), 1.0, EPS, "step hold before 40");
    assert_approx(step_curve.sample(40.0), 5.0, EPS, "step switch at 40");
    assert_approx(step_curve.sample(99.0), 5.0, EPS, "step hold before 100");
    assert_approx(step_curve.sample(100.0), 9.0, EPS, "step switch at 100");
    assert_approx(step_curve.sample(200.0), 9.0, EPS, "step clamp high");

    let linear_curve = AnimationCurve {
        target: PropertyTarget(2),
        interpolation: Interpolation::Linear,
        keyframes: vec![Keyframe { time_ms: 0, value: 10.0 }, Keyframe { time_ms: 100, value: 30.0 }],
    };
    assert!(linear_curve.validate().is_ok());
    assert_approx(linear_curve.sample(-5.0), 10.0, EPS, "linear clamp low");
    assert_approx(linear_curve.sample(25.0), 15.0, EPS, "linear t=25");
    assert_approx(linear_curve.sample(50.0), 20.0, EPS, "linear t=50");
    assert_approx(linear_curve.sample(75.0), 25.0, EPS, "linear t=75");
    assert_approx(linear_curve.sample(150.0), 30.0, EPS, "linear clamp high");

    let smooth_curve = AnimationCurve {
        target: PropertyTarget(3),
        interpolation: Interpolation::SmoothStep,
        keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 100, value: 1.0 }],
    };
    assert!(smooth_curve.validate().is_ok());
    assert_approx(smooth_curve.sample(0.0), 0.0, EPS, "smooth t=0");
    assert_approx(smooth_curve.sample(25.0), 0.15625, EPS, "smooth t=25");
    assert_approx(smooth_curve.sample(50.0), 0.5, EPS, "smooth t=50");
    assert_approx(smooth_curve.sample(75.0), 0.84375, EPS, "smooth t=75");
    assert_approx(smooth_curve.sample(100.0), 1.0, EPS, "smooth t=100");

    let single_kf = AnimationCurve {
        target: PropertyTarget(4),
        interpolation: Interpolation::SmoothStep,
        keyframes: vec![Keyframe { time_ms: 20, value: 7.5 }],
    };
    assert!(single_kf.validate().is_ok());
    assert_approx(single_kf.sample(0.0), 7.5, EPS, "single kf before");
    assert_approx(single_kf.sample(20.0), 7.5, EPS, "single kf exact");
    assert_approx(single_kf.sample(99.0), 7.5, EPS, "single kf after");

    let clip_a = AnimationClip {
        name: "interp".into(),
        duration_ms: 100,
        curves: vec![step_curve, linear_curve, smooth_curve, single_kf],
        markers: vec![AnimationMarker { time_ms: 40, event_id: 1, tag: "mid".into() }],
    };
    assert!(clip_a.validate().is_ok());

    let mut clip_b = clip_a.clone();
    assert_eq!(clip_a.digest(), clip_b.digest());
    clip_b.markers[0].event_id = 2;
    assert_ne!(clip_a.digest(), clip_b.digest());
}

#[test]
fn animation_fixed_step_zero_wall_clock_pause_speed_and_repeat_modes() {
    let mut clips: AssetStore<AnimationClip> = AssetStore::new(8).expect("clip store");
    let ramp = make_ramp_clip("ramp", PropertyTarget(10), 100, 0.0, 100.0, Interpolation::Linear);
    let ramp_h = clips.insert_loaded("anim/ramp", AssetKind::AnimationClip, ramp).expect("insert ramp");

    // Wall-clock invariance: identical 20 ms steps with vs without host sleep match bit-for-bit.
    let run_fixed = |inject_sleep: bool| {
        let mut mixer = AnimationMixer::new(8).expect("mixer");
        let id = mixer.play(ramp_h, AnimPlayConfig::looping().with_speed(0.5), &clips).expect("play");
        let mut events = Vec::new();
        for tick in 1..=7_u64 {
            if inject_sleep && tick == 3 {
                thread::sleep(Duration::from_millis(18));
            }
            mixer.advance(STEP_MS, tick, &clips, &mut events).expect("advance");
        }
        (mixer.instance_time_ms(id), mixer.sample(&clips), mixer.digest())
    };
    let (time_fast, sample_fast, digest_fast) = run_fixed(false);
    let (time_slow, sample_slow, digest_slow) = run_fixed(true);
    assert_eq!(time_fast, Some(70));
    assert_eq!(time_fast, time_slow);
    assert_maps_bit_equal(&sample_fast, &sample_slow, "wall-clock invariance");
    assert_eq!(digest_fast, digest_slow);

    // RepeatMode::Once with non-zero start_time_ms clamps at duration_ms and becomes Finished.
    let mut once_mixer = AnimationMixer::new(4).expect("once mixer");
    let start_cfg = AnimPlayConfig { start_time_ms: 40, ..AnimPlayConfig::default() };
    let once_id = once_mixer.play(ramp_h, start_cfg, &clips).expect("play once at 40ms");
    assert_eq!(once_mixer.instance_time_ms(once_id), Some(40));
    let mut events = Vec::new();
    for tick in 1..=3_u64 {
        once_mixer.advance(STEP_MS, tick, &clips, &mut events).expect("advance once");
    }
    assert_eq!(once_mixer.instance_state(once_id), Some(AnimPlaybackState::Finished));
    assert_eq!(once_mixer.instance_time_ms(once_id), Some(100));
    assert_approx(once_mixer.sample(&clips)[&PropertyTarget(10)], 100.0, EPS, "once clamped end");

    // Additional steps keep Finished and clamped value.
    once_mixer.advance(STEP_MS, 4, &clips, &mut events).expect("post-finish step");
    assert_eq!(once_mixer.instance_state(once_id), Some(AnimPlaybackState::Finished));
    assert_eq!(once_mixer.instance_time_ms(once_id), Some(100));

    // RepeatMode::Count(3) finishes after exactly 3 loops (300 ms = 15 ticks at 1x).
    let mut count_mixer = AnimationMixer::new(4).expect("count mixer");
    let count_cfg = AnimPlayConfig { repeat: RepeatMode::Count(3), ..AnimPlayConfig::default() };
    let count_id = count_mixer.play(ramp_h, count_cfg, &clips).expect("play count 3");
    for tick in 1..=14_u64 {
        count_mixer.advance(STEP_MS, tick, &clips, &mut events).expect("advance count");
        assert_eq!(count_mixer.instance_state(count_id), Some(AnimPlaybackState::Playing));
    }
    count_mixer.advance(STEP_MS, 15, &clips, &mut events).expect("final count tick");
    assert_eq!(count_mixer.instance_state(count_id), Some(AnimPlaybackState::Finished));

    // Speed 0.0x, single-instance pause/resume, pause_all/resume_all, and dt_ms == 0.
    let mut ctrl = AnimationMixer::new(4).expect("ctrl mixer");
    let inst = ctrl.play(ramp_h, AnimPlayConfig::looping().with_speed(0.0), &clips).expect("play 0x");
    ctrl.advance(STEP_MS, 1, &clips, &mut events).expect("step at 0x");
    assert_eq!(ctrl.instance_time_ms(inst), Some(0));

    ctrl.set_speed(inst, 2.0).expect("set 2x");
    ctrl.advance(STEP_MS, 2, &clips, &mut events).expect("step 2x");
    assert_eq!(ctrl.instance_time_ms(inst), Some(40));

    ctrl.pause(inst).expect("pause inst");
    assert_eq!(ctrl.instance_state(inst), Some(AnimPlaybackState::Paused));
    ctrl.advance(STEP_MS, 3, &clips, &mut events).expect("step while paused");
    assert_eq!(ctrl.instance_time_ms(inst), Some(40));

    ctrl.resume(inst).expect("resume inst");
    assert_eq!(ctrl.instance_state(inst), Some(AnimPlaybackState::Playing));
    ctrl.advance(0, 4, &clips, &mut events).expect("zero dt");
    assert_eq!(ctrl.instance_time_ms(inst), Some(40));

    ctrl.pause_all();
    assert!(ctrl.is_all_paused());
    ctrl.advance(STEP_MS, 5, &clips, &mut events).expect("step while pause_all");
    assert_eq!(ctrl.instance_time_ms(inst), Some(40));

    ctrl.resume_all();
    assert!(!ctrl.is_all_paused());
    ctrl.set_speed(inst, 4.0).expect("set 4x");
    // From 40 ms + 80 ms = 120 ms -> wraps mod 100 ms to 20 ms.
    ctrl.advance(STEP_MS, 6, &clips, &mut events).expect("step 4x wrap");
    assert_eq!(ctrl.instance_time_ms(inst), Some(20));
}

#[test]
fn animation_marker_events_deterministic_order_no_miss_no_double_fire() {
    let mut clips: AssetStore<AnimationClip> = AssetStore::new(8).expect("clip store");
    let loop_clip = AnimationClip {
        name: "cycle_markers".into(),
        duration_ms: 100,
        curves: vec![AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 100, value: 1.0 }],
        }],
        markers: vec![
            AnimationMarker { time_ms: 20, event_id: 101, tag: "step_a".into() },
            AnimationMarker { time_ms: 60, event_id: 102, tag: "step_b".into() },
            AnimationMarker { time_ms: 80, event_id: 103, tag: "step_c".into() },
        ],
    };
    let loop_h = clips.insert_loaded("anim/loop_markers", AssetKind::AnimationClip, loop_clip).expect("insert loop");

    // 1x speed over 10 ticks (200 ms = 2 full loops): exact [101, 102, 103] x 2.
    let mut m1 = AnimationMixer::new(4).expect("m1");
    let i1 = m1.play(loop_h, AnimPlayConfig::looping().with_speed(1.0), &clips).expect("play 1x");
    let mut ev1 = Vec::new();
    for tick in 1..=10_u64 {
        m1.advance(STEP_MS, tick, &clips, &mut ev1).expect("step 1x");
    }
    let ids_1x: Vec<u32> = ev1.iter().map(|e| e.event_id).collect();
    assert_eq!(ids_1x, [101, 102, 103, 101, 102, 103]);
    assert_eq!(m1.events_emitted_total(), 6);
    assert_eq!(
        ev1[0],
        AnimationEventFired { instance: i1, clip: loop_h.id(), event_id: 101, clip_time_ms: 20, sim_tick: 1 }
    );
    assert_eq!(ev1[1].sim_tick, 3);
    assert_eq!(ev1[2].sim_tick, 4);
    assert_eq!(ev1[3].sim_tick, 6);

    // 2x speed over 5 ticks (200 ms clip-time = 2 full loops): exact same 6 events in order.
    let mut m2 = AnimationMixer::new(4).expect("m2");
    let _i2 = m2.play(loop_h, AnimPlayConfig::looping().with_speed(2.0), &clips).expect("play 2x");
    let mut ev2 = Vec::new();
    for tick in 1..=5_u64 {
        m2.advance(STEP_MS, tick, &clips, &mut ev2).expect("step 2x");
    }
    let ids_2x: Vec<u32> = ev2.iter().map(|e| e.event_id).collect();
    assert_eq!(ids_2x, [101, 102, 103, 101, 102, 103]);

    // 4x speed over 5 ticks (400 ms clip-time = 4 full loops): 12 events in exact order.
    let mut m4 = AnimationMixer::new(4).expect("m4");
    let _i4 = m4.play(loop_h, AnimPlayConfig::looping().with_speed(4.0), &clips).expect("play 4x");
    let mut ev4 = Vec::new();
    for tick in 1..=5_u64 {
        m4.advance(STEP_MS, tick, &clips, &mut ev4).expect("step 4x");
    }
    let ids_4x: Vec<u32> = ev4.iter().map(|e| e.event_id).collect();
    assert_eq!(ids_4x, [101, 102, 103, 101, 102, 103, 101, 102, 103, 101, 102, 103]);

    // High-speed multi-loop single step: 10x speed (200 ms in one 20 ms tick) = 2 loops in 1 tick.
    let mut m10 = AnimationMixer::new(4).expect("m10");
    let _i10 = m10.play(loop_h, AnimPlayConfig::looping().with_speed(10.0), &clips).expect("play 10x");
    let mut ev10 = Vec::new();
    m10.advance(STEP_MS, 1, &clips, &mut ev10).expect("single 10x step");
    let ids_10x: Vec<u32> = ev10.iter().map(|e| e.event_id).collect();
    assert_eq!(ids_10x, [101, 102, 103, 101, 102, 103]);

    // Pause/resume directly on a marker boundary must NOT double-fire the marker.
    let mut mp = AnimationMixer::new(4).expect("pause-boundary mixer");
    let ip = mp.play(loop_h, AnimPlayConfig::default(), &clips).expect("play once");
    let mut evp = Vec::new();
    mp.advance(STEP_MS, 1, &clips, &mut evp).expect("hit marker 101 at t=20");
    assert_eq!(evp.len(), 1);
    assert_eq!(evp[0].event_id, 101);

    mp.pause(ip).expect("pause on boundary");
    mp.advance(STEP_MS, 2, &clips, &mut evp).expect("paused tick emits nothing");
    assert_eq!(evp.len(), 1);

    mp.resume(ip).expect("resume on boundary");
    mp.advance(0, 3, &clips, &mut evp).expect("zero dt emits nothing");
    assert_eq!(evp.len(), 1);

    mp.advance(STEP_MS, 4, &clips, &mut evp).expect("20->40 emits nothing");
    assert_eq!(evp.len(), 1);

    // Single-shot clip with markers at t=0 and t=duration_ms fires each exactly once.
    let boundary_clip = AnimationClip {
        name: "boundary_once".into(),
        duration_ms: 60,
        curves: vec![AnimationCurve {
            target: PropertyTarget(2),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 60, value: 1.0 }],
        }],
        markers: vec![
            AnimationMarker { time_ms: 0, event_id: 201, tag: "start".into() },
            AnimationMarker { time_ms: 60, event_id: 202, tag: "end".into() },
        ],
    };
    let bh =
        clips.insert_loaded("anim/boundary_once", AssetKind::AnimationClip, boundary_clip).expect("insert boundary");
    let mut mb = AnimationMixer::new(4).expect("boundary mixer");
    let _ib = mb.play(bh, AnimPlayConfig::default(), &clips).expect("play boundary");
    let mut evb = Vec::new();
    for tick in 1..=5_u64 {
        mb.advance(STEP_MS, tick, &clips, &mut evb).expect("step boundary");
    }
    let ids_boundary: Vec<u32> = evb.iter().map(|e| e.event_id).collect();
    assert_eq!(ids_boundary, [201, 202]);
}

#[test]
fn animation_blending_crossfade_unload_retirement_and_reset_generation() {
    let mut clips: AssetStore<AnimationClip> = AssetStore::new(8).expect("clip store");
    let t1 = PropertyTarget(1);
    let clip_low = clips
        .insert_loaded("blend/low", AssetKind::AnimationClip, make_constant_clip("low", t1, 200, 10.0))
        .expect("low");
    let clip_high = clips
        .insert_loaded("blend/high", AssetKind::AnimationClip, make_constant_clip("high", t1, 200, 30.0))
        .expect("high");
    let clip_add = clips
        .insert_loaded("blend/add", AssetKind::AnimationClip, make_constant_clip("add", t1, 200, 6.0))
        .expect("add");

    // Normalized Override weights (2.0 vs 6.0 -> 25% / 75% => 25.0) + Additive (0.5 * 6.0 = +3.0 => 28.0).
    let mut mixer = AnimationMixer::new(8).expect("mixer");
    let a = mixer.play(clip_low, AnimPlayConfig::looping().with_weight(2.0), &clips).expect("play low");
    let b = mixer.play(clip_high, AnimPlayConfig::looping().with_weight(6.0), &clips).expect("play high");
    let c = mixer
        .play(clip_add, AnimPlayConfig::looping().with_weight(0.5).with_blend(BlendMode::Additive), &clips)
        .expect("play add");

    assert_approx(mixer.sample(&clips)[&t1], 28.0, EPS, "normalized override + additive blend");
    assert_approx(mixer.instance_weight(a).expect("weight a"), 2.0, EPS, "weight a");

    // Dynamic set_weight updates blend result immediately (6.0 vs 6.0 => 20.0 + 3.0 = 23.0).
    mixer.set_weight(a, 6.0).expect("set_weight a");
    assert_approx(mixer.instance_weight(a).expect("updated weight a"), 6.0, EPS, "updated weight a");
    assert_approx(mixer.sample(&clips)[&t1], 23.0, EPS, "dynamic override weight update");

    // Stop single instance and stop_all, then verify smooth crossfade over 100 ms (5 x 20 ms steps).
    mixer.stop(c).expect("stop add");
    mixer.stop_all();
    assert_eq!(mixer.active_count(), 0);
    assert_eq!(mixer.instance_state(b), None);

    let from_id = mixer.play(clip_low, AnimPlayConfig::looping(), &clips).expect("play from");
    let to_id = mixer.crossfade(from_id, clip_high, AnimPlayConfig::looping(), 100, &clips).expect("crossfade");
    assert_eq!(mixer.active_count(), 2);

    let mut events = Vec::new();
    // After 2 steps (40 ms = 40%): 0.6 * 10 + 0.4 * 30 = 18.0.
    mixer.advance(STEP_MS, 1, &clips, &mut events).expect("cf tick 1");
    mixer.advance(STEP_MS, 2, &clips, &mut events).expect("cf tick 2");
    assert_approx(mixer.sample(&clips)[&t1], 18.0, 1e-4, "crossfade 40%");
    assert_eq!(mixer.instance_state(from_id), Some(AnimPlaybackState::Playing));

    // After 5 total steps (100 ms = 100%): `from_id` automatically stops, `to_id` holds 30.0.
    for tick in 3..=5_u64 {
        mixer.advance(STEP_MS, tick, &clips, &mut events).expect("cf finish");
    }
    assert_eq!(mixer.instance_state(from_id), None);
    assert_eq!(mixer.instance_state(to_id), Some(AnimPlaybackState::Playing));
    assert_eq!(mixer.active_count(), 1);
    assert_approx(mixer.sample(&clips)[&t1], 30.0, EPS, "crossfade complete");

    // Unloading the referenced clip automatically retires the animation cleanly on next advance.
    clips.unload(clip_high).expect("unload active clip");
    mixer.advance(STEP_MS, 6, &clips, &mut events).expect("retire unloaded clip");
    assert_eq!(mixer.active_count(), 0);
    assert_eq!(mixer.instance_state(to_id), None);
    assert_eq!(mixer.retired_unloaded_total(), 1);

    // reset_generation clears active instances and unpauses global pause flag.
    let _again = mixer.play(clip_low, AnimPlayConfig::looping(), &clips).expect("play again");
    mixer.pause_all();
    assert!(mixer.is_all_paused());
    mixer.reset_generation();
    assert_eq!(mixer.active_count(), 0);
    assert!(!mixer.is_all_paused());
}

#[test]
fn animation_mixer_serde_roundtrip_matches_unbroken_run_bit_for_bit() {
    let mut clips: AssetStore<AnimationClip> = AssetStore::new(8).expect("clip store");
    let mut loop_clip = make_ramp_clip("walk", PropertyTarget(1), 120, 0.0, 12.0, Interpolation::SmoothStep);
    loop_clip.markers.push(AnimationMarker { time_ms: 40, event_id: 11, tag: "left".into() });
    loop_clip.markers.push(AnimationMarker { time_ms: 100, event_id: 12, tag: "right".into() });
    let walk_h = clips.insert_loaded("anim/walk", AssetKind::AnimationClip, loop_clip).expect("walk");

    let run_clip = make_ramp_clip("run", PropertyTarget(1), 100, 10.0, 20.0, Interpolation::Linear);
    let run_h = clips.insert_loaded("anim/run", AssetKind::AnimationClip, run_clip).expect("run");

    let sway_clip = make_ramp_clip("sway", PropertyTarget(1), 80, -1.0, 1.0, Interpolation::Linear);
    let sway_h = clips.insert_loaded("anim/sway", AssetKind::AnimationClip, sway_clip).expect("sway");

    let setup_mixer = || {
        let mut mixer = AnimationMixer::new(8).expect("mixer");
        let w = mixer.play(walk_h, AnimPlayConfig::looping().with_speed(1.25), &clips).expect("walk");
        let _r = mixer.crossfade(w, run_h, AnimPlayConfig::looping().with_speed(1.5), 140, &clips).expect("cf");
        let _s = mixer
            .play(sway_h, AnimPlayConfig::looping().with_weight(0.5).with_blend(BlendMode::Additive), &clips)
            .expect("sway");
        mixer
    };

    let mut unbroken = setup_mixer();
    let mut twin = setup_mixer();

    // Advance both twins in lockstep to snapshot tick 4 (mid-crossfade and mid-loop).
    for tick in 1..=4_u64 {
        let mut ev_a = Vec::new();
        let mut ev_b = Vec::new();
        unbroken.advance(STEP_MS, tick, &clips, &mut ev_a).expect("unbroken pre");
        twin.advance(STEP_MS, tick, &clips, &mut ev_b).expect("twin pre");
        assert_eq!(ev_a, ev_b);
        assert_eq!(unbroken.digest(), twin.digest());
    }

    // Serialize mid-animation and deserialize into a fresh AnimationMixer.
    let encoded = serde_json::to_string(&twin).expect("serialize AnimationMixer");
    let mut restored: AnimationMixer = serde_json::from_str(&encoded).expect("deserialize AnimationMixer");
    assert_eq!(restored, twin);
    assert_eq!(restored.digest(), unbroken.digest());

    // Continue both runs across ticks 5..=30 and assert bit-for-bit identity on every tick.
    for tick in 5..=30_u64 {
        let mut ev_unbroken = Vec::new();
        let mut ev_restored = Vec::new();
        unbroken.advance(STEP_MS, tick, &clips, &mut ev_unbroken).expect("unbroken post");
        restored.advance(STEP_MS, tick, &clips, &mut ev_restored).expect("restored post");

        assert_eq!(ev_restored, ev_unbroken, "marker events diverged at tick {tick}");
        assert_maps_bit_equal(&restored.sample(&clips), &unbroken.sample(&clips), &format!("tick {tick}"));
        assert_eq!(restored.active_count(), unbroken.active_count(), "active_count diverged at tick {tick}");
        assert_eq!(
            restored.events_emitted_total(),
            unbroken.events_emitted_total(),
            "events_emitted_total diverged at tick {tick}"
        );
        assert_eq!(restored.digest(), unbroken.digest(), "digest diverged at tick {tick}");
    }
}

// ============================================================================
// 3. Audio Timing, Buses, Preemption, No-Device Path & 4-Layer Honesty Gate
// ============================================================================

#[test]
fn audio_wav_codec_roundtrip_and_adversarial_rejection() {
    // Mono synthesized tone round-trip.
    let mono = AudioClip::synthesize_tone("ping_mono", 440, 120, SAMPLE_RATE, 0.6).expect("mono tone");
    assert_eq!(mono.sample_rate, SAMPLE_RATE);
    assert_eq!(mono.channels, 1);
    assert_eq!(mono.duration_ms, 120);
    assert!(!mono.samples.is_empty());

    let mono_wav = mono.to_wav_bytes();
    assert_eq!(&mono_wav[0..4], b"RIFF");
    assert_eq!(&mono_wav[8..12], b"WAVE");
    let mono_decoded = AudioClip::from_wav_bytes("ping_mono", &mono_wav).expect("decode mono wav");
    assert_eq!(mono_decoded, mono);
    assert_eq!(mono_decoded.digest(), mono.digest());

    // Stereo PCM clip round-trip.
    let stereo_samples: Vec<i16> = (0_i16..640).flat_map(|i| [i.wrapping_mul(30), -i.wrapping_mul(25)]).collect();
    let stereo = AudioClip::new("stereo_cue", SAMPLE_RATE, 2, stereo_samples).expect("stereo clip");
    let stereo_wav = stereo.to_wav_bytes();
    let stereo_decoded = AudioClip::from_wav_bytes("stereo_cue", &stereo_wav).expect("decode stereo wav");
    assert_eq!(stereo_decoded, stereo);
    assert_eq!(stereo_decoded.digest(), stereo.digest());

    // Adversarial WAV decoding negative cases.
    assert_wav_decode_err(AudioClip::from_wav_bytes("empty", &[]), "empty wav");
    assert_wav_decode_err(AudioClip::from_wav_bytes("short", &mono_wav[..12]), "12-byte truncated wav");
    assert_wav_decode_err(AudioClip::from_wav_bytes("trunc_hdr", &mono_wav[..43]), "43-byte truncated header");

    let mut bad_riff = mono_wav.clone();
    bad_riff[0..4].copy_from_slice(b"RIFX");
    assert_wav_decode_err(AudioClip::from_wav_bytes("bad_riff", &bad_riff), "bad RIFF magic");

    let mut bad_wave = mono_wav.clone();
    bad_wave[8..12].copy_from_slice(b"AIFF");
    assert_wav_decode_err(AudioClip::from_wav_bytes("bad_wave", &bad_wave), "bad WAVE magic");

    // Oversized payload > MAX_WAV_BYTES (16 MiB).
    let oversized = vec![0_u8; MAX_WAV_BYTES + 1];
    assert_eq!(
        AudioClip::from_wav_bytes("huge", &oversized),
        Err(AssetError::Oversized { bytes: MAX_WAV_BYTES + 1, max_bytes: MAX_WAV_BYTES })
    );

    // Invalid channels (0 and 3).
    let pcm_4 = [0_u8, 10, 0, 20, 0, 30, 0, 40, 0, 50, 0, 60];
    let ch0 = make_raw_wav(1, 0, SAMPLE_RATE, 16, 4, &pcm_4[..4]);
    let ch3 = make_raw_wav(1, 3, SAMPLE_RATE, 16, 12, &pcm_4);
    assert_wav_decode_err(AudioClip::from_wav_bytes("ch0", &ch0), "0 channels wav");
    assert_wav_decode_err(AudioClip::from_wav_bytes("ch3", &ch3), "3 channels wav");

    // Invalid sample rates (< 8_000 and > 192_000).
    let sr_low = make_raw_wav(1, 1, 4_000, 16, 4, &pcm_4[..4]);
    let sr_high = make_raw_wav(1, 1, 200_000, 16, 4, &pcm_4[..4]);
    assert_wav_decode_err(AudioClip::from_wav_bytes("sr_low", &sr_low), "4kHz sample rate wav");
    assert_wav_decode_err(AudioClip::from_wav_bytes("sr_high", &sr_high), "200kHz sample rate wav");

    // Unsupported format tag (IEEE float = 3) and unsupported bit depth (8-bit / 24-bit).
    let non_pcm = make_raw_wav(3, 1, SAMPLE_RATE, 16, 4, &pcm_4[..4]);
    let bits_8 = make_raw_wav(1, 1, SAMPLE_RATE, 8, 4, &pcm_4[..4]);
    let bits_24 = make_raw_wav(1, 1, SAMPLE_RATE, 24, 6, &pcm_4[..6]);
    assert_wav_decode_err(AudioClip::from_wav_bytes("non_pcm", &non_pcm), "non-PCM format tag");
    assert_wav_decode_err(AudioClip::from_wav_bytes("bits_8", &bits_8), "8-bit PCM");
    assert_wav_decode_err(AudioClip::from_wav_bytes("bits_24", &bits_24), "24-bit PCM");

    // Corrupt data chunk: declared size larger than buffer, odd byte length, and zero data bytes.
    let trunc_data = make_raw_wav(1, 1, SAMPLE_RATE, 16, 1_000, &pcm_4[..4]);
    let odd_data = make_raw_wav(1, 1, SAMPLE_RATE, 16, 3, &pcm_4[..3]);
    let empty_data = make_raw_wav(1, 1, SAMPLE_RATE, 16, 0, &[]);
    assert_wav_decode_err(AudioClip::from_wav_bytes("trunc_data", &trunc_data), "truncated data chunk");
    assert_wav_decode_err(AudioClip::from_wav_bytes("odd_data", &odd_data), "odd byte count data chunk");
    assert_wav_decode_err(AudioClip::from_wav_bytes("empty_data", &empty_data), "zero-length data chunk");

    // Direct AudioClip constructor and synthesizer validation negative cases.
    assert_eq!(AudioClip::new("bad_sr_lo", 7_999, 1, vec![100]), Err(MediaError::InvalidSampleRate));
    assert_eq!(AudioClip::new("bad_sr_hi", 192_001, 1, vec![100]), Err(MediaError::InvalidSampleRate));
    assert_eq!(AudioClip::new("bad_ch_0", SAMPLE_RATE, 0, vec![100]), Err(MediaError::InvalidChannels));
    assert_eq!(AudioClip::new("bad_ch_3", SAMPLE_RATE, 3, vec![100, 100, 100]), Err(MediaError::InvalidChannels));
    assert_eq!(AudioClip::new("empty_samples", SAMPLE_RATE, 1, Vec::new()), Err(MediaError::InvalidDuration));
    assert_eq!(AudioClip::synthesize_tone("zero_dur", 440, 0, SAMPLE_RATE, 0.5), Err(MediaError::InvalidDuration));
    assert_eq!(AudioClip::synthesize_tone("low_sr", 440, 50, 4_000, 0.5), Err(MediaError::InvalidSampleRate));
    assert!(matches!(
        AudioClip::synthesize_tone("neg_amp", 440, 50, SAMPLE_RATE, -0.2),
        Err(MediaError::InvalidGain | MediaError::NonFiniteValue)
    ));
    assert!(matches!(
        AudioClip::synthesize_tone("nan_amp", 440, 50, SAMPLE_RATE, f32::NAN),
        Err(MediaError::InvalidGain | MediaError::NonFiniteValue)
    ));
}

#[test]
fn audio_buses_fades_dedup_preemption_stops_unload_and_reset() {
    assert_eq!(AudioMixer::new(0), Err(MediaError::InvalidCapacity));

    let mut clips: AssetStore<AudioClip> = AssetStore::new(8).expect("audio store");
    let tone_a = clips
        .insert_loaded(
            "sfx/hit",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("hit", 520, 200, SAMPLE_RATE, 0.5).expect("tone_a"),
        )
        .expect("insert tone_a");
    let tone_b = clips
        .insert_loaded(
            "alert/siren",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("siren", 880, 400, SAMPLE_RATE, 0.6).expect("tone_b"),
        )
        .expect("insert tone_b");
    let pending_audio = clips.request_load("sfx/pending", AssetKind::AudioClip).expect("pending audio");

    let bus_sfx = AudioBusId(1);
    let bus_alert = AudioBusId(2);
    let bus_missing = AudioBusId(99);

    let mut mixer = AudioMixer::new(2).expect("voice cap 2");
    assert_eq!(mixer.max_voices(), 2);

    // Bus validation errors.
    assert_eq!(
        mixer.define_bus(bus_sfx, BusConfig { gain: 1.0, muted: false, max_voices: 0 }),
        Err(MediaError::InvalidCapacity)
    );
    assert!(matches!(
        mixer.define_bus(bus_sfx, BusConfig { gain: -0.5, muted: false, max_voices: 4 }),
        Err(MediaError::InvalidGain | MediaError::NonFiniteValue)
    ));
    assert!(matches!(
        mixer.define_bus(bus_sfx, BusConfig { gain: f32::NAN, muted: false, max_voices: 4 }),
        Err(MediaError::InvalidGain | MediaError::NonFiniteValue)
    ));

    mixer.define_bus(bus_sfx, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("define sfx");
    mixer.define_bus(bus_alert, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("define alert");

    let mut backend = RecordingAudioBackend::new(true);

    // Missing bus, invalid master/bus gains, non-loaded clip, and invalid voice rejections.
    assert_eq!(mixer.set_bus_gain(bus_missing, 0.5, 0, &mut backend), Err(MediaError::BusNotFound));
    assert_eq!(mixer.set_bus_muted(bus_missing, true, 0, &mut backend), Err(MediaError::BusNotFound));
    assert_eq!(mixer.fade_bus(bus_missing, 0.5, 60, 0, &mut backend), Err(MediaError::BusNotFound));
    assert_eq!(mixer.set_master_gain(-0.5, 0, &mut backend), Err(MediaError::InvalidGain));
    assert!(matches!(
        mixer.set_master_gain(f32::NAN, 0, &mut backend),
        Err(MediaError::InvalidGain | MediaError::NonFiniteValue)
    ));
    assert_eq!(mixer.set_bus_gain(bus_sfx, -0.1, 0, &mut backend), Err(MediaError::InvalidGain));
    assert_eq!(mixer.fade_bus(bus_sfx, -0.2, 60, 0, &mut backend), Err(MediaError::InvalidGain));
    assert_eq!(
        mixer.play(tone_a, AudioPlayParams::oneshot(bus_missing), 0, &clips, &mut backend),
        AudioDecision::RejectedAsset(MediaError::BusNotFound)
    );
    assert_eq!(
        mixer.play(pending_audio, AudioPlayParams::oneshot(bus_sfx), 0, &clips, &mut backend),
        AudioDecision::RejectedAsset(MediaError::AssetNotLoaded)
    );
    assert!(matches!(
        mixer.play(tone_a, AudioPlayParams::oneshot(bus_sfx).with_gain(-1.0), 0, &clips, &mut backend),
        AudioDecision::RejectedAsset(MediaError::InvalidGain | MediaError::NonFiniteValue)
    ));
    assert!(matches!(
        mixer.play(tone_a, AudioPlayParams::oneshot(bus_sfx).with_pitch(0.0), 0, &clips, &mut backend),
        AudioDecision::RejectedAsset(MediaError::InvalidPitch | MediaError::NonFiniteValue)
    ));
    assert_eq!(mixer.stop_voice(VoiceId(777), 0, &mut backend), Err(MediaError::VoiceNotFound));
    assert_eq!(mixer.stop_voice_faded(VoiceId(777), 40, 0, &mut backend), Err(MediaError::VoiceNotFound));

    // Positive master/bus gain adjustments emit BusChanged.
    let _ = mixer.drain_events();
    mixer.set_master_gain(0.9, 1, &mut backend).expect("set_master_gain");
    mixer.set_bus_gain(bus_sfx, 0.85, 1, &mut backend).expect("set_bus_gain");
    let bus_events = mixer.drain_events();
    assert!(bus_events.iter().any(|ev| matches!(ev, AudioEvent::BusChanged { bus, .. } if *bus == AudioBusId::MASTER)));
    assert!(bus_events.iter().any(|ev| matches!(ev, AudioEvent::BusChanged { bus, .. } if *bus == bus_sfx)));
    mixer.set_master_gain(1.0, 2, &mut backend).expect("restore master gain");
    mixer.set_bus_gain(bus_sfx, 1.0, 2, &mut backend).expect("restore sfx gain");

    // Dedup anti-spam cooldown suppression (including pitch & fade-in builders).
    let v1 = extract_voice(
        mixer.play(
            tone_a,
            AudioPlayParams::oneshot(bus_sfx)
                .with_gain(0.9)
                .with_pitch(1.1)
                .with_fade_in(20)
                .with_priority(20)
                .with_dedup(42, 3),
            10,
            &clips,
            &mut backend,
        ),
        "first dedup play",
    );
    assert_eq!(
        mixer.play(
            tone_a,
            AudioPlayParams::oneshot(bus_sfx).with_priority(20).with_dedup(42, 3),
            11,
            &clips,
            &mut backend,
        ),
        AudioDecision::SuppressedDuplicate { dedup_key: 42 }
    );
    assert_eq!(
        mixer.play(
            tone_a,
            AudioPlayParams::oneshot(bus_sfx).with_priority(20).with_dedup(42, 3),
            12,
            &clips,
            &mut backend,
        ),
        AudioDecision::SuppressedDuplicate { dedup_key: 42 }
    );
    assert_eq!(mixer.status(&backend).suppressed_total, 2);

    // Once cooldown (3 ticks: 10 + 3 = 13) elapses, same dedup_key plays again.
    let v2 = extract_voice(
        mixer.play(
            tone_a,
            AudioPlayParams::oneshot(bus_sfx).with_priority(20).with_dedup(42, 3),
            13,
            &clips,
            &mut backend,
        ),
        "post-cooldown play",
    );
    assert_ne!(v1, v2);
    assert_eq!(mixer.active_voices(), 2);
    assert_eq!(mixer.bus_active_voices(bus_sfx), 2);

    // Voice cap = 2 is full: equal or lower priority is rejected; higher priority preempts.
    assert_eq!(
        mixer.play(tone_a, AudioPlayParams::oneshot(bus_sfx).with_priority(20), 14, &clips, &mut backend),
        AudioDecision::RejectedVoiceCap
    );
    assert_eq!(
        mixer.play(tone_a, AudioPlayParams::oneshot(bus_sfx).with_priority(10), 14, &clips, &mut backend),
        AudioDecision::RejectedVoiceCap
    );

    let _ = mixer.drain_events();
    let v_alert = extract_voice(
        mixer.play(tone_b, AudioPlayParams::looping(bus_alert).with_priority(200), 15, &clips, &mut backend),
        "high priority preemption",
    );
    assert_eq!(mixer.active_voices(), 2);
    assert_eq!(mixer.bus_active_voices(bus_alert), 1);
    assert_eq!(mixer.status(&backend).stolen_total, 1);
    let steal_events = mixer.drain_events();
    assert!(
        steal_events.iter().any(|ev| matches!(ev, AudioEvent::Stopped { reason: StopReason::VoiceStolen, .. })),
        "high-priority preemption must emit StopReason::VoiceStolen: {steal_events:?}"
    );

    // Stop the remaining sfx voice first so only v_alert is measured before vs after bus fade.
    let _ = mixer.drain_events();
    assert_eq!(mixer.stop_bus(bus_sfx, 16, &mut backend), 1);
    assert_eq!(mixer.bus_active_voices(bus_sfx), 0);
    assert_eq!(mixer.bus_active_voices(bus_alert), 1);
    assert!(
        mixer.drain_events().iter().any(|ev| matches!(ev, AudioEvent::Stopped { reason: StopReason::BusStopped, .. }))
    );

    // Advance one tick into the steady-state plateau of the 400 ms tone, measure peak, then fade_bus to 0.2.
    mixer.advance(STEP_MS, 16, &clips, &mut backend);
    let pcm_full = mixer.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("pcm before fade");
    let peak_before_fade = pcm_peak(&pcm_full);
    assert!(peak_before_fade > 0);

    mixer.fade_bus(bus_alert, 0.2, 80, 17, &mut backend).expect("fade_bus");
    for tick in 17..=20_u64 {
        mixer.advance(STEP_MS, tick, &clips, &mut backend);
    }
    let pcm_faded = mixer.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("pcm after fade");
    let peak_after_fade = pcm_peak(&pcm_faded);
    assert!(peak_after_fade > 0, "faded bus at 0.2 gain should remain audible");
    assert!(
        peak_after_fade < peak_before_fade,
        "faded bus peak ({peak_after_fade}) must be strictly below initial peak ({peak_before_fade})"
    );
    assert!(
        backend.ops.iter().any(|op| matches!(op, RecordedBackendOp::UpdateGain { voice, .. } if *voice == v_alert)),
        "fade_bus must push gain updates to backend"
    );

    // stop_voice_faded fades out over 60 ms and stops automatically on completion.
    let _ = mixer.drain_events();
    mixer.stop_voice_faded(v_alert, 60, 21, &mut backend).expect("stop_voice_faded");
    mixer.advance(STEP_MS, 22, &clips, &mut backend);
    assert_eq!(mixer.active_voices(), 1, "voice should still be fading after 20 ms of 60 ms");
    mixer.advance(STEP_MS, 23, &clips, &mut backend);
    mixer.advance(STEP_MS, 24, &clips, &mut backend);
    assert_eq!(mixer.active_voices(), 0, "voice must stop once fade_out completes");
    assert!(mixer.drain_events().iter().any(|ev| matches!(ev, AudioEvent::Stopped { voice, .. } if *voice == v_alert)));

    // Explicit stop_voice immediately stops a single live voice with StopReason::ExplicitVoice.
    let v_explicit = extract_voice(
        mixer.play(tone_a, AudioPlayParams::looping(bus_sfx), 25, &clips, &mut backend),
        "play for explicit stop",
    );
    let _ = mixer.drain_events();
    mixer.stop_voice(v_explicit, 25, &mut backend).expect("stop_voice");
    assert_eq!(mixer.active_voices(), 0);
    assert!(mixer.drain_events().iter().any(|ev| matches!(
        ev,
        AudioEvent::Stopped { voice, reason: StopReason::ExplicitVoice, .. } if *voice == v_explicit
    )));

    // Unloading an active clip cleanly retires its live voice on advance.
    let v_unloaded = extract_voice(
        mixer.play(tone_a, AudioPlayParams::looping(bus_sfx), 26, &clips, &mut backend),
        "play before unload",
    );
    let _ = mixer.drain_events();
    clips.unload(tone_a).expect("unload playing clip");
    mixer.advance(STEP_MS, 27, &clips, &mut backend);
    assert_eq!(mixer.active_voices(), 0);
    assert!(
        mixer.drain_events().iter().any(|ev| matches!(
            ev,
            AudioEvent::Stopped { voice, reason: StopReason::AssetUnloaded, .. } if *voice == v_unloaded
        )),
        "unloading clip must stop voice with StopReason::AssetUnloaded"
    );

    // stop_all and reset_generation cleanly clear live voices.
    let _v_a =
        extract_voice(mixer.play(tone_b, AudioPlayParams::looping(bus_alert), 28, &clips, &mut backend), "play a");
    let _v_b = extract_voice(mixer.play(tone_b, AudioPlayParams::looping(bus_sfx), 28, &clips, &mut backend), "play b");
    let _ = mixer.drain_events();
    assert_eq!(mixer.stop_all(29, &mut backend), 2);
    assert_eq!(mixer.active_voices(), 0);
    assert!(
        mixer.drain_events().iter().any(|ev| matches!(ev, AudioEvent::Stopped { reason: StopReason::StopAll, .. }))
    );

    let _v_gen = extract_voice(
        mixer.play(tone_b, AudioPlayParams::looping(bus_alert).with_dedup(999, 50), 30, &clips, &mut backend),
        "play before reset_generation",
    );
    let _ = mixer.drain_events();
    mixer.reset_generation(31, &mut backend);
    assert_eq!(mixer.active_voices(), 0);
    // Dedup cooldown from prior generation must not suppress the new generation.
    let v_new_gen =
        mixer.play(tone_b, AudioPlayParams::oneshot(bus_alert).with_dedup(999, 50), 32, &clips, &mut backend);
    assert!(matches!(v_new_gen, AudioDecision::Played(_)));
}

#[test]
fn audio_headless_no_device_path_and_four_layer_honesty_gate() {
    let mut clips: AssetStore<AudioClip> = AssetStore::new(8).expect("audio store");
    let tone = clips
        .insert_loaded(
            "cue/tone",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("tone", 440, 100, SAMPLE_RATE, 0.5).expect("tone"),
        )
        .expect("insert tone");

    let bus_main = AudioBusId(1);

    // Part A: NullAudioBackend (headless no-device) must degrade honestly with zero errors.
    let mut headless_mixer = AudioMixer::new(4).expect("headless mixer");
    headless_mixer.define_bus(bus_main, BusConfig::default()).expect("define bus");
    let mut null_backend = NullAudioBackend::default();
    assert_eq!(null_backend.backend_name(), "null-headless");
    assert!(!null_backend.device_available());

    let v1 = extract_voice(
        headless_mixer.play(tone, AudioPlayParams::oneshot(bus_main).with_dedup(7, 5), 1, &clips, &mut null_backend),
        "headless play 1",
    );
    assert_eq!(
        headless_mixer.play(tone, AudioPlayParams::oneshot(bus_main).with_dedup(7, 5), 2, &clips, &mut null_backend),
        AudioDecision::SuppressedDuplicate { dedup_key: 7 }
    );

    let started_events = headless_mixer.drain_events();
    let started = started_events
        .iter()
        .find_map(|ev| match *ev {
            AudioEvent::Started { voice, device_output, degraded_no_device, .. } if voice == v1 => {
                Some((device_output, degraded_no_device))
            }
            _ => None,
        })
        .expect("Started event for headless voice");
    assert!(!started.0, "NullAudioBackend MUST report device_output == false");
    assert!(started.1, "NullAudioBackend MUST report degraded_no_device == true");

    // Offline soft-mix renders real non-zero PCM frames without EVER claiming device_output.
    let pcm_unmuted = headless_mixer.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("render unmuted pcm");
    assert_eq!(pcm_unmuted.len(), FRAMES_PER_STEP);
    assert!(pcm_peak(&pcm_unmuted) > 0, "unmuted offline soft-mix must produce non-zero PCM");

    // Invalid sample rate on render_pcm_step is rejected cleanly.
    assert_eq!(headless_mixer.render_pcm_step(STEP_MS, 4_000, &clips), Err(MediaError::InvalidSampleRate));
    assert_eq!(headless_mixer.render_pcm_step(STEP_MS, 200_000, &clips), Err(MediaError::InvalidSampleRate));

    let st_null: AudioStatus = headless_mixer.status(&null_backend);
    assert!(!st_null.device_available);
    assert!(st_null.degraded);
    assert_eq!(st_null.active_voices, 1);
    assert_eq!(st_null.event_triggered, 2);
    assert_eq!(st_null.scheduled_voice, 1);
    assert_eq!(st_null.rendered_pcm_frames, FRAMES_PER_STEP as u64);
    assert_eq!(st_null.device_output_voices, 0, "headless path MUST NEVER claim device_output_voices > 0");
    assert_eq!(st_null.suppressed_total, 1);

    // Muting produces all-zero PCM while STILL progressing voice timing to natural completion.
    headless_mixer.set_bus_muted(bus_main, true, 2, &mut null_backend).expect("mute bus");
    let pcm_bus_muted = headless_mixer.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("render bus-muted pcm");
    assert_eq!(pcm_bus_muted.len(), FRAMES_PER_STEP);
    assert!(pcm_bus_muted.iter().all(|&s| s == 0), "bus-muted PCM must be strictly all-zero");

    headless_mixer.set_bus_muted(bus_main, false, 2, &mut null_backend).expect("unmute bus");
    headless_mixer.set_master_muted(true, 2, &mut null_backend);
    let pcm_master_muted =
        headless_mixer.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("render master-muted pcm");
    assert_eq!(pcm_master_muted.len(), FRAMES_PER_STEP);
    assert!(pcm_master_muted.iter().all(|&s| s == 0), "master-muted PCM must be strictly all-zero");

    // Advance 5 steps of 20 ms (= 100 ms duration) while master-muted: voice must finish cleanly.
    for tick in 3..=7_u64 {
        headless_mixer.advance(STEP_MS, tick, &clips, &mut null_backend);
    }
    assert_eq!(headless_mixer.active_voices(), 0);
    let finish_events = headless_mixer.drain_events();
    assert!(
        finish_events.iter().any(|ev| matches!(ev, AudioEvent::Finished { voice, .. } if *voice == v1)),
        "muted oneshot voice must still progress and emit AudioEvent::Finished"
    );
    let st_after = headless_mixer.status(&null_backend);
    assert_eq!(st_after.finished_total, 1);
    assert_eq!(st_after.device_output_voices, 0);
    assert!(null_backend.starts_seen >= 1);

    // Part B: RecordingAudioBackend(false) vs RecordingAudioBackend(true) honesty contrast
    // + deterministic PCM equality across repeated runs.
    let run_recording = |device_available: bool| {
        let mut m = AudioMixer::new(4).expect("rec mixer");
        m.define_bus(bus_main, BusConfig::default()).expect("bus");
        let mut rec = RecordingAudioBackend::new(device_available);
        assert_eq!(rec.device_available(), device_available);
        let _v = extract_voice(m.play(tone, AudioPlayParams::oneshot(bus_main), 1, &clips, &mut rec), "rec play");
        let mut all_pcm = Vec::new();
        for tick in 1..=5_u64 {
            let mut step_pcm = m.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("render step");
            all_pcm.append(&mut step_pcm);
            m.advance(STEP_MS, tick, &clips, &mut rec);
        }
        let status = m.status(&rec);
        let events = m.drain_events();
        (status, events, all_pcm, rec)
    };

    let (st_no_dev, ev_no_dev, pcm_no_dev_1, rec_no_dev) = run_recording(false);
    let (_, _, pcm_no_dev_2, _) = run_recording(false);
    let (st_dev, ev_dev, pcm_dev, rec_dev) = run_recording(true);

    assert_eq!(rec_no_dev.backend_name(), "recording-no-device");
    assert_eq!(rec_dev.backend_name(), "recording-virtual-device");

    assert!(st_no_dev.degraded);
    assert!(!st_no_dev.device_available);
    assert_eq!(st_no_dev.device_output_voices, 0);
    assert!(
        ev_no_dev
            .iter()
            .any(|ev| matches!(ev, AudioEvent::Started { device_output: false, degraded_no_device: true, .. }))
    );

    assert!(!st_dev.degraded);
    assert!(st_dev.device_available);
    assert_eq!(st_dev.device_output_voices, st_dev.scheduled_voice);
    assert!(
        ev_dev
            .iter()
            .any(|ev| matches!(ev, AudioEvent::Started { device_output: true, degraded_no_device: false, .. }))
    );

    // Offline PCM soft-mix is 100% deterministic across repeated runs and backend availability.
    assert_eq!(pcm_no_dev_1, pcm_no_dev_2);
    assert_eq!(pcm_no_dev_1, pcm_dev);
    assert_eq!(pcm_no_dev_1.len(), FRAMES_PER_STEP * 5);
    assert!(pcm_peak(&pcm_no_dev_1) > 0);
}

#[test]
fn audio_mixer_serde_roundtrip_matches_unbroken_run_bit_for_bit() {
    let mut clips: AssetStore<AudioClip> = AssetStore::new(8).expect("audio store");
    let bgm_h = clips
        .insert_loaded(
            "music/loop",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("bgm", 220, 200, SAMPLE_RATE, 0.25).expect("bgm"),
        )
        .expect("insert bgm");
    let sfx_h = clips
        .insert_loaded(
            "sfx/ping",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("ping", 660, 140, SAMPLE_RATE, 0.45).expect("sfx"),
        )
        .expect("insert sfx");

    let bus_bgm = AudioBusId(1);
    let bus_sfx = AudioBusId(2);

    let init_pair = || {
        let mut mixer = AudioMixer::new(8).expect("mixer");
        mixer.define_bus(bus_bgm, BusConfig { gain: 0.8, muted: false, max_voices: 4 }).expect("bgm bus");
        mixer.define_bus(bus_sfx, BusConfig { gain: 1.0, muted: false, max_voices: 4 }).expect("sfx bus");
        let mut backend = RecordingAudioBackend::new(false);
        let _bgm = extract_voice(mixer.play(bgm_h, AudioPlayParams::looping(bus_bgm), 1, &clips, &mut backend), "bgm");
        let v_fade = extract_voice(
            mixer.play(sfx_h, AudioPlayParams::oneshot(bus_sfx).with_dedup(55, 4), 1, &clips, &mut backend),
            "sfx",
        );
        mixer.fade_bus(bus_bgm, 0.3, 120, 2, &mut backend).expect("fade bgm");
        mixer.stop_voice_faded(v_fade, 80, 2, &mut backend).expect("fade sfx");
        (mixer, backend)
    };

    let (mut unbroken, mut backend_a) = init_pair();
    let (mut twin, mut backend_b) = init_pair();

    // Advance both twins to mid-playback snapshot tick 3 (mid-fade and mid-cooldown).
    for tick in 1..=3_u64 {
        let pcm_a = unbroken.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("pcm_a pre");
        let pcm_b = twin.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("pcm_b pre");
        assert_eq!(pcm_a, pcm_b);
        unbroken.advance(STEP_MS, tick, &clips, &mut backend_a);
        twin.advance(STEP_MS, tick, &clips, &mut backend_b);
        assert_eq!(unbroken.drain_events(), twin.drain_events());
        assert_eq!(unbroken.digest(), twin.digest());
    }

    // Serialize mid-playback and deserialize into a fresh AudioMixer.
    let encoded = serde_json::to_string(&twin).expect("serialize AudioMixer");
    let mut restored: AudioMixer = serde_json::from_str(&encoded).expect("deserialize AudioMixer");
    assert_eq!(restored, twin);
    assert_eq!(restored.digest(), unbroken.digest());

    // Continue both runs across ticks 4..=20 including cooldown boundary and post-fade playback.
    for tick in 4..=20_u64 {
        if tick == 4 || tick == 6 || tick == 12 {
            let dec_a =
                unbroken.play(sfx_h, AudioPlayParams::oneshot(bus_sfx).with_dedup(55, 4), tick, &clips, &mut backend_a);
            let dec_b =
                restored.play(sfx_h, AudioPlayParams::oneshot(bus_sfx).with_dedup(55, 4), tick, &clips, &mut backend_b);
            assert_eq!(dec_b, dec_a, "play decision diverged at tick {tick}");
        }
        let pcm_a = unbroken.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("pcm_a post");
        let pcm_b = restored.render_pcm_step(STEP_MS, SAMPLE_RATE, &clips).expect("pcm_b post");
        assert_eq!(pcm_b, pcm_a, "PCM diverged at tick {tick}");

        unbroken.advance(STEP_MS, tick, &clips, &mut backend_a);
        restored.advance(STEP_MS, tick, &clips, &mut backend_b);

        assert_eq!(restored.drain_events(), unbroken.drain_events(), "audio events diverged at tick {tick}");
        assert_eq!(restored.status(&backend_b), unbroken.status(&backend_a), "status diverged at tick {tick}");
        assert_eq!(restored.digest(), unbroken.digest(), "audio digest diverged at tick {tick}");
    }
    assert_eq!(backend_b.ops, backend_a.ops);
}

// ============================================================================
// 4. Unified MediaRuntime & Dual-Gameplay Black-Box Harnesses
// ============================================================================

#[test]
fn media_runtime_construction_procedural_builders_and_generation_reset() {
    assert!(matches!(MediaRuntime::new(0, 8, 8), Err(MediaError::InvalidCapacity)));
    assert!(matches!(MediaRuntime::new(8, 0, 8), Err(MediaError::InvalidCapacity)));
    assert!(matches!(MediaRuntime::new(8, 8, 0), Err(MediaError::InvalidCapacity)));

    // Procedural WAV builder round-trips cleanly through AudioClip::from_wav_bytes.
    let spec = ProceduralToneSpec { freq_hz: 523, duration_ms: 100, sample_rate: SAMPLE_RATE, amplitude: 0.5 };
    let wav_bytes = build_procedural_wav("proc_chime", spec).expect("build_procedural_wav");
    let decoded = AudioClip::from_wav_bytes("proc_chime", &wav_bytes).expect("decode procedural wav");
    assert_eq!(decoded.sample_rate, SAMPLE_RATE);
    assert_eq!(decoded.channels, 1);
    assert_eq!(decoded.duration_ms, 100);
    assert!(pcm_peak(&decoded.samples) > 0);

    // Invalid procedural tone specs are rejected.
    assert_eq!(
        build_procedural_wav("zero", ProceduralToneSpec { duration_ms: 0, ..spec }),
        Err(MediaError::InvalidDuration)
    );
    assert_eq!(
        build_procedural_wav("bad_sr", ProceduralToneSpec { sample_rate: 1_000, ..spec }),
        Err(MediaError::InvalidSampleRate)
    );
    assert!(matches!(
        build_procedural_wav("neg_amp", ProceduralToneSpec { amplitude: -0.5, ..spec }),
        Err(MediaError::InvalidGain | MediaError::NonFiniteValue)
    ));

    // Procedural pulse clip builder produces a valid 3-keyframe clip with peak marker.
    let pulse = build_pulse_clip("recoil", PropertyTarget(7), 100, 40, 2.5, 701).expect("build_pulse_clip");
    assert!(pulse.validate().is_ok());
    assert_eq!(pulse.duration_ms, 100);
    assert_eq!(pulse.curves.len(), 1);
    assert_eq!(pulse.curves[0].keyframes.len(), 3);
    assert_eq!(pulse.markers.len(), 1);
    assert_eq!(pulse.markers[0].time_ms, 40);
    assert_eq!(pulse.markers[0].event_id, 701);
    assert_approx(pulse.curves[0].sample(40.0), 2.5, EPS, "pulse peak");

    // Invalid pulse clip parameters are rejected.
    assert_eq!(build_pulse_clip("d0", PropertyTarget(7), 0, 0, 1.0, 1), Err(MediaError::InvalidDuration));
    assert!(build_pulse_clip("p0", PropertyTarget(7), 100, 0, 1.0, 1).is_err());
    assert!(build_pulse_clip("p_end", PropertyTarget(7), 100, 100, 1.0, 1).is_err());
    assert!(build_pulse_clip("p_oob", PropertyTarget(7), 100, 120, 1.0, 1).is_err());
    assert_eq!(build_pulse_clip("nan_v", PropertyTarget(7), 100, 40, f32::NAN, 1), Err(MediaError::NonFiniteValue));

    // MediaRuntime::reset_generation with unload_assets=false vs true.
    let mut rt = MediaRuntime::new(16, 16, 16).expect("runtime");
    let bus = AudioBusId(1);
    rt.audio.define_bus(bus, BusConfig::default()).expect("bus");
    let anim_h = rt.anim_assets.insert_loaded("pulse", AssetKind::AnimationClip, pulse).expect("insert pulse");
    let audio_h = rt.audio_assets.insert_loaded("chime", AssetKind::AudioClip, decoded).expect("insert chime");

    let mut backend = NullAudioBackend::default();
    rt.animations.play(anim_h, AnimPlayConfig::looping(), &rt.anim_assets).expect("play anim");
    let _v = extract_voice(
        rt.audio.play(audio_h, AudioPlayParams::looping(bus), 1, &rt.audio_assets, &mut backend),
        "play audio",
    );

    // Keep persistent assets while resetting runtime playback state.
    rt.reset_generation(2, false, &mut backend);
    assert_eq!(rt.animations.active_count(), 0);
    assert_eq!(rt.audio.active_voices(), 0);
    assert_eq!(rt.anim_assets.state(anim_h), LoadState::Loaded);
    assert_eq!(rt.audio_assets.state(audio_h), LoadState::Loaded);

    // Full generation reset unloads both asset stores as well.
    rt.reset_generation(3, true, &mut backend);
    assert_eq!(rt.anim_assets.state(anim_h), LoadState::Unloaded);
    assert_eq!(rt.audio_assets.state(audio_h), LoadState::Unloaded);
}

// ----------------------------------------------------------------------------
// Dual-Gameplay Scenario A: Tactical RTS Match Lifecycle
// ----------------------------------------------------------------------------

const RTS_BUS_SFX: AudioBusId = AudioBusId(1);
const RTS_BUS_ALERT: AudioBusId = AudioBusId(2);
const RTS_BUS_MUSIC: AudioBusId = AudioBusId(3);

struct RtsTickRecord {
    tick: u64,
    output: MediaStepOutput,
    pcm: Vec<i16>,
    anim_digest: u64,
    audio_digest: u64,
    runtime_digest: u64,
}

struct RtsManifest {
    build_anim: AssetHandle<AnimationClip>,
    attack_anim: AssetHandle<AnimationClip>,
    fire_sfx: AssetHandle<AudioClip>,
    alert_sfx: AssetHandle<AudioClip>,
    music_loop: AssetHandle<AudioClip>,
}

struct RtsRunResult {
    records: Vec<RtsTickRecord>,
    restored_tail: Option<Vec<RtsTickRecord>>,
    end_digest: u64,
}

fn load_rts_manifest(rt: &mut MediaRuntime) -> RtsManifest {
    let build_clip = AnimationClip {
        name: "structure_construct".into(),
        duration_ms: 200,
        curves: vec![AnimationCurve {
            target: PropertyTarget(101),
            interpolation: Interpolation::SmoothStep,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 200, value: 1.0 }],
        }],
        markers: vec![AnimationMarker { time_ms: 200, event_id: 1_001, tag: "build_done".into() }],
    };
    let attack_clip =
        build_pulse_clip("turret_volley", PropertyTarget(102), 100, 40, 1.0, 1_002).expect("attack pulse clip");

    let fire_wav = build_procedural_wav(
        "cannon_fire",
        ProceduralToneSpec { freq_hz: 320, duration_ms: 80, sample_rate: SAMPLE_RATE, amplitude: 0.45 },
    )
    .expect("fire wav");
    let alert_wav = build_procedural_wav(
        "perimeter_alert",
        ProceduralToneSpec { freq_hz: 960, duration_ms: 160, sample_rate: SAMPLE_RATE, amplitude: 0.65 },
    )
    .expect("alert wav");
    let music_wav = build_procedural_wav(
        "command_theme",
        ProceduralToneSpec { freq_hz: 180, duration_ms: 240, sample_rate: SAMPLE_RATE, amplitude: 0.2 },
    )
    .expect("music wav");

    let build_anim =
        rt.anim_assets.insert_loaded("rts/anim/build", AssetKind::AnimationClip, build_clip).expect("build");
    let attack_anim =
        rt.anim_assets.insert_loaded("rts/anim/attack", AssetKind::AnimationClip, attack_clip).expect("attack");
    let fire_sfx = rt
        .audio_assets
        .insert_loaded(
            "rts/audio/fire",
            AssetKind::AudioClip,
            AudioClip::from_wav_bytes("cannon_fire", &fire_wav).expect("decode fire"),
        )
        .expect("fire");
    let alert_sfx = rt
        .audio_assets
        .insert_loaded(
            "rts/audio/alert",
            AssetKind::AudioClip,
            AudioClip::from_wav_bytes("perimeter_alert", &alert_wav).expect("decode alert"),
        )
        .expect("alert");
    let music_loop = rt
        .audio_assets
        .insert_loaded(
            "rts/audio/music",
            AssetKind::AudioClip,
            AudioClip::from_wav_bytes("command_theme", &music_wav).expect("decode music"),
        )
        .expect("music");

    // Dedup handle check on active manifest key.
    let dup = rt.anim_assets.request_load("rts/anim/attack", AssetKind::AnimationClip).expect("dedup attack");
    assert_eq!(dup, attack_anim);
    assert_eq!(rt.anim_assets.release(dup), Ok(false));

    RtsManifest { build_anim, attack_anim, fire_sfx, alert_sfx, music_loop }
}

fn drive_rts_tick(
    rt: &mut MediaRuntime,
    manifest: &RtsManifest,
    tick: u64,
    backend: &mut dyn AudioBackend,
    dedup_suppressions: &mut usize,
) -> RtsTickRecord {
    // Mid-match live asset hot-reload of attack animation clip at tick 10 (before snapshot).
    if tick == 10 {
        let upgraded =
            build_pulse_clip("turret_volley", PropertyTarget(102), 100, 40, 2.0, 1_002).expect("upgraded attack clip");
        let new_ver = rt.anim_assets.reload(manifest.attack_anim, upgraded).expect("hot reload attack");
        assert!(new_ver >= 2);
    }

    // Spam burst at ticks 18..=20 to exercise SFX dedup cooldown + voice cap preemption.
    if (18..=20).contains(&tick) {
        for _ in 0..3 {
            let dec = rt.audio.play(
                manifest.fire_sfx,
                AudioPlayParams::oneshot(RTS_BUS_SFX).with_priority(30).with_dedup(700, 2),
                tick,
                &rt.audio_assets,
                backend,
            );
            if matches!(dec, AudioDecision::SuppressedDuplicate { dedup_key: 700 }) {
                *dedup_suppressions += 1;
            }
        }
    }
    if tick == 19 {
        // Fill remaining low-priority voice slot, duck music bus, then preempt with high-priority alert.
        let _ = rt.audio.play(
            manifest.fire_sfx,
            AudioPlayParams::oneshot(RTS_BUS_SFX).with_priority(30).with_dedup(702, 2),
            tick,
            &rt.audio_assets,
            backend,
        );
        rt.audio.fade_bus(RTS_BUS_MUSIC, 0.25, 60, tick, backend).expect("duck music");
        let alert_dec = rt.audio.play(
            manifest.alert_sfx,
            AudioPlayParams::oneshot(RTS_BUS_ALERT).with_priority(240),
            tick,
            &rt.audio_assets,
            backend,
        );
        assert!(matches!(alert_dec, AudioDecision::Played(_)), "high-priority alert must preempt when full");
    }

    let pcm = rt.audio.render_pcm_step(STEP_MS, SAMPLE_RATE, &rt.audio_assets).expect("rts pcm");
    let output = rt.step(STEP_MS, tick, 8, backend).expect("rts step");

    // Synchronize audio triggers directly from deterministic animation keyframe markers.
    for anim_ev in &output.animation_events {
        if anim_ev.event_id == 1_002 {
            let _ = rt.audio.play(
                manifest.fire_sfx,
                AudioPlayParams::oneshot(RTS_BUS_SFX).with_priority(80).with_dedup(701, 2),
                tick,
                &rt.audio_assets,
                backend,
            );
        }
    }

    RtsTickRecord {
        tick,
        output,
        pcm,
        anim_digest: rt.animations.digest(),
        audio_digest: rt.audio.digest(),
        runtime_digest: rt.digest(),
    }
}

fn run_rts_scenario(snapshot_tick: Option<u64>) -> RtsRunResult {
    let mut rt = MediaRuntime::new(32, 16, 4).expect("rts runtime");
    rt.audio.define_bus(RTS_BUS_SFX, BusConfig { gain: 1.0, muted: false, max_voices: 3 }).expect("sfx bus");
    rt.audio.define_bus(RTS_BUS_ALERT, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("alert bus");
    rt.audio.define_bus(RTS_BUS_MUSIC, BusConfig { gain: 0.7, muted: false, max_voices: 1 }).expect("music bus");

    let manifest = load_rts_manifest(&mut rt);
    let mut backend = RecordingAudioBackend::new(false);

    // Start construction animation, looping volley animation, and background command music.
    let _build_inst =
        rt.animations.play(manifest.build_anim, AnimPlayConfig::default(), &rt.anim_assets).expect("build");
    let _attack_inst =
        rt.animations.play(manifest.attack_anim, AnimPlayConfig::looping(), &rt.anim_assets).expect("attack");
    let _music_voice = extract_voice(
        rt.audio.play(
            manifest.music_loop,
            AudioPlayParams::looping(RTS_BUS_MUSIC).with_priority(150),
            0,
            &rt.audio_assets,
            &mut backend,
        ),
        "rts music",
    );

    let mut records = Vec::new();
    let mut saved_snapshot: Option<(String, String)> = None;
    let mut fire_events_seen = 0_usize;
    let mut build_complete_seen = false;
    let mut dedup_suppressions = 0_usize;

    for tick in 1..=35_u64 {
        let rec = drive_rts_tick(&mut rt, &manifest, tick, &mut backend, &mut dedup_suppressions);
        for anim_ev in &rec.output.animation_events {
            if anim_ev.event_id == 1_001 {
                build_complete_seen = true;
            }
            if anim_ev.event_id == 1_002 {
                fire_events_seen += 1;
            }
        }
        records.push(rec);

        if snapshot_tick == Some(tick) {
            let anim_json = serde_json::to_string(&rt.animations).expect("serialize rts animations");
            let audio_json = serde_json::to_string(&rt.audio).expect("serialize rts audio");
            saved_snapshot = Some((anim_json, audio_json));
        }
    }

    assert!(build_complete_seen, "RTS construction marker must fire");
    assert!(fire_events_seen >= 6, "RTS volley keyframe marker must fire repeatedly");
    assert!(dedup_suppressions > 0, "RTS anti-spam dedup cooldown must suppress bursts");
    assert!(rt.audio.status(&backend).stolen_total >= 1, "RTS alert must preempt under voice cap");
    assert!(rt.audio.status(&backend).degraded);
    assert_eq!(rt.audio.status(&backend).device_output_voices, 0);

    let end_digest = rt.digest();

    // End-of-match generation reset cleans everything.
    rt.reset_generation(36, true, &mut backend);
    assert_eq!(rt.animations.active_count(), 0);
    assert_eq!(rt.audio.active_voices(), 0);
    assert_eq!(rt.anim_assets.stats().loaded, 0);
    assert_eq!(rt.audio_assets.stats().loaded, 0);

    // If a mid-match snapshot was captured, restore into a brand-new MediaRuntime and finish ticks.
    let restored_tail = saved_snapshot.map(|(anim_json, audio_json)| {
        let snap_t = snapshot_tick.expect("snapshot tick");
        let mut rt2 = MediaRuntime::new(32, 16, 4).expect("restored rts runtime");
        let manifest2 = load_rts_manifest(&mut rt2);
        // Replay the pre-snapshot hot-reload on the persistent asset store so version and payload match.
        let upgraded =
            build_pulse_clip("turret_volley", PropertyTarget(102), 100, 40, 2.0, 1_002).expect("upgraded attack clip");
        rt2.anim_assets.reload(manifest2.attack_anim, upgraded).expect("sync manifest reload");
        assert_eq!(manifest2.attack_anim.id(), manifest.attack_anim.id());
        assert_eq!(manifest2.fire_sfx.id(), manifest.fire_sfx.id());

        rt2.animations = serde_json::from_str(&anim_json).expect("restore rts animations");
        rt2.audio = serde_json::from_str(&audio_json).expect("restore rts audio");
        let mut backend2 = RecordingAudioBackend::new(false);
        let mut restored_suppressions = 0_usize;

        let mut tail = Vec::new();
        for tick in (snap_t + 1)..=35_u64 {
            let rec = drive_rts_tick(&mut rt2, &manifest2, tick, &mut backend2, &mut restored_suppressions);
            tail.push(rec);
        }
        tail
    });

    RtsRunResult { records, restored_tail, end_digest }
}

#[test]
fn dual_gameplay_scenario_a_tactical_rts_determinism_and_mid_match_restore() {
    let run1 = run_rts_scenario(Some(15));
    let run2 = run_rts_scenario(None);

    // Cross-run bitwise determinism across all 35 ticks.
    assert_eq!(run1.end_digest, run2.end_digest);
    assert_eq!(run1.records.len(), run2.records.len());
    for (a, b) in run1.records.iter().zip(&run2.records) {
        assert_eq!(a.tick, b.tick);
        assert_eq!(a.output.animation_events, b.output.animation_events);
        assert_eq!(a.output.audio_events, b.output.audio_events);
        assert_maps_bit_equal(&a.output.sampled_properties, &b.output.sampled_properties, "rts twin");
        assert_eq!(a.pcm, b.pcm);
        assert_eq!(a.runtime_digest, b.runtime_digest);
    }

    // Mid-match serialize/restore continuation matches unbroken run bit-for-bit on ticks 16..=35.
    let tail = run1.restored_tail.expect("restored tail present");
    let expected_tail = &run1.records[15..];
    assert_eq!(tail.len(), expected_tail.len());
    for (restored_rec, unbroken_rec) in tail.iter().zip(expected_tail) {
        assert_eq!(restored_rec.tick, unbroken_rec.tick);
        assert_eq!(restored_rec.output.animation_events, unbroken_rec.output.animation_events);
        assert_eq!(restored_rec.output.audio_events, unbroken_rec.output.audio_events);
        assert_maps_bit_equal(
            &restored_rec.output.sampled_properties,
            &unbroken_rec.output.sampled_properties,
            &format!("rts restore tick {}", restored_rec.tick),
        );
        assert_eq!(restored_rec.pcm, unbroken_rec.pcm, "rts restored PCM mismatch at tick {}", restored_rec.tick);
        assert_eq!(restored_rec.anim_digest, unbroken_rec.anim_digest);
        assert_eq!(restored_rec.audio_digest, unbroken_rec.audio_digest);
        assert_eq!(restored_rec.runtime_digest, unbroken_rec.runtime_digest);
    }
}

// ----------------------------------------------------------------------------
// Dual-Gameplay Scenario B: Non-Combat Evacuation Rescue Loop
// ----------------------------------------------------------------------------

struct EvacRunSummary {
    step_digests: Vec<u64>,
    step_pcms: Vec<Vec<i16>>,
    checkpoint_events: Vec<AnimationEventFired>,
    muted_ticks_all_zero: bool,
    final_status: AudioStatus,
    final_digest: u64,
}

fn run_evacuation_scenario() -> EvacRunSummary {
    const BUS_SIREN: AudioBusId = AudioBusId(10);
    const BUS_RESCUE: AudioBusId = AudioBusId(11);

    let mut rt = MediaRuntime::new(32, 16, 8).expect("evac runtime");
    rt.audio.define_bus(BUS_SIREN, BusConfig { gain: 0.9, muted: false, max_voices: 4 }).expect("siren bus");
    rt.audio.define_bus(BUS_RESCUE, BusConfig { gain: 0.8, muted: false, max_voices: 4 }).expect("rescue bus");

    // Load scenario bundle asynchronously and wait for deterministic commit via MediaRuntime::step.
    let stride_h = rt
        .anim_assets
        .load_async("evac/anim/rescuer_stride", AssetKind::AnimationClip, || {
            let mut clip = make_ramp_clip("rescuer_stride", PropertyTarget(201), 120, 0.0, 2.0, Interpolation::Linear);
            clip.markers.push(AnimationMarker { time_ms: 60, event_id: 2_001, tag: "checkpoint_ping".into() });
            Ok(clip)
        })
        .expect("async stride");
    let carry_h = rt
        .anim_assets
        .load_async("evac/anim/carry_cycle", AssetKind::AnimationClip, || {
            Ok(make_ramp_clip("carry_cycle", PropertyTarget(201), 120, 2.0, 4.0, Interpolation::SmoothStep))
        })
        .expect("async carry");
    let sway_h = rt
        .anim_assets
        .load_async("evac/anim/breathing_sway", AssetKind::AnimationClip, || {
            Ok(make_ramp_clip("breathing_sway", PropertyTarget(201), 100, -0.25, 0.25, Interpolation::Linear))
        })
        .expect("async sway");
    let sector1_h = rt
        .anim_assets
        .load_async("evac/anim/sector1_beacon", AssetKind::AnimationClip, || {
            Ok(make_constant_clip("sector1_beacon", PropertyTarget(202), 100, 5.0))
        })
        .expect("async sector1");

    let siren_h = rt
        .audio_assets
        .load_async("evac/audio/aftershock_siren", AssetKind::AudioClip, || {
            let wav = build_procedural_wav(
                "aftershock_siren",
                ProceduralToneSpec { freq_hz: 740, duration_ms: 160, sample_rate: SAMPLE_RATE, amplitude: 0.55 },
            )
            .map_err(|_| AssetError::DecodeError)?;
            AudioClip::from_wav_bytes("aftershock_siren", &wav)
        })
        .expect("async siren");
    let debris_h = rt
        .audio_assets
        .load_async("evac/audio/debris_clear", AssetKind::AudioClip, || {
            let wav = build_procedural_wav(
                "debris_clear",
                ProceduralToneSpec { freq_hz: 260, duration_ms: 120, sample_rate: SAMPLE_RATE, amplitude: 0.5 },
            )
            .map_err(|_| AssetError::DecodeError)?;
            AudioClip::from_wav_bytes("debris_clear", &wav)
        })
        .expect("async debris");

    let mut null_backend = NullAudioBackend::default();

    // Poll until all 4 anim assets and 2 audio assets are committed cleanly.
    for _ in 0..1_000 {
        let _ = rt.step(0, 0, 16, &mut null_backend).expect("poll step");
        if rt.anim_assets.stats().loaded == 4 && rt.audio_assets.stats().loaded == 2 {
            break;
        }
        thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(rt.anim_assets.stats().loaded, 4);
    assert_eq!(rt.audio_assets.stats().loaded, 2);
    let _ = rt.anim_assets.drain_events();
    let _ = rt.audio_assets.drain_events();

    // Start Sector 1 evacuation: stride loop, additive sway overlay, sector beacon, and siren.
    let stride_inst = rt.animations.play(stride_h, AnimPlayConfig::looping(), &rt.anim_assets).expect("stride");
    let _sway_inst = rt
        .animations
        .play(sway_h, AnimPlayConfig::looping().with_weight(0.5).with_blend(BlendMode::Additive), &rt.anim_assets)
        .expect("sway");
    let beacon_inst = rt.animations.play(sector1_h, AnimPlayConfig::looping(), &rt.anim_assets).expect("beacon");
    let _siren_voice = extract_voice(
        rt.audio.play(
            siren_h,
            AudioPlayParams::looping(BUS_SIREN).with_priority(220),
            1,
            &rt.audio_assets,
            &mut null_backend,
        ),
        "evac siren",
    );

    let mut step_digests = Vec::new();
    let mut step_pcms = Vec::new();
    let mut checkpoint_events = Vec::new();
    let mut muted_ticks_all_zero = true;
    let mut unloaded_voice_retired = false;

    for tick in 1..=30_u64 {
        // Tick 6: Rescuer picks up civilian -> smooth crossfade from stride to carry cycle.
        if tick == 6 {
            let _carry_inst = rt
                .animations
                .crossfade(stride_inst, carry_h, AnimPlayConfig::looping(), 80, &rt.anim_assets)
                .expect("crossfade stride->carry");
            let _debris_v = extract_voice(
                rt.audio.play(
                    debris_h,
                    AudioPlayParams::oneshot(BUS_RESCUE).with_priority(120),
                    tick,
                    &rt.audio_assets,
                    &mut null_backend,
                ),
                "debris clear",
            );
        }

        // Ticks 11..=14: Mute master audio (comms blackout) -> PCM must be strictly all-zero.
        if tick == 11 {
            rt.audio.set_master_muted(true, tick, &mut null_backend);
        }
        if tick == 15 {
            rt.audio.set_master_muted(false, tick, &mut null_backend);
            // Start a looping debris voice so tick 16 tests clean retirement on asset unload.
            let _extra_debris = extract_voice(
                rt.audio.play(
                    debris_h,
                    AudioPlayParams::looping(BUS_RESCUE),
                    tick,
                    &rt.audio_assets,
                    &mut null_backend,
                ),
                "debris before unload",
            );
        }

        // Tick 22: Scene switch into Sector 2 preserving persistent assets.
        if tick == 22 {
            rt.reset_generation(tick, false, &mut null_backend);
            assert_eq!(rt.animations.active_count(), 0);
            assert_eq!(rt.audio.active_voices(), 0);
            let _s2 = rt.animations.play(carry_h, AnimPlayConfig::looping(), &rt.anim_assets).expect("sector 2 carry");
            let _s2_siren = extract_voice(
                rt.audio.play(siren_h, AudioPlayParams::oneshot(BUS_SIREN), tick, &rt.audio_assets, &mut null_backend),
                "sector 2 siren",
            );
        }

        let pcm = rt.audio.render_pcm_step(STEP_MS, SAMPLE_RATE, &rt.audio_assets).expect("evac pcm");
        if (11..=14).contains(&tick) && !pcm.iter().all(|&s| s == 0) {
            muted_ticks_all_zero = false;
        }

        // Tick 16: Unload obsolete Sector 1 beacon clip and debris audio right before step -> auto-retire.
        if tick == 16 {
            rt.anim_assets.unload(sector1_h).expect("unload sector1 beacon");
            rt.audio_assets.unload(debris_h).expect("unload debris audio");
        }

        let out = rt.step(STEP_MS, tick, 8, &mut null_backend).expect("evac step");

        if tick == 16 {
            assert_eq!(rt.animations.instance_state(beacon_inst), None, "unloaded beacon anim must retire");
            assert!(rt.animations.retired_unloaded_total() >= 1);
            unloaded_voice_retired = out
                .audio_events
                .iter()
                .any(|ev| matches!(ev, AudioEvent::Stopped { reason: StopReason::AssetUnloaded, .. }));
        }

        for ev in out.animation_events {
            if ev.event_id == 2_001 {
                checkpoint_events.push(ev);
            }
        }

        // Enforce 4-layer headless honesty gate on every tick under NullAudioBackend.
        let st = rt.audio.status(&null_backend);
        assert!(!st.device_available);
        assert!(st.degraded);
        assert_eq!(st.device_output_voices, 0, "NullAudioBackend must never claim device_output at tick {tick}");

        step_pcms.push(pcm);
        step_digests.push(rt.digest());
    }

    assert!(unloaded_voice_retired, "unloaded debris audio must emit StopReason::AssetUnloaded");
    let final_status = rt.audio.status(&null_backend);
    assert!(final_status.event_triggered >= 4);
    assert!(final_status.scheduled_voice >= 4);
    assert_eq!(final_status.rendered_pcm_frames, (FRAMES_PER_STEP as u64) * 30);
    assert_eq!(final_status.device_output_voices, 0);

    let final_digest = rt.digest();

    // Final mission teardown clears everything including persistent assets.
    rt.reset_generation(31, true, &mut null_backend);
    assert_eq!(rt.animations.active_count(), 0);
    assert_eq!(rt.audio.active_voices(), 0);
    assert_eq!(rt.anim_assets.stats().loaded, 0);
    assert_eq!(rt.audio_assets.stats().loaded, 0);

    EvacRunSummary { step_digests, step_pcms, checkpoint_events, muted_ticks_all_zero, final_status, final_digest }
}

#[test]
fn dual_gameplay_scenario_b_evacuation_rescue_determinism_headless_and_unload() {
    let run1 = run_evacuation_scenario();
    let run2 = run_evacuation_scenario();

    assert!(run1.muted_ticks_all_zero, "muted blackout ticks must produce strictly zero PCM");
    assert!(!run1.checkpoint_events.is_empty(), "evacuation stride marker must fire");
    assert!(run1.final_status.degraded);
    assert_eq!(run1.final_status.device_output_voices, 0);

    // Cross-run bitwise determinism across all 30 ticks (including async asset load & scene switch).
    assert_eq!(run1.final_digest, run2.final_digest);
    assert_eq!(run1.step_digests, run2.step_digests);
    assert_eq!(run1.step_pcms, run2.step_pcms);
    assert_eq!(run1.checkpoint_events, run2.checkpoint_events);
    assert_eq!(run1.final_status, run2.final_status);

    // Cross-scenario sanity: Scenario A (RTS) and Scenario B (Evacuation) use the exact same
    // public API yet represent genuinely distinct workloads with distinct final digests.
    let rts = run_rts_scenario(None);
    assert_ne!(rts.end_digest, run1.final_digest);
}
