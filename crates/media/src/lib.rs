//! Deterministic, headless-safe asset lifecycle, animation playback/blending,
//! and grouped audio mixing for Simivo.
//!
//! `simivo-media` forbids `unsafe`, reads no wall clock, requires no window,
//! GPU, or OS audio device, and contains no game-specific rules. Hosts using
//! embedded Bevy can additionally bridge `vendor/bevy`'s `bevy_asset` through
//! `simivo_bevy::media`.
//!
//! ```
//! use simivo_media::animation::{
//!     AnimPlayConfig, AnimationClip, AnimationCurve, AnimationMarker, AnimationMixer,
//!     Interpolation, Keyframe, PropertyTarget,
//! };
//! use simivo_media::asset::{AssetKind, AssetStore};
//! use simivo_media::audio::{
//!     AudioBusId, AudioClip, AudioDecision, AudioMixer, AudioPlayParams, BusConfig,
//!     NullAudioBackend,
//! };
//!
//! let mut anim_assets = AssetStore::new(16)?;
//! let clip = AnimationClip {
//!     name: "pulse".into(),
//!     duration_ms: 100,
//!     curves: vec![AnimationCurve {
//!         target: PropertyTarget(1),
//!         interpolation: Interpolation::Linear,
//!         keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 100, value: 1.0 }],
//!     }],
//!     markers: vec![AnimationMarker { time_ms: 40, event_id: 7, tag: "peak".into() }],
//! };
//! let clip_handle = anim_assets.insert_loaded("pulse", AssetKind::AnimationClip, clip)?;
//! let mut anims = AnimationMixer::new(16)?;
//! anims.play(clip_handle, AnimPlayConfig::default(), &anim_assets)?;
//! let mut fired = Vec::new();
//! anims.advance(40, 2, &anim_assets, &mut fired)?;
//! assert_eq!(fired.len(), 1);
//! assert_eq!(fired[0].event_id, 7);
//!
//! let mut audio_assets = AssetStore::new(16)?;
//! let wav = AudioClip::synthesize_tone("ping", 440, 80, 16_000, 0.4)?;
//! let sfx = audio_assets.insert_loaded("ping", AssetKind::AudioClip, wav)?;
//! let mut mixer = AudioMixer::new(8)?;
//! mixer.define_bus(AudioBusId(1), BusConfig::default())?;
//! let mut null_backend = NullAudioBackend::default();
//! let decision = mixer.play(sfx, AudioPlayParams::oneshot(AudioBusId(1)), 2, &audio_assets, &mut null_backend);
//! assert!(matches!(decision, AudioDecision::Played(_)));
//! assert!(mixer.status(&null_backend).degraded);
//! # Ok::<(), simivo_media::MediaError>(())
//! ```

#![forbid(unsafe_code)]

pub mod animation;
pub mod asset;
pub mod audio;
pub mod runtime;

use serde::{Deserialize, Serialize};
use std::fmt;

/// Public API contract version for `simivo-media`.
pub const MEDIA_API_VERSION: u32 = 1;

/// Maximum permitted raw WAV payload size accepted by built-in decoders (16 MiB).
pub const MAX_WAV_BYTES: usize = 16 * 1024 * 1024;

/// Maximum permitted asset key length in bytes.
pub const MAX_ASSET_KEY_LEN: usize = 256;

/// Configuration, validation, or runtime lifecycle error for `simivo-media`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum MediaError {
    InvalidCapacity,
    InvalidKey,
    InvalidDuration,
    InvalidSpeed,
    InvalidWeight,
    InvalidGain,
    InvalidPitch,
    InvalidSampleRate,
    InvalidChannels,
    InvalidKeyframeOrder,
    InvalidMarkerTime,
    NonFiniteValue,
    StaleHandle,
    AlreadyUnloaded,
    AssetNotLoaded,
    AssetFailed(asset::AssetError),
    InstanceNotFound,
    VoiceNotFound,
    BusNotFound,
    DuplicateKey,
    CapacityExceeded,
}

impl fmt::Display for MediaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidCapacity => f.write_str("capacity must be positive"),
            Self::InvalidKey => f.write_str("asset key must be non-empty"),
            Self::InvalidDuration => f.write_str("duration must be positive"),
            Self::InvalidSpeed => f.write_str("playback speed must be finite and in 0.0..=16.0"),
            Self::InvalidWeight => f.write_str("blend weight must be finite and non-negative"),
            Self::InvalidGain => f.write_str("audio gain must be finite and non-negative"),
            Self::InvalidPitch => f.write_str("audio pitch must be finite and strictly positive"),
            Self::InvalidSampleRate => f.write_str("sample rate must be in 8_000..=192_000 Hz"),
            Self::InvalidChannels => f.write_str("audio channel count must be 1 or 2"),
            Self::InvalidKeyframeOrder => f.write_str("keyframes must be non-empty with strictly increasing time_ms"),
            Self::InvalidMarkerTime => f.write_str("animation marker time exceeds clip duration"),
            Self::NonFiniteValue => f.write_str("floating-point value must be finite"),
            Self::StaleHandle => f.write_str("handle refers to an unloaded or recycled generation"),
            Self::AlreadyUnloaded => f.write_str("asset handle has already been unloaded"),
            Self::AssetNotLoaded => f.write_str("asset is not in the Loaded state"),
            Self::AssetFailed(err) => write!(f, "asset load failed: {err}"),
            Self::InstanceNotFound => f.write_str("animation instance does not exist"),
            Self::VoiceNotFound => f.write_str("audio voice does not exist"),
            Self::BusNotFound => f.write_str("audio bus is not registered"),
            Self::DuplicateKey => f.write_str("asset key is already registered"),
            Self::CapacityExceeded => f.write_str("configured capacity limit has been reached"),
        }
    }
}

impl std::error::Error for MediaError {}

/// Reproducible 64-bit FNV-1a mixer for deterministic media state digests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hasher64 {
    state: u64,
}

impl Hasher64 {
    pub const OFFSET_BASIS: u64 = 0xcbf2_9ce4_8422_2325;
    pub const PRIME: u64 = 0x0100_0000_01b3;

    pub const fn new() -> Self {
        Self { state: Self::OFFSET_BASIS }
    }

    pub fn mix_u64(&mut self, word: u64) {
        self.state = (self.state ^ word).wrapping_mul(Self::PRIME);
    }

    pub fn mix_i64(&mut self, word: i64) {
        self.mix_u64(word as u64);
    }

    pub fn mix_u32(&mut self, word: u32) {
        self.mix_u64(u64::from(word));
    }

    pub fn mix_i32(&mut self, word: i32) {
        self.mix_u64(word as i64 as u64);
    }

    pub fn mix_u16(&mut self, word: u16) {
        self.mix_u64(u64::from(word));
    }

    pub fn mix_u8(&mut self, byte: u8) {
        self.mix_u64(u64::from(byte));
    }

    pub fn mix_bool(&mut self, flag: bool) {
        self.mix_u64(u64::from(flag));
    }

    /// Mix an `f32` canonically (normalizing `-0.0` to `+0.0`).
    pub fn mix_f32(&mut self, value: f32) {
        let canonical = if value == 0.0 { 0.0f32 } else { value };
        self.mix_u32(canonical.to_bits());
    }

    pub fn mix_bytes(&mut self, bytes: &[u8]) {
        self.mix_u64(bytes.len() as u64);
        for &b in bytes {
            self.mix_u8(b);
        }
    }

    pub const fn finish(self) -> u64 {
        self.state
    }
}

impl Default for Hasher64 {
    fn default() -> Self {
        Self::new()
    }
}
