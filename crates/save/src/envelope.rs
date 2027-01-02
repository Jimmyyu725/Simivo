use crate::{MigrationRegistry, SaveError};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Public API contract version for `simivo-save`.
pub const SAVE_API_VERSION: u32 = 1;

/// Binary save envelope framing version.
pub const SAVE_ENVELOPE_VERSION: u32 = 1;

/// Fixed 16-byte ASCII file magic header.
pub const SAVE_MAGIC: &[u8; 16] = b"SIMIVO-SAVE/0001";

/// Default maximum save size accepted by decoders (64 MiB).
pub const DEFAULT_MAX_SAVE_BYTES: usize = 64 * 1024 * 1024;

const SAVE_MAGIC_STR: &str = "SIMIVO-SAVE/0001";
const ENVELOPE_PREFIX_LEN: usize = SAVE_MAGIC.len() + 4 + 4;
const SHA256_DIGEST_LEN: usize = 32;
const MIN_CHECKSUMMED_ENVELOPE_LEN: usize = ENVELOPE_PREFIX_LEN + SHA256_DIGEST_LEN;

const SHA256_INIT: [u32; 8] =
    [0x6a09_e667, 0xbb67_ae85, 0x3c6e_f372, 0xa54f_f53a, 0x510e_527f, 0x9b05_688c, 0x1f83_d9ab, 0x5be0_cd19];

const SHA256_K: [u32; 64] = [
    0x428a_2f98,
    0x7137_4491,
    0xb5c0_fbcf,
    0xe9b5_dba5,
    0x3956_c25b,
    0x59f1_11f1,
    0x923f_82a4,
    0xab1c_5ed5,
    0xd807_aa98,
    0x1283_5b01,
    0x2431_85be,
    0x550c_7dc3,
    0x72be_5d74,
    0x80de_b1fe,
    0x9bdc_06a7,
    0xc19b_f174,
    0xe49b_69c1,
    0xefbe_4786,
    0x0fc1_9dc6,
    0x240c_a1cc,
    0x2de9_2c6f,
    0x4a74_84aa,
    0x5cb0_a9dc,
    0x76f9_88da,
    0x983e_5152,
    0xa831_c66d,
    0xb003_27c8,
    0xbf59_7fc7,
    0xc6e0_0bf3,
    0xd5a7_9147,
    0x06ca_6351,
    0x1429_2967,
    0x27b7_0a85,
    0x2e1b_2138,
    0x4d2c_6dfc,
    0x5338_0d13,
    0x650a_7354,
    0x766a_0abb,
    0x81c2_c92e,
    0x9272_2c85,
    0xa2bf_e8a1,
    0xa81a_664b,
    0xc24b_8b70,
    0xc76c_51a3,
    0xd192_e819,
    0xd699_0624,
    0xf40e_3585,
    0x106a_a070,
    0x19a4_c116,
    0x1e37_6c08,
    0x2748_774c,
    0x34b0_bcb5,
    0x391c_0cb3,
    0x4ed8_aa4a,
    0x5b9c_ca4f,
    0x682e_6ff3,
    0x748f_82ee,
    0x78a5_636f,
    0x84c8_7814,
    0x8cc7_0208,
    0x90be_fffa,
    0xa450_6ceb,
    0xbef9_a3f7,
    0xc671_78f2,
];

/// Caller-supplied metadata stamped into the save envelope header.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SaveMeta {
    pub schema_id: String,
    pub schema_version: u32,
    pub rules_version: String,
    pub scene_id: String,
    pub world_generation: u64,
    pub saved_tick: u64,
    pub step_ns: u64,
    pub seed: u64,
}

/// Verified header stored inside every save envelope.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SaveHeader {
    pub magic: String,
    pub envelope_version: u32,
    pub schema_id: String,
    pub schema_version: u32,
    pub rules_version: String,
    pub scene_id: String,
    pub world_generation: u64,
    pub saved_tick: u64,
    pub step_ns: u64,
    pub seed: u64,
    pub payload_bytes: usize,
    pub payload_sha256: String,
}

/// Integrity-verified save archive prior to schema migration or typed deserialization.
#[derive(Clone, Debug, PartialEq)]
pub struct RawSave {
    pub header: SaveHeader,
    pub payload: Value,
}

/// Integrity-verified, optionally migrated, strongly typed save archive.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LoadedSave<T> {
    pub header: SaveHeader,
    pub migrated_from: Option<u32>,
    pub payload: T,
}

fn sha256_compress(state: &mut [u32; 8], block: &[u8; 64]) {
    let mut w = [0u32; 64];
    for (slot, chunk) in w[..16].iter_mut().zip(block.as_chunks::<4>().0) {
        *slot = u32::from_be_bytes(*chunk);
    }
    for i in 16..64 {
        let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
        let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
    }

    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
    for (&k, &word) in SHA256_K.iter().zip(&w) {
        let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let ch = (e & f) ^ ((!e) & g);
        let temp1 = h.wrapping_add(s1).wrapping_add(ch).wrapping_add(k).wrapping_add(word);
        let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let temp2 = s0.wrapping_add(maj);

        h = g;
        g = f;
        f = e;
        e = d.wrapping_add(temp1);
        d = c;
        c = b;
        b = a;
        a = temp1.wrapping_add(temp2);
    }

    state[0] = state[0].wrapping_add(a);
    state[1] = state[1].wrapping_add(b);
    state[2] = state[2].wrapping_add(c);
    state[3] = state[3].wrapping_add(d);
    state[4] = state[4].wrapping_add(e);
    state[5] = state[5].wrapping_add(f);
    state[6] = state[6].wrapping_add(g);
    state[7] = state[7].wrapping_add(h);
}

fn bytes_to_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &byte in bytes {
        out.push(HEX[(byte >> 4) as usize] as char);
        out.push(HEX[(byte & 0x0f) as usize] as char);
    }
    out
}

fn validate_meta(meta: &SaveMeta) -> Result<(), SaveError> {
    if meta.schema_id.is_empty() {
        return Err(SaveError::InvalidMeta("schema_id must not be empty"));
    }
    if meta.schema_version == 0 {
        return Err(SaveError::InvalidMeta("schema_version must be >= 1"));
    }
    if meta.rules_version.is_empty() {
        return Err(SaveError::InvalidMeta("rules_version must not be empty"));
    }
    if meta.scene_id.is_empty() {
        return Err(SaveError::InvalidMeta("scene_id must not be empty"));
    }
    if meta.world_generation == 0 {
        return Err(SaveError::InvalidMeta("world_generation must be >= 1"));
    }
    if meta.step_ns == 0 {
        return Err(SaveError::InvalidMeta("step_ns must be positive"));
    }
    Ok(())
}

/// Compute raw 32-byte RFC 6234 SHA-256 digest using pure safe Rust std.
pub fn sha256_bytes(data: &[u8]) -> [u8; 32] {
    let mut state = SHA256_INIT;
    let (blocks, rem) = data.as_chunks::<64>();
    for block in blocks {
        sha256_compress(&mut state, block);
    }

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut tail = [0u8; 64];
    tail[..rem.len()].copy_from_slice(rem);
    tail[rem.len()] = 0x80;

    if rem.len() < 56 {
        tail[56..64].copy_from_slice(&bit_len.to_be_bytes());
        sha256_compress(&mut state, &tail);
    } else {
        sha256_compress(&mut state, &tail);
        let mut last = [0u8; 64];
        last[56..64].copy_from_slice(&bit_len.to_be_bytes());
        sha256_compress(&mut state, &last);
    }

    let mut out = [0u8; 32];
    for (word, chunk) in state.iter().zip(out.as_chunks_mut::<4>().0) {
        *chunk = word.to_be_bytes();
    }
    out
}

/// Compute lowercase 64-character hexadecimal SHA-256 digest.
pub fn sha256_hex(data: &[u8]) -> String {
    bytes_to_hex(&sha256_bytes(data))
}

/// Encode `meta` and `payload` into the framed, double-checksummed binary save envelope:
/// `[16-byte SAVE_MAGIC][u32 LE envelope_version][u32 LE header_len][header UTF-8 JSON][payload UTF-8 JSON][32-byte envelope SHA-256]`.
pub fn encode_save<T: Serialize>(meta: &SaveMeta, payload: &T) -> Result<Vec<u8>, SaveError> {
    validate_meta(meta)?;
    let payload_bytes = serde_json::to_vec(payload).map_err(|err| SaveError::JsonEncode { detail: err.to_string() })?;
    if payload_bytes == b"null" {
        return Err(SaveError::InvalidMeta("root payload must not be null"));
    }
    let payload_sha256 = sha256_hex(&payload_bytes);
    let header = SaveHeader {
        magic: SAVE_MAGIC_STR.to_string(),
        envelope_version: SAVE_ENVELOPE_VERSION,
        schema_id: meta.schema_id.clone(),
        schema_version: meta.schema_version,
        rules_version: meta.rules_version.clone(),
        scene_id: meta.scene_id.clone(),
        world_generation: meta.world_generation,
        saved_tick: meta.saved_tick,
        step_ns: meta.step_ns,
        seed: meta.seed,
        payload_bytes: payload_bytes.len(),
        payload_sha256,
    };
    let header_bytes = serde_json::to_vec(&header).map_err(|err| SaveError::JsonEncode { detail: err.to_string() })?;
    let header_len =
        u32::try_from(header_bytes.len()).map_err(|_| SaveError::InvalidMeta("header exceeds u32::MAX"))?;

    let total_len = ENVELOPE_PREFIX_LEN
        .saturating_add(header_bytes.len())
        .saturating_add(payload_bytes.len())
        .saturating_add(SHA256_DIGEST_LEN);
    let mut out = Vec::with_capacity(total_len);
    out.extend_from_slice(SAVE_MAGIC);
    out.extend_from_slice(&SAVE_ENVELOPE_VERSION.to_le_bytes());
    out.extend_from_slice(&header_len.to_le_bytes());
    out.extend_from_slice(&header_bytes);
    out.extend_from_slice(&payload_bytes);
    let env_hash = sha256_bytes(&out);
    out.extend_from_slice(&env_hash);
    Ok(out)
}

/// Decode and integrity-verify a raw save envelope without schema migration or typed deserialization.
/// Rejects oversized input, invalid magic, unsupported envelope version, truncation, trailing bytes,
/// envelope/payload SHA-256 mismatch, malformed header/payload JSON, and `null` root payloads.
pub fn decode_save_raw(bytes: &[u8], max_bytes: usize) -> Result<RawSave, SaveError> {
    if max_bytes == 0 {
        return Err(SaveError::InvalidMeta("max_bytes must be positive"));
    }
    if bytes.len() > max_bytes {
        return Err(SaveError::FileTooLarge { limit: max_bytes, actual: bytes.len() });
    }
    if bytes.len() < SAVE_MAGIC.len() {
        return Err(SaveError::Truncated("magic"));
    }
    if &bytes[..SAVE_MAGIC.len()] != SAVE_MAGIC {
        return Err(SaveError::InvalidMagic {
            found: String::from_utf8_lossy(&bytes[..SAVE_MAGIC.len()]).into_owned(),
        });
    }
    if bytes.len() < ENVELOPE_PREFIX_LEN {
        return Err(SaveError::Truncated("envelope prefix"));
    }
    let env_ver = u32::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
    if env_ver != SAVE_ENVELOPE_VERSION {
        return Err(SaveError::UnsupportedEnvelopeVersion { expected: SAVE_ENVELOPE_VERSION, found: env_ver });
    }
    let header_len = u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]) as usize;
    if header_len == 0 {
        return Err(SaveError::InvalidMeta("empty header"));
    }
    let Some(header_end) = ENVELOPE_PREFIX_LEN.checked_add(header_len).filter(|&end| end <= bytes.len()) else {
        return Err(SaveError::Truncated("header"));
    };

    let header: SaveHeader = match serde_json::from_slice(&bytes[ENVELOPE_PREFIX_LEN..header_end]) {
        Ok(header) => header,
        Err(err) => {
            if bytes.len() >= MIN_CHECKSUMMED_ENVELOPE_LEN {
                let body_end = bytes.len() - SHA256_DIGEST_LEN;
                let actual = sha256_hex(&bytes[..body_end]);
                let expected = bytes_to_hex(&bytes[body_end..]);
                if actual != expected {
                    return Err(SaveError::EnvelopeChecksumMismatch { expected, actual });
                }
            }
            return Err(SaveError::JsonDecode { stage: "header", detail: err.to_string() });
        }
    };

    if header.magic != SAVE_MAGIC_STR {
        return Err(SaveError::InvalidMagic { found: header.magic });
    }
    if header.envelope_version != SAVE_ENVELOPE_VERSION {
        return Err(SaveError::UnsupportedEnvelopeVersion {
            expected: SAVE_ENVELOPE_VERSION,
            found: header.envelope_version,
        });
    }
    if header.schema_id.is_empty() {
        return Err(SaveError::InvalidMeta("schema_id must not be empty"));
    }
    if header.rules_version.is_empty() {
        return Err(SaveError::InvalidMeta("rules_version must not be empty"));
    }
    if header.scene_id.is_empty() {
        return Err(SaveError::InvalidMeta("scene_id must not be empty"));
    }
    if header.world_generation == 0 {
        return Err(SaveError::InvalidMeta("world_generation must be >= 1"));
    }
    if header.step_ns == 0 {
        return Err(SaveError::InvalidMeta("step_ns must be positive"));
    }

    let Some(payload_end) = header_end.checked_add(header.payload_bytes).filter(|&end| end <= bytes.len()) else {
        return Err(SaveError::Truncated("payload"));
    };
    let Some(expected_total) = payload_end.checked_add(SHA256_DIGEST_LEN).filter(|&total| total <= bytes.len()) else {
        return Err(SaveError::Truncated("envelope checksum"));
    };
    if bytes.len() > expected_total {
        return Err(SaveError::TrailingBytes { extra: bytes.len() - expected_total });
    }

    let actual_env = sha256_hex(&bytes[..payload_end]);
    let expected_env = bytes_to_hex(&bytes[payload_end..]);
    if actual_env != expected_env {
        return Err(SaveError::EnvelopeChecksumMismatch { expected: expected_env, actual: actual_env });
    }

    let payload_slice = &bytes[header_end..payload_end];
    let actual_payload = sha256_hex(payload_slice);
    if actual_payload != header.payload_sha256 {
        return Err(SaveError::PayloadChecksumMismatch { expected: header.payload_sha256, actual: actual_payload });
    }

    if header.schema_version == 0 {
        return Err(SaveError::UnsupportedSchemaVersion { schema: header.schema_id, expected: 1, found: 0 });
    }

    let payload: Value = serde_json::from_slice(payload_slice)
        .map_err(|err| SaveError::JsonDecode { stage: "payload", detail: err.to_string() })?;
    if payload.is_null() {
        return Err(SaveError::JsonDecode { stage: "payload", detail: "root payload must not be null".to_string() });
    }

    Ok(RawSave { header, payload })
}

/// Decode, integrity-verify, validate schema/rules versions, run optional sequential migrations,
/// and deserialize a strongly typed save payload.
pub fn decode_save<T: DeserializeOwned>(
    bytes: &[u8],
    expected_schema_id: &str,
    expected_schema_version: u32,
    expected_rules_version: Option<&str>,
    migrations: Option<&MigrationRegistry>,
    max_bytes: usize,
) -> Result<LoadedSave<T>, SaveError> {
    if expected_schema_version == 0 {
        return Err(SaveError::InvalidMeta("expected_schema_version must be >= 1"));
    }
    let raw = decode_save_raw(bytes, max_bytes)?;
    if raw.header.schema_id != expected_schema_id {
        return Err(SaveError::SchemaMismatch {
            expected: expected_schema_id.to_string(),
            found: raw.header.schema_id,
        });
    }
    if let Some(req_rules) = expected_rules_version
        && raw.header.rules_version != req_rules
    {
        return Err(SaveError::RulesVersionMismatch {
            expected: req_rules.to_string(),
            found: raw.header.rules_version,
        });
    }
    if raw.header.schema_version > expected_schema_version {
        return Err(SaveError::UnsupportedSchemaVersion {
            schema: raw.header.schema_id,
            expected: expected_schema_version,
            found: raw.header.schema_version,
        });
    }
    let (migrated, migrated_from) = if raw.header.schema_version < expected_schema_version {
        let Some(registry) = migrations else {
            return Err(SaveError::UnsupportedSchemaVersion {
                schema: raw.header.schema_id,
                expected: expected_schema_version,
                found: raw.header.schema_version,
            });
        };
        let value =
            registry.migrate(expected_schema_id, raw.header.schema_version, expected_schema_version, raw.payload)?;
        (value, Some(raw.header.schema_version))
    } else {
        (raw.payload, None)
    };
    let payload: T = serde_json::from_value(migrated)
        .map_err(|err| SaveError::JsonDecode { stage: "typed payload", detail: err.to_string() })?;
    Ok(LoadedSave { header: raw.header, migrated_from, payload })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct SamplePayloadV1 {
        tick: u64,
        credits: i64,
    }

    #[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct SamplePayloadV2 {
        tick: u64,
        credits: i64,
        evacuated: u32,
    }

    fn sample_meta(schema_version: u32) -> SaveMeta {
        SaveMeta {
            schema_id: "simivo.test.snapshot".to_string(),
            schema_version,
            rules_version: "test-r8-v1".to_string(),
            scene_id: "evacuation-alpha".to_string(),
            world_generation: 3,
            saved_tick: 120,
            step_ns: 20_000_000,
            seed: 1_380_930_894,
        }
    }

    fn pack_signed_envelope(header_bytes: &[u8], payload_bytes: &[u8]) -> Vec<u8> {
        let header_len = u32::try_from(header_bytes.len()).expect("header fits in u32");
        let mut out = Vec::new();
        out.extend_from_slice(SAVE_MAGIC);
        out.extend_from_slice(&SAVE_ENVELOPE_VERSION.to_le_bytes());
        out.extend_from_slice(&header_len.to_le_bytes());
        out.extend_from_slice(header_bytes);
        out.extend_from_slice(payload_bytes);
        let env_hash = sha256_bytes(&out);
        out.extend_from_slice(&env_hash);
        out
    }

    #[test]
    fn sha256_matches_nist_and_block_boundary_vectors() {
        assert_eq!(sha256_hex(b""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        assert_eq!(sha256_hex(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        assert_eq!(
            sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
        assert_eq!(sha256_hex(&[b'a'; 55]), "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318");
        assert_eq!(sha256_hex(&[b'a'; 56]), "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a");
        assert_eq!(sha256_hex(&[b'a'; 64]), "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb");
        assert_eq!(sha256_hex(&[b'a'; 1000]), "41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3");
        let raw_abc = sha256_bytes(b"abc");
        assert_eq!(&raw_abc[..4], &[0xba, 0x78, 0x16, 0xbf]);
    }

    #[test]
    fn encode_and_decode_roundtrip_is_deterministic() {
        let meta = sample_meta(1);
        let payload = SamplePayloadV1 { tick: 120, credits: 4_500 };

        let encoded_a = encode_save(&meta, &payload).expect("encode first");
        let encoded_b = encode_save(&meta, &payload).expect("encode second");
        assert_eq!(encoded_a, encoded_b);

        let raw = decode_save_raw(&encoded_a, DEFAULT_MAX_SAVE_BYTES).expect("decode raw");
        assert_eq!(raw.header.magic, SAVE_MAGIC_STR);
        assert_eq!(raw.header.envelope_version, SAVE_ENVELOPE_VERSION);
        assert_eq!(raw.header.schema_id, meta.schema_id);
        assert_eq!(raw.header.schema_version, 1);
        assert_eq!(raw.header.rules_version, meta.rules_version);
        assert_eq!(raw.header.scene_id, meta.scene_id);
        assert_eq!(raw.header.world_generation, meta.world_generation);
        assert_eq!(raw.header.saved_tick, meta.saved_tick);
        assert_eq!(raw.header.step_ns, meta.step_ns);
        assert_eq!(raw.header.seed, meta.seed);
        assert_eq!(raw.payload, json!({ "tick": 120, "credits": 4500 }));

        let loaded: LoadedSave<SamplePayloadV1> =
            decode_save(&encoded_a, "simivo.test.snapshot", 1, Some("test-r8-v1"), None, DEFAULT_MAX_SAVE_BYTES)
                .expect("decode typed");
        assert_eq!(loaded.migrated_from, None);
        assert_eq!(loaded.payload, payload);
        assert_eq!(loaded.header, raw.header);

        let loaded_any_rules: LoadedSave<SamplePayloadV1> =
            decode_save(&encoded_a, "simivo.test.snapshot", 1, None, None, DEFAULT_MAX_SAVE_BYTES)
                .expect("decode ignoring rules");
        assert_eq!(loaded_any_rules.payload, payload);
    }

    #[test]
    fn encode_rejects_invalid_meta_and_null_payload() {
        let payload = SamplePayloadV1 { tick: 1, credits: 10 };

        let mut bad_schema = sample_meta(1);
        bad_schema.schema_id.clear();
        assert!(matches!(encode_save(&bad_schema, &payload), Err(SaveError::InvalidMeta(_))));

        assert!(matches!(encode_save(&sample_meta(0), &payload), Err(SaveError::InvalidMeta(_))));

        let mut bad_rules = sample_meta(1);
        bad_rules.rules_version.clear();
        assert!(matches!(encode_save(&bad_rules, &payload), Err(SaveError::InvalidMeta(_))));

        let mut bad_scene = sample_meta(1);
        bad_scene.scene_id.clear();
        assert!(matches!(encode_save(&bad_scene, &payload), Err(SaveError::InvalidMeta(_))));

        let mut bad_generation = sample_meta(1);
        bad_generation.world_generation = 0;
        assert!(matches!(encode_save(&bad_generation, &payload), Err(SaveError::InvalidMeta(_))));

        let mut bad_step = sample_meta(1);
        bad_step.step_ns = 0;
        assert!(matches!(encode_save(&bad_step, &payload), Err(SaveError::InvalidMeta(_))));

        let null_opt: Option<SamplePayloadV1> = None;
        assert!(matches!(encode_save(&sample_meta(1), &null_opt), Err(SaveError::InvalidMeta(_))));
        assert!(matches!(encode_save(&sample_meta(1), &Value::Null), Err(SaveError::InvalidMeta(_))));
    }

    #[test]
    fn decode_raw_rejects_framing_and_bounds_errors() {
        let encoded = encode_save(&sample_meta(1), &SamplePayloadV1 { tick: 5, credits: 20 }).expect("encode");

        assert!(matches!(decode_save_raw(&encoded, 0), Err(SaveError::InvalidMeta(_))));
        assert_eq!(
            decode_save_raw(&encoded, encoded.len() - 1),
            Err(SaveError::FileTooLarge { limit: encoded.len() - 1, actual: encoded.len() })
        );
        assert_eq!(decode_save_raw(&encoded[..10], DEFAULT_MAX_SAVE_BYTES), Err(SaveError::Truncated("magic")));

        let mut bad_magic = encoded.clone();
        bad_magic[0] = b'X';
        assert!(matches!(decode_save_raw(&bad_magic, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::InvalidMagic { .. })));

        assert_eq!(
            decode_save_raw(&encoded[..20], DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::Truncated("envelope prefix"))
        );

        let mut bad_ver = encoded.clone();
        bad_ver[16..20].copy_from_slice(&2u32.to_le_bytes());
        assert_eq!(
            decode_save_raw(&bad_ver, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::UnsupportedEnvelopeVersion { expected: SAVE_ENVELOPE_VERSION, found: 2 })
        );

        let mut zero_header = encoded.clone();
        zero_header[20..24].copy_from_slice(&0u32.to_le_bytes());
        assert!(matches!(decode_save_raw(&zero_header, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::InvalidMeta(_))));

        assert_eq!(decode_save_raw(&encoded[..30], DEFAULT_MAX_SAVE_BYTES), Err(SaveError::Truncated("header")));

        let header_len = u32::from_le_bytes([encoded[20], encoded[21], encoded[22], encoded[23]]) as usize;
        let header_end = ENVELOPE_PREFIX_LEN + header_len;
        assert_eq!(
            decode_save_raw(&encoded[..header_end + 1], DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::Truncated("payload"))
        );
        assert_eq!(
            decode_save_raw(&encoded[..encoded.len() - 1], DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::Truncated("envelope checksum"))
        );

        let mut trailing = encoded.clone();
        trailing.extend_from_slice(&[0xaa, 0xbb]);
        assert_eq!(decode_save_raw(&trailing, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::TrailingBytes { extra: 2 }));
    }

    #[test]
    fn decode_raw_detects_tampering_and_crafted_bad_archives() {
        let encoded = encode_save(&sample_meta(1), &SamplePayloadV1 { tick: 9, credits: 77 }).expect("encode");

        let mut tampered_header_syntax = encoded.clone();
        tampered_header_syntax[ENVELOPE_PREFIX_LEN] = b'!';
        assert!(matches!(
            decode_save_raw(&tampered_header_syntax, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::EnvelopeChecksumMismatch { .. })
        ));

        let header_len = u32::from_le_bytes([encoded[20], encoded[21], encoded[22], encoded[23]]) as usize;
        let header_end = ENVELOPE_PREFIX_LEN + header_len;

        let mut tampered_payload = encoded.clone();
        tampered_payload[header_end] ^= 0x01;
        assert!(matches!(
            decode_save_raw(&tampered_payload, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::EnvelopeChecksumMismatch { .. })
        ));

        let mut tampered_digest = encoded.clone();
        let last_idx = tampered_digest.len() - 1;
        tampered_digest[last_idx] ^= 0xff;
        assert!(matches!(
            decode_save_raw(&tampered_digest, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::EnvelopeChecksumMismatch { .. })
        ));

        let payload_bytes = br#"{"tick":9,"credits":77}"#;
        let bad_payload_hash_header = SaveHeader {
            magic: SAVE_MAGIC_STR.to_string(),
            envelope_version: SAVE_ENVELOPE_VERSION,
            schema_id: "simivo.test.snapshot".to_string(),
            schema_version: 1,
            rules_version: "test-r8-v1".to_string(),
            scene_id: "evacuation-alpha".to_string(),
            world_generation: 1,
            saved_tick: 9,
            step_ns: 20_000_000,
            seed: 42,
            payload_bytes: payload_bytes.len(),
            payload_sha256: "0".repeat(64),
        };
        let crafted_bad_payload_hash = pack_signed_envelope(
            &serde_json::to_vec(&bad_payload_hash_header).expect("serialize header"),
            payload_bytes,
        );
        assert!(matches!(
            decode_save_raw(&crafted_bad_payload_hash, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::PayloadChecksumMismatch { .. })
        ));

        let unknown_field_header = json!({
            "magic": SAVE_MAGIC_STR,
            "envelope_version": SAVE_ENVELOPE_VERSION,
            "schema_id": "simivo.test.snapshot",
            "schema_version": 1,
            "rules_version": "test-r8-v1",
            "scene_id": "evacuation-alpha",
            "world_generation": 1,
            "saved_tick": 9,
            "step_ns": 20_000_000,
            "seed": 42,
            "payload_bytes": payload_bytes.len(),
            "payload_sha256": sha256_hex(payload_bytes),
            "unknown_extra": true,
        });
        let crafted_unknown_header = pack_signed_envelope(
            &serde_json::to_vec(&unknown_field_header).expect("serialize unknown header"),
            payload_bytes,
        );
        assert!(matches!(
            decode_save_raw(&crafted_unknown_header, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::JsonDecode { stage: "header", .. })
        ));

        let null_payload = b"null";
        let null_header = SaveHeader {
            payload_bytes: null_payload.len(),
            payload_sha256: sha256_hex(null_payload),
            ..bad_payload_hash_header.clone()
        };
        let crafted_null =
            pack_signed_envelope(&serde_json::to_vec(&null_header).expect("serialize null header"), null_payload);
        assert!(matches!(
            decode_save_raw(&crafted_null, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::JsonDecode { stage: "payload", .. })
        ));

        let bad_json_payload = b"{not-json";
        let bad_json_header = SaveHeader {
            payload_bytes: bad_json_payload.len(),
            payload_sha256: sha256_hex(bad_json_payload),
            ..bad_payload_hash_header.clone()
        };
        let crafted_bad_json = pack_signed_envelope(
            &serde_json::to_vec(&bad_json_header).expect("serialize bad json header"),
            bad_json_payload,
        );
        assert!(matches!(
            decode_save_raw(&crafted_bad_json, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::JsonDecode { stage: "payload", .. })
        ));

        let zero_schema_header = SaveHeader {
            schema_version: 0,
            payload_bytes: payload_bytes.len(),
            payload_sha256: sha256_hex(payload_bytes),
            ..bad_payload_hash_header
        };
        let crafted_zero_schema = pack_signed_envelope(
            &serde_json::to_vec(&zero_schema_header).expect("serialize zero schema header"),
            payload_bytes,
        );
        assert_eq!(
            decode_save_raw(&crafted_zero_schema, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::UnsupportedSchemaVersion {
                schema: "simivo.test.snapshot".to_string(),
                expected: 1,
                found: 0,
            })
        );
    }

    #[test]
    fn decode_save_enforces_versions_rules_and_runs_migrations() {
        let encoded_v1 = encode_save(&sample_meta(1), &SamplePayloadV1 { tick: 60, credits: 300 }).expect("encode v1");

        assert!(matches!(
            decode_save::<SamplePayloadV1>(&encoded_v1, "simivo.test.snapshot", 0, None, None, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::InvalidMeta(_))
        ));
        assert_eq!(
            decode_save::<SamplePayloadV1>(&encoded_v1, "simivo.other.schema", 1, None, None, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::SchemaMismatch {
                expected: "simivo.other.schema".to_string(),
                found: "simivo.test.snapshot".to_string(),
            })
        );
        assert_eq!(
            decode_save::<SamplePayloadV1>(
                &encoded_v1,
                "simivo.test.snapshot",
                1,
                Some("test-r8-v2"),
                None,
                DEFAULT_MAX_SAVE_BYTES,
            ),
            Err(SaveError::RulesVersionMismatch {
                expected: "test-r8-v2".to_string(),
                found: "test-r8-v1".to_string(),
            })
        );

        let encoded_v3 = encode_save(&sample_meta(3), &SamplePayloadV1 { tick: 60, credits: 300 }).expect("encode v3");
        assert_eq!(
            decode_save::<SamplePayloadV1>(&encoded_v3, "simivo.test.snapshot", 2, None, None, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::UnsupportedSchemaVersion {
                schema: "simivo.test.snapshot".to_string(),
                expected: 2,
                found: 3,
            })
        );

        assert_eq!(
            decode_save::<SamplePayloadV2>(&encoded_v1, "simivo.test.snapshot", 2, None, None, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::UnsupportedSchemaVersion {
                schema: "simivo.test.snapshot".to_string(),
                expected: 2,
                found: 1,
            })
        );

        let mut registry = MigrationRegistry::new();
        registry
            .register_step("simivo.test.snapshot", 1, 2, |mut value| {
                let obj = value.as_object_mut().ok_or_else(|| "expected object".to_string())?;
                obj.insert("evacuated".to_string(), json!(12));
                Ok(value)
            })
            .expect("register v1->v2");

        let migrated: LoadedSave<SamplePayloadV2> = decode_save(
            &encoded_v1,
            "simivo.test.snapshot",
            2,
            Some("test-r8-v1"),
            Some(&registry),
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect("migrate v1->v2");
        assert_eq!(migrated.migrated_from, Some(1));
        assert_eq!(migrated.header.schema_version, 1);
        assert_eq!(migrated.payload, SamplePayloadV2 { tick: 60, credits: 300, evacuated: 12 });

        let wrong_shape =
            encode_save(&sample_meta(1), &json!({ "tick": 1, "credits": 2, "extra": 3 })).expect("encode extra field");
        assert!(matches!(
            decode_save::<SamplePayloadV1>(&wrong_shape, "simivo.test.snapshot", 1, None, None, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::JsonDecode { stage: "typed payload", .. })
        ));
    }
}
