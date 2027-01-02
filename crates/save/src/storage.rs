use crate::{
    DEFAULT_MAX_SAVE_BYTES, LoadedSave, MigrationRegistry, SaveError, SaveMeta, decode_save, decode_save_raw,
    encode_save, sha256_hex,
};
use serde::Serialize;
use serde::de::DeserializeOwned;
use std::ffi::{OsStr, OsString};
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Receipt returned after an atomic save file write completes and flushes.
///
/// `envelope_sha256` is the lowercase hex SHA-256 of the entire written file bytes.
/// When `bytes` is a valid save envelope, `payload_sha256` is the verified header's
/// `payload_sha256`; for raw non-envelope writes it falls back to `envelope_sha256`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SaveReceipt {
    pub bytes_written: usize,
    pub envelope_sha256: String,
    pub payload_sha256: String,
}

fn io_err(op: &'static str, err: &io::Error) -> SaveError {
    SaveError::Io { op, detail: err.to_string() }
}

fn build_temp_path(parent: &Path, file_name: &OsStr, pid: u32, seq: u64) -> PathBuf {
    let mut tmp_name = OsString::from(".");
    tmp_name.push(file_name);
    tmp_name.push(format!(".simivo-tmp.{pid}.{seq}"));
    parent.join(tmp_name)
}

fn create_unique_temp_file(parent: &Path, file_name: &OsStr, pid: u32) -> Result<(PathBuf, File), SaveError> {
    const MAX_ATTEMPTS: usize = 64;
    for _ in 0..MAX_ATTEMPTS {
        let seq = TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = build_temp_path(parent, file_name, pid, seq);
        match OpenOptions::new().write(true).create_new(true).open(&candidate) {
            Ok(file) => return Ok((candidate, file)),
            Err(err) if err.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(err) => return Err(io_err("create_temp", &err)),
        }
    }
    Err(SaveError::Io { op: "create_temp", detail: "exhausted unique temporary file attempts".to_string() })
}

fn write_and_sync(file: &mut File, bytes: &[u8]) -> Result<(), SaveError> {
    file.write_all(bytes).map_err(|err| io_err("write_temp", &err))?;
    file.sync_all().map_err(|err| io_err("sync_temp", &err))?;
    Ok(())
}

/// Write `bytes` atomically to `path` via a sibling temporary file, `sync_all`, and rename.
/// On failure, any pre-existing file at `path` remains unmodified and temporary files are removed.
pub fn write_save_atomic(path: &Path, bytes: &[u8]) -> Result<SaveReceipt, SaveError> {
    let Some(file_name) = path.file_name() else {
        return Err(SaveError::Io { op: "validate_path", detail: "path must name a file".to_string() });
    };

    let envelope_sha256 = sha256_hex(bytes);
    let payload_sha256 = decode_save_raw(bytes, DEFAULT_MAX_SAVE_BYTES.max(bytes.len().max(1)))
        .map(|raw| raw.header.payload_sha256)
        .unwrap_or_else(|_| envelope_sha256.clone());

    let parent = path.parent().filter(|dir| !dir.as_os_str().is_empty()).unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent).map_err(|err| io_err("create_dir_all", &err))?;

    let pid = std::process::id();
    let (tmp_path, mut file) = create_unique_temp_file(parent, file_name, pid)?;

    let write_result = write_and_sync(&mut file, bytes);
    drop(file);
    if let Err(err) = write_result {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }

    if let Err(err) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(io_err("rename", &err));
    }

    if let Ok(dir) = File::open(parent) {
        let _ = dir.sync_all();
    }

    Ok(SaveReceipt { bytes_written: bytes.len(), envelope_sha256, payload_sha256 })
}

/// Read a save file into memory with an upfront size limit to prevent unbounded allocations.
pub fn read_save_file(path: &Path, max_bytes: usize) -> Result<Vec<u8>, SaveError> {
    if max_bytes == 0 {
        return Err(SaveError::InvalidMeta("max_bytes must be positive"));
    }
    let file = File::open(path).map_err(|err| io_err("open", &err))?;
    let meta = file.metadata().map_err(|err| io_err("metadata", &err))?;
    let file_len = meta.len();
    if file_len > max_bytes as u64 {
        return Err(SaveError::FileTooLarge {
            limit: max_bytes,
            actual: usize::try_from(file_len).unwrap_or(usize::MAX),
        });
    }

    let initial_cap = usize::try_from(file_len).unwrap_or(0).min(max_bytes);
    let mut buf = Vec::with_capacity(initial_cap);
    let read_limit = (max_bytes as u64).saturating_add(1);
    file.take(read_limit).read_to_end(&mut buf).map_err(|err| io_err("read", &err))?;
    if buf.len() > max_bytes {
        return Err(SaveError::FileTooLarge { limit: max_bytes, actual: buf.len() });
    }
    Ok(buf)
}

/// Encode `meta` and `payload` and write the resulting save envelope atomically to `path`.
pub fn save_to_file<T: Serialize>(path: &Path, meta: &SaveMeta, payload: &T) -> Result<SaveReceipt, SaveError> {
    let bytes = encode_save(meta, payload)?;
    write_save_atomic(path, &bytes)
}

/// Read, verify, optionally migrate, and deserialize a save file from `path`.
pub fn load_from_file<T: DeserializeOwned>(
    path: &Path,
    expected_schema_id: &str,
    expected_schema_version: u32,
    expected_rules_version: Option<&str>,
    migrations: Option<&MigrationRegistry>,
    max_bytes: usize,
) -> Result<LoadedSave<T>, SaveError> {
    let bytes = read_save_file(path, max_bytes)?;
    decode_save(&bytes, expected_schema_id, expected_schema_version, expected_rules_version, migrations, max_bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde::Deserialize;
    use serde_json::json;

    static TEST_DIR_SEQ: AtomicU64 = AtomicU64::new(0);

    struct TestDir {
        path: PathBuf,
    }

    impl TestDir {
        fn new(label: &str) -> Self {
            let seq = TEST_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!("simivo-save-test-{}-{seq}-{label}", std::process::id()));
            fs::create_dir_all(&path).expect("create test dir");
            Self { path }
        }

        fn path(&self) -> &Path {
            &self.path
        }
    }

    impl Drop for TestDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.path);
        }
    }

    #[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct DiskStateV1 {
        tick: u64,
        units: u32,
    }

    #[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct DiskStateV2 {
        tick: u64,
        units: u32,
        morale: u16,
    }

    fn test_meta(schema_version: u32, tick: u64) -> SaveMeta {
        SaveMeta {
            schema_id: "simivo.storage.test".to_string(),
            schema_version,
            rules_version: "storage-r8-v1".to_string(),
            scene_id: "harbor-01".to_string(),
            world_generation: 2,
            saved_tick: tick,
            step_ns: 20_000_000,
            seed: 99,
        }
    }

    fn has_temp_files(dir: &Path) -> bool {
        fs::read_dir(dir)
            .expect("read dir")
            .filter_map(Result::ok)
            .any(|entry| entry.file_name().to_str().is_some_and(|name| name.contains(".simivo-tmp.")))
    }

    #[test]
    fn save_and_load_roundtrip_creates_parents_and_cleans_temp() {
        let root = TestDir::new("roundtrip");
        let save_path = root.path().join("nested/slot0/match.simsave");
        let state = DiskStateV1 { tick: 1000, units: 42 };
        let meta = test_meta(1, 1000);

        let receipt = save_to_file(&save_path, &meta, &state).expect("save to file");
        let raw_disk = fs::read(&save_path).expect("read disk file");
        assert_eq!(receipt.bytes_written, raw_disk.len());
        assert_eq!(receipt.envelope_sha256, sha256_hex(&raw_disk));

        let loaded: LoadedSave<DiskStateV1> =
            load_from_file(&save_path, "simivo.storage.test", 1, Some("storage-r8-v1"), None, DEFAULT_MAX_SAVE_BYTES)
                .expect("load from file");
        assert_eq!(loaded.migrated_from, None);
        assert_eq!(loaded.payload, state);
        assert_eq!(receipt.payload_sha256, loaded.header.payload_sha256);
        assert!(!has_temp_files(save_path.parent().expect("save parent")));
    }

    #[test]
    fn write_save_atomic_overwrites_cleanly_and_handles_raw_bytes() {
        let root = TestDir::new("overwrite");
        let save_path = root.path().join("slot.simsave");

        let first = DiskStateV1 { tick: 10, units: 3 };
        let second = DiskStateV1 { tick: 20, units: 7 };
        let r1 = save_to_file(&save_path, &test_meta(1, 10), &first).expect("write first");
        let r2 = save_to_file(&save_path, &test_meta(1, 20), &second).expect("write second");
        assert_ne!(r1.envelope_sha256, r2.envelope_sha256);

        let loaded: LoadedSave<DiskStateV1> =
            load_from_file(&save_path, "simivo.storage.test", 1, None, None, DEFAULT_MAX_SAVE_BYTES).expect("load");
        assert_eq!(loaded.payload, second);
        assert!(!has_temp_files(root.path()));

        let raw_path = root.path().join("raw.bin");
        let raw_bytes = b"simivo-raw-atomic-test";
        let raw_receipt = write_save_atomic(&raw_path, raw_bytes).expect("write raw bytes");
        assert_eq!(raw_receipt.bytes_written, raw_bytes.len());
        assert_eq!(raw_receipt.envelope_sha256, sha256_hex(raw_bytes));
        assert_eq!(raw_receipt.payload_sha256, raw_receipt.envelope_sha256);
        assert_eq!(fs::read(&raw_path).expect("read raw"), raw_bytes);
    }

    #[test]
    fn write_failures_preserve_existing_files_and_remove_temp_files() {
        let root = TestDir::new("failure");

        assert!(matches!(write_save_atomic(Path::new(""), b"x"), Err(SaveError::Io { op: "validate_path", .. })));
        assert!(matches!(write_save_atomic(Path::new("/"), b"x"), Err(SaveError::Io { op: "validate_path", .. })));
        assert!(matches!(write_save_atomic(Path::new("."), b"x"), Err(SaveError::Io { op: "validate_path", .. })));

        let target_dir = root.path().join("existing_dir");
        fs::create_dir_all(&target_dir).expect("create target dir");
        let dir_err = write_save_atomic(&target_dir, b"cannot-replace-dir");
        assert!(matches!(dir_err, Err(SaveError::Io { op: "rename", .. })));
        assert!(target_dir.is_dir());
        assert!(!has_temp_files(root.path()));

        let valid_path = root.path().join("keep.simsave");
        let original = DiskStateV1 { tick: 50, units: 12 };
        save_to_file(&valid_path, &test_meta(1, 50), &original).expect("save valid");
        let original_bytes = fs::read(&valid_path).expect("read original");

        let mut bad_meta = test_meta(1, 51);
        bad_meta.step_ns = 0;
        assert!(matches!(save_to_file(&valid_path, &bad_meta, &original), Err(SaveError::InvalidMeta(_))));
        assert_eq!(fs::read(&valid_path).expect("re-read original"), original_bytes);
    }

    #[test]
    fn read_save_file_enforces_size_limit_and_reports_missing_file() {
        let root = TestDir::new("limits");
        let missing = root.path().join("missing.simsave");

        assert!(matches!(read_save_file(&missing, 0), Err(SaveError::InvalidMeta(_))));
        assert!(matches!(read_save_file(&missing, 1024), Err(SaveError::Io { op: "open", .. })));

        let file_path = root.path().join("sized.simsave");
        let receipt =
            save_to_file(&file_path, &test_meta(1, 7), &DiskStateV1 { tick: 7, units: 1 }).expect("save sized");
        assert_eq!(
            read_save_file(&file_path, receipt.bytes_written - 1),
            Err(SaveError::FileTooLarge { limit: receipt.bytes_written - 1, actual: receipt.bytes_written })
        );
        let exact = read_save_file(&file_path, receipt.bytes_written).expect("exact limit");
        assert_eq!(exact.len(), receipt.bytes_written);
    }

    #[test]
    fn load_from_file_supports_migrations_and_rejects_corruption() {
        let root = TestDir::new("migrate_corrupt");
        let save_path = root.path().join("v1.simsave");
        save_to_file(&save_path, &test_meta(1, 60), &DiskStateV1 { tick: 60, units: 18 }).expect("save v1");

        let mut migrations = MigrationRegistry::new();
        migrations
            .register_step("simivo.storage.test", 1, 2, |mut value| {
                let obj = value.as_object_mut().ok_or_else(|| "expected object".to_string())?;
                obj.insert("morale".to_string(), json!(100));
                Ok(value)
            })
            .expect("register v1->v2");

        let loaded: LoadedSave<DiskStateV2> = load_from_file(
            &save_path,
            "simivo.storage.test",
            2,
            Some("storage-r8-v1"),
            Some(&migrations),
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect("load migrated");
        assert_eq!(loaded.migrated_from, Some(1));
        assert_eq!(loaded.payload, DiskStateV2 { tick: 60, units: 18, morale: 100 });

        let mut corrupted = fs::read(&save_path).expect("read v1");
        let payload_last = corrupted.len() - 33;
        corrupted[payload_last] ^= 0x01;
        fs::write(&save_path, &corrupted).expect("write corrupted");
        assert!(matches!(
            load_from_file::<DiskStateV2>(
                &save_path,
                "simivo.storage.test",
                2,
                Some("storage-r8-v1"),
                Some(&migrations),
                DEFAULT_MAX_SAVE_BYTES,
            ),
            Err(SaveError::EnvelopeChecksumMismatch { .. })
        ));
    }
}
