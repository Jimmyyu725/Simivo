use std::fmt;

/// Explicit, structured error covering save encoding, integrity verification,
/// atomic I/O, schema migration, entity remapping, and runtime state validation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SaveError {
    InvalidMeta(&'static str),
    FileTooLarge { limit: usize, actual: usize },
    Truncated(&'static str),
    TrailingBytes { extra: usize },
    InvalidMagic { found: String },
    UnsupportedEnvelopeVersion { expected: u32, found: u32 },
    SchemaMismatch { expected: String, found: String },
    RulesVersionMismatch { expected: String, found: String },
    UnsupportedSchemaVersion { schema: String, expected: u32, found: u32 },
    PayloadLengthMismatch { expected: usize, actual: usize },
    PayloadChecksumMismatch { expected: String, actual: String },
    EnvelopeChecksumMismatch { expected: String, actual: String },
    JsonDecode { stage: &'static str, detail: String },
    JsonEncode { detail: String },
    DuplicateMigration { schema: String, from_version: u32 },
    InvalidMigrationStep { schema: String, from_version: u32, to_version: u32 },
    MigrationMissing { schema: String, from_version: u32, target_version: u32 },
    MigrationFailed { schema: String, from_version: u32, to_version: u32, detail: String },
    DuplicateOldEntityId { old_id: u64 },
    DuplicateNewEntityId { new_id: u64 },
    DanglingEntityRef { old_id: u64 },
    InvalidClockState(&'static str),
    InvalidQueueState(&'static str),
    StaleGeneration { expected: u64, found: u64 },
    QueueCapacityExceeded { max_entries: usize },
    Io { op: &'static str, detail: String },
}

impl fmt::Display for SaveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMeta(msg) => write!(f, "invalid save metadata: {msg}"),
            Self::FileTooLarge { limit, actual } => write!(f, "save exceeds max size {limit} bytes (got {actual})"),
            Self::Truncated(stage) => write!(f, "truncated save archive during {stage}"),
            Self::TrailingBytes { extra } => write!(f, "save archive contains {extra} unexpected trailing bytes"),
            Self::InvalidMagic { found } => write!(f, "invalid save magic header: {found:?}"),
            Self::UnsupportedEnvelopeVersion { expected, found } => {
                write!(f, "unsupported save envelope version {found} (expected {expected})")
            }
            Self::SchemaMismatch { expected, found } => {
                write!(f, "save schema mismatch: expected {expected:?}, found {found:?}")
            }
            Self::RulesVersionMismatch { expected, found } => {
                write!(f, "save rules version mismatch: expected {expected:?}, found {found:?}")
            }
            Self::UnsupportedSchemaVersion { schema, expected, found } => {
                write!(f, "unsupported schema version {found} for {schema:?} (current {expected})")
            }
            Self::PayloadLengthMismatch { expected, actual } => {
                write!(f, "save payload length mismatch: header={expected}, actual={actual}")
            }
            Self::PayloadChecksumMismatch { expected, actual } => {
                write!(f, "save payload SHA-256 mismatch: expected {expected}, actual {actual}")
            }
            Self::EnvelopeChecksumMismatch { expected, actual } => {
                write!(f, "save envelope SHA-256 mismatch: expected {expected}, actual {actual}")
            }
            Self::JsonDecode { stage, detail } => write!(f, "save JSON decode failed at {stage}: {detail}"),
            Self::JsonEncode { detail } => write!(f, "save JSON encode failed: {detail}"),
            Self::DuplicateMigration { schema, from_version } => {
                write!(f, "duplicate migration step for {schema:?} from v{from_version}")
            }
            Self::InvalidMigrationStep { schema, from_version, to_version } => {
                write!(f, "invalid migration step for {schema:?}: v{from_version} -> v{to_version}")
            }
            Self::MigrationMissing { schema, from_version, target_version } => {
                write!(f, "missing migration for {schema:?} from v{from_version} to v{target_version}")
            }
            Self::MigrationFailed { schema, from_version, to_version, detail } => {
                write!(f, "migration {schema:?} v{from_version}->v{to_version} failed: {detail}")
            }
            Self::DuplicateOldEntityId { old_id } => write!(f, "duplicate old entity id {old_id} in remap table"),
            Self::DuplicateNewEntityId { new_id } => write!(f, "duplicate target entity id {new_id} in remap table"),
            Self::DanglingEntityRef { old_id } => write!(f, "dangling entity reference {old_id} missing from remap"),
            Self::InvalidClockState(msg) => write!(f, "invalid simulation clock snapshot: {msg}"),
            Self::InvalidQueueState(msg) => write!(f, "invalid queued command/event snapshot: {msg}"),
            Self::StaleGeneration { expected, found } => {
                write!(f, "stale generation {found} (active world generation is {expected})")
            }
            Self::QueueCapacityExceeded { max_entries } => {
                write!(f, "queue capacity exceeded (max {max_entries} entries)")
            }
            Self::Io { op, detail } => write!(f, "save I/O error during {op}: {detail}"),
        }
    }
}

impl std::error::Error for SaveError {}
