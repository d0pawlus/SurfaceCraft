//! Messages of the `stream` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `{}; {}`: an error, then the failure to put the units record back
pub const ERROR_THEN_RESTORE_FAILED: Message = Message::new("error_then_restore_failed", "{}; {}");
/// `cannot read the units record: {}`
pub const CANNOT_READ_THE_UNITS_RECORD: Message =
    Message::new("cannot_read_the_units_record", "cannot read the units record: {}");
/// `cannot read the units record of the store: {}`
pub const CANNOT_READ_UNITS_RECORD: Message =
    Message::new("cannot_read_units_record", "cannot read the units record of the store: {}");
/// `cannot record the units: {}`
pub const CANNOT_RECORD_THE_UNITS: Message = Message::new("cannot_record_the_units", "cannot record the units: {}");
/// `cannot replace the units record: {}`
pub const CANNOT_REPLACE_THE_UNITS_RECORD: Message =
    Message::new("cannot_replace_the_units_record", "cannot replace the units record: {}");
/// `cannot restore the units record: {}`
pub const CANNOT_RESTORE_THE_UNITS_RECORD: Message =
    Message::new("cannot_restore_the_units_record", "cannot restore the units record: {}");
/// `chunk stores need files, which the browser build does not have`
pub const CHUNK_STORES_NEED_FILES: Message =
    Message::new("chunk_stores_need_files", "chunk stores need files, which the browser build does not have");
/// `out-of-core import needs files, which the browser build does not have`
pub const OUT_OF_CORE_IMPORT_NEEDS_FILES: Message = Message::new(
    "out_of_core_import_needs_files",
    "out-of-core import needs files, which the browser build does not have",
);
/// `'path' and 'store_dir' must not be empty`
pub const PATH_AND_STORE_DIR_EMPTY: Message =
    Message::new("path_and_store_dir_empty", "`path` and `store_dir` must not be empty");
/// `'store_dir' must not be empty`
pub const STORE_DIR_MUST_NOT_BE_EMPTY: Message =
    Message::new("store_dir_must_not_be_empty", "`store_dir` must not be empty");
/// `the units record of the store is too large to replace: remove it first`
pub const THE_UNITS_RECORD_OF_THE_STORE: Message = Message::new(
    "the_units_record_of_the_store",
    "the units record of the store is too large to replace: remove it first",
);

/// Every message of this area.
pub const ALL: &[Message] = &[
    ERROR_THEN_RESTORE_FAILED,
    CANNOT_READ_THE_UNITS_RECORD,
    CANNOT_READ_UNITS_RECORD,
    CANNOT_RECORD_THE_UNITS,
    CANNOT_REPLACE_THE_UNITS_RECORD,
    CANNOT_RESTORE_THE_UNITS_RECORD,
    CHUNK_STORES_NEED_FILES,
    OUT_OF_CORE_IMPORT_NEEDS_FILES,
    PATH_AND_STORE_DIR_EMPTY,
    STORE_DIR_MUST_NOT_BE_EMPTY,
    THE_UNITS_RECORD_OF_THE_STORE,
];
