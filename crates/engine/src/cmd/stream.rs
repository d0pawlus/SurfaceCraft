//! `mesh.import_stream`, `mesh.store_info`: meshes too big for memory (P8-G1, design doc §9).
//! A scan is read from its file in batches into a chunk store on disk (spatially coherent chunks
//! with bounding boxes and a level-of-detail pyramid, `surfacecraft_geom::chunked`); the store is
//! the input of the out-of-core work that follows (display from LOD, deviation, alignment).
use super::{CmdError, CmdResult, CommandSpec};
use crate::messages as msg;
use crate::{Session, command};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use surfacecraft_doc::LengthUnit;
#[cfg(not(target_arch = "wasm32"))]
use surfacecraft_geom::Aabb;
#[cfg(not(target_arch = "wasm32"))]
use surfacecraft_geom::chunked::disk::ChunkStore;
#[cfg(not(target_arch = "wasm32"))]
use surfacecraft_geom::chunked::{StoreParams, StoreSummary};
use surfacecraft_io::MeshFormat;

use super::mesh::size_check;

/// Parameters of `mesh.import_stream`.
#[derive(Clone, Debug, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ImportStreamIn {
    /// Mesh file: binary or ASCII STL, or binary PLY (read in batches, never held in memory).
    pub path: String,
    /// Directory of the chunk store: created, or empty (or `overwrite`).
    pub store_dir: String,
    /// `stl` or `ply` (default: from the extension, else sniffed).
    #[serde(default)]
    pub format: Option<MeshFormat>,
    /// Factor on import, times `units`. Default 1.
    #[serde(default)]
    pub scale: Option<f64>,
    /// Unit of the file's coordinates, as for `mesh.import`: the store is written in millimetres.
    #[serde(default)]
    pub units: Option<LengthUnit>,
    /// Triangles per chunk, 64 - 262144 (default 65536). Also the memory unit of the import: the
    /// import needs about 54 MiB + 4 x chunk_triangles x (400 + 80 x levels) bytes (252 MiB at the
    /// defaults, at most about 1.1 GB), whatever the size of the file; the spill files take 72
    /// bytes per triangle of disk while it runs.
    #[serde(default)]
    #[schemars(range(min = 64, max = 262144))]
    pub chunk_triangles: Option<usize>,
    /// Coarse levels of detail above full resolution, 0 - 8 (default 5).
    #[serde(default)]
    #[schemars(range(min = 0, max = 8))]
    pub levels: Option<usize>,
    /// Keep per-level vertex and triangle maps, so per-vertex data carries to a level (default true).
    #[serde(default)]
    pub keep_maps: Option<bool>,
    /// Replace the files of an earlier store in `store_dir` (nothing else is ever deleted).
    #[serde(default)]
    pub overwrite: Option<bool>,
}

/// Parameters of `mesh.store_info`.
#[derive(Clone, Debug, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StoreInfoIn {
    /// Directory of the chunk store.
    pub store_dir: String,
    /// Also read every block and check its checksum (default false: the index only).
    #[serde(default)]
    pub verify: Option<bool>,
}

/// One level of a store.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema)]
pub struct LevelOut {
    /// Level (0 = full resolution).
    pub level: usize,
    /// Triangles over all chunks.
    pub triangles: u64,
    /// Vertices over all chunks (a vertex on a chunk seam is stored once per chunk).
    pub vertices: u64,
    /// Clustering cell size, mm (0 at level 0).
    pub cell_size: f64,
    /// Stated error bound, mm: no vertex of level 0 is farther than this from its vertex here, and
    /// no point of this level farther from the full surface (0 at level 0).
    pub error_bound: f64,
    /// Largest measured error over all chunks, mm.
    pub max_error: f64,
}

/// What the import measured about itself.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema)]
pub struct BuildOut {
    /// Most triangles held in memory at once for routing.
    pub peak_buffered_triangles: usize,
    /// Most triangles of one chunk before welding.
    pub max_chunk_triangles: usize,
    /// Disk the spill files took at their peak, bytes (72 per triangle; deleted again).
    pub peak_spill_bytes: u64,
    /// Upper bound of the memory the import needs, MiB (independent of the size of the file).
    pub memory_bound_mib: f64,
}

/// A chunk store.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema)]
pub struct StoreOut {
    /// The store directory.
    pub store_dir: String,
    /// Chunks.
    pub chunks: usize,
    /// Chunk capacity.
    pub chunk_triangles: u32,
    /// Triangles read from the file.
    pub source_triangles: u64,
    /// Triangles stored at full resolution (degenerate ones are dropped).
    pub triangles: u64,
    /// Vertices stored at full resolution.
    pub vertices: u64,
    /// Bounding box minimum.
    pub bbox_min: [f64; 3],
    /// Bounding box maximum.
    pub bbox_max: [f64; 3],
    /// Surface area, mm².
    pub area: f64,
    /// Does the store keep per-level maps?
    pub has_maps: bool,
    /// Levels, full resolution first.
    pub levels: Vec<LevelOut>,
    /// Bytes of the store files.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bytes_on_disk: Option<u64>,
    /// True when every block was read back and checked.
    pub verified: bool,
    /// Present after an import.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub build: Option<BuildOut>,
    /// The unit the store was built in (none for a store that did not record one).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub units: Option<LengthUnit>,
    /// The size check on the bounds, when the unit was not stated and the size looks wrong.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scale_warning: Option<size_check::ScaleWarning>,
}

/// The unit a store was built in, kept beside its files.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
struct UnitsRecord {
    units: LengthUnit,
    stated: bool,
}

#[cfg(not(target_arch = "wasm32"))]
const UNITS_FILE: &str = "units.json";

#[cfg(not(target_arch = "wasm32"))]
fn write_units(dir: &std::path::Path, record: UnitsRecord) -> CmdResult<()> {
    let text = serde_json::to_string(&record).map_err(|e| CmdError::Failed(e.to_string()))?;
    std::fs::write(dir.join(UNITS_FILE), text)
        .map_err(|e| CmdError::failed(msg::stream::CANNOT_RECORD_THE_UNITS, [e.to_string()]))
}

/// Largest units record read or replaced: a real record is a few dozen bytes.
#[cfg(not(target_arch = "wasm32"))]
const MAX_UNITS_RECORD: u64 = 4096;

/// Takes the units record out of the way of a store that is replaced, and returns its bytes so that
/// a rejected call can put them back. A record too large to be ours is refused before anything
/// changes.
#[cfg(not(target_arch = "wasm32"))]
fn take_units_record(dir: &std::path::Path) -> CmdResult<Option<Vec<u8>>> {
    let path = dir.join(UNITS_FILE);
    let size = match std::fs::metadata(&path) {
        Ok(meta) => meta.len(),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(CmdError::failed(msg::stream::CANNOT_READ_UNITS_RECORD, [e.to_string()])),
    };
    if size > MAX_UNITS_RECORD {
        return Err(CmdError::failed(msg::stream::THE_UNITS_RECORD_OF_THE_STORE, []));
    }
    let bytes = std::fs::read(&path)
        .map_err(|e| CmdError::failed(msg::stream::CANNOT_READ_THE_UNITS_RECORD, [e.to_string()]))?;
    std::fs::remove_file(&path)
        .map_err(|e| CmdError::failed(msg::stream::CANNOT_REPLACE_THE_UNITS_RECORD, [e.to_string()]))?;
    Ok(Some(bytes))
}

/// Puts a units record taken by [`take_units_record`] back, after a rejected call.
#[cfg(not(target_arch = "wasm32"))]
fn put_back_units_record(dir: &std::path::Path, previous: Option<Vec<u8>>) -> CmdResult<()> {
    match previous {
        Some(bytes) => std::fs::write(dir.join(UNITS_FILE), bytes)
            .map_err(|e| CmdError::failed(msg::stream::CANNOT_RESTORE_THE_UNITS_RECORD, [e.to_string()])),
        None => Ok(()),
    }
}

/// The units record of a store. A record that is missing, oversized, not UTF-8 or not a record is
/// nothing remembered: the store's files are not touched, and the size check then applies.
#[cfg(not(target_arch = "wasm32"))]
fn read_units(dir: &std::path::Path) -> Option<UnitsRecord> {
    let path = dir.join(UNITS_FILE);
    if std::fs::metadata(&path).ok()?.len() > MAX_UNITS_RECORD {
        return None;
    }
    let text = String::from_utf8(std::fs::read(&path).ok()?).ok()?;
    serde_json::from_str(&text).ok()
}

/// The size check of a store, unless its unit was stated. It takes the robust extent of the chunk
/// boxes, which the index holds: no block is read, so the cost is the number of chunks, and a stray
/// vertex is trimmed like an outlier vertex of a mesh once there are a hundred chunks or more.
#[cfg(not(target_arch = "wasm32"))]
fn store_warning(store: &ChunkStore, triangles: u64, stated: bool) -> Option<size_check::ScaleWarning> {
    if stated || triangles == 0 {
        return None;
    }
    let boxes: Vec<Aabb> = (0..store.chunk_count()).filter_map(|c| store.chunk_bbox(c)).collect();
    size_check::warning_for_extent(size_check::box_extent(&boxes)?, false)
}

/// Whether the store in `dir` is still the store it was: its index opens and every block checks.
#[cfg(not(target_arch = "wasm32"))]
fn store_is_intact(dir: &std::path::Path) -> bool {
    surfacecraft_geom::chunked::disk::open(dir).and_then(|store| store.verify()).is_ok()
}

/// The error of a rejected overwrite. The import's own error comes first; the units record goes back
/// only over an intact store, since otherwise it would describe a store that is no longer there, and
/// a failure to put it back is appended to the import's error.
#[cfg(not(target_arch = "wasm32"))]
fn rejected_overwrite(dir: &std::path::Path, previous: Option<Vec<u8>>, error: CmdError) -> CmdError {
    if previous.is_none() || !store_is_intact(dir) {
        return error;
    }
    match put_back_units_record(dir, previous) {
        Ok(()) => error,
        Err(restore) => appended(error, &restore),
    }
}

/// `error` with the text of `extra` appended to its message, keeping its class (the message
/// `error_then_restore_failed` takes the two texts as its values).
#[cfg(not(target_arch = "wasm32"))]
fn appended(error: CmdError, extra: &CmdError) -> CmdError {
    let message = msg::stream::ERROR_THEN_RESTORE_FAILED;
    let values = [error.text(), extra.text()];
    match error.class() {
        Some(super::Class::Params) => CmdError::params(message, values),
        Some(super::Class::Unavailable) => CmdError::unavailable(message, values),
        Some(super::Class::Failed) => CmdError::failed(message, values),
        // a cancelled command stays cancelled
        None => error,
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn store_out(dir: &str, s: &StoreSummary) -> StoreOut {
    let level0 = s.levels.first();
    let (lo, hi) =
        if s.bbox.is_empty() { ([0.0; 3], [0.0; 3]) } else { (s.bbox.min.coords.into(), s.bbox.max.coords.into()) };
    StoreOut {
        store_dir: dir.to_string(),
        chunks: s.chunks,
        chunk_triangles: s.chunk_triangles,
        source_triangles: s.source_triangles,
        triangles: level0.map_or(0, |l| l.triangles),
        vertices: level0.map_or(0, |l| l.vertices),
        bbox_min: lo,
        bbox_max: hi,
        area: s.area,
        has_maps: s.has_maps,
        levels: s
            .levels
            .iter()
            .map(|l| LevelOut {
                level: l.level,
                triangles: l.triangles,
                vertices: l.vertices,
                cell_size: l.cell_size,
                error_bound: l.error_bound,
                max_error: l.max_error,
            })
            .collect(),
        bytes_on_disk: None,
        verified: false,
        build: None,
        units: None,
        scale_warning: None,
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn params_of(i: &ImportStreamIn) -> CmdResult<StoreParams> {
    let d = StoreParams::default();
    let p = StoreParams {
        chunk_triangles: i.chunk_triangles.unwrap_or(d.chunk_triangles),
        levels: i.levels.unwrap_or(d.levels),
        keep_maps: i.keep_maps.unwrap_or(d.keep_maps),
        max_triangles: d.max_triangles,
    };
    p.validate().map_err(|e| CmdError::Params(e.to_string()))?;
    if i.scale.is_some_and(|s| !(s.is_finite() && s > 0.0)) {
        return Err(CmdError::params(msg::common::SCALE_MUST_BE_POSITIVE, []));
    }
    Ok(p)
}

#[cfg(not(target_arch = "wasm32"))]
fn import_stream(s: &mut Session, i: ImportStreamIn) -> CmdResult<StoreOut> {
    use std::path::Path;
    use surfacecraft_geom::chunked::build::memory_bound_bytes;
    use surfacecraft_io::stream::import::{StreamImportOptions, import_to_store};
    super::require_files(s)?;
    if i.path.is_empty() || i.store_dir.is_empty() {
        return Err(CmdError::params(msg::stream::PATH_AND_STORE_DIR_EMPTY, []));
    }
    let store = params_of(&i)?;
    let opts = StreamImportOptions {
        format: i.format,
        scale: crate::cmd::mesh::units::import_scale(i.scale, i.units).unwrap_or(1.0),
        store,
        overwrite: i.overwrite.unwrap_or(false),
        ..StreamImportOptions::default()
    };
    let dir = Path::new(&i.store_dir);
    let previous = if i.overwrite.unwrap_or(false) { take_units_record(dir)? } else { None };
    let report = match import_to_store(Path::new(&i.path), dir, &opts) {
        Ok(report) => report,
        Err(e) => return Err(rejected_overwrite(dir, previous, e.into())),
    };
    let stated = i.units.is_some();
    let units = i.units.unwrap_or_default();
    write_units(dir, UnitsRecord { units, stated })?;
    let mut out = store_out(&i.store_dir, &report.summary);
    out.bytes_on_disk = Some(report.stats.bytes_on_disk);
    out.units = Some(units);
    let built = surfacecraft_geom::chunked::disk::open(dir).map_err(|e| CmdError::Failed(e.to_string()))?;
    out.scale_warning = store_warning(&built, out.triangles, stated);
    out.build = Some(BuildOut {
        peak_buffered_triangles: report.stats.peak_buffered_triangles,
        max_chunk_triangles: report.stats.max_chunk_triangles,
        peak_spill_bytes: report.stats.peak_spill_bytes,
        memory_bound_mib: memory_bound_bytes(&store) as f64 / (1024.0 * 1024.0),
    });
    Ok(out)
}

#[cfg(target_arch = "wasm32")]
fn import_stream(_s: &mut Session, _i: ImportStreamIn) -> CmdResult<StoreOut> {
    Err(CmdError::unavailable(msg::stream::OUT_OF_CORE_IMPORT_NEEDS_FILES, []))
}

#[cfg(not(target_arch = "wasm32"))]
fn store_info(s: &mut Session, i: StoreInfoIn) -> CmdResult<StoreOut> {
    super::require_files(s)?;
    if i.store_dir.is_empty() {
        return Err(CmdError::params(msg::stream::STORE_DIR_MUST_NOT_BE_EMPTY, []));
    }
    let store = surfacecraft_geom::chunked::disk::open(std::path::Path::new(&i.store_dir))
        .map_err(|e| CmdError::Failed(e.to_string()))?;
    let verified = i.verify.unwrap_or(false);
    if verified {
        store.verify().map_err(|e| CmdError::Failed(e.to_string()))?;
    }
    let mut out = store_out(&i.store_dir, &store.summary());
    out.bytes_on_disk = Some(surfacecraft_geom::chunked::disk::store_bytes(&store, std::path::Path::new(&i.store_dir)));
    out.verified = verified;
    let record = read_units(std::path::Path::new(&i.store_dir));
    out.units = record.map(|r| r.units);
    out.scale_warning = store_warning(&store, out.triangles, record.is_some_and(|r| r.stated));
    Ok(out)
}

#[cfg(target_arch = "wasm32")]
fn store_info(_s: &mut Session, _i: StoreInfoIn) -> CmdResult<StoreOut> {
    Err(CmdError::unavailable(msg::stream::CHUNK_STORES_NEED_FILES, []))
}

/// `mesh.import_stream` and `mesh.store_info`.
pub static COMMANDS: &[CommandSpec] = &[
    command!(
        "mesh.import_stream",
        "Import large mesh...",
        "Mesh",
        false,
        "Imports a large STL/binary PLY from `path` into a chunk store in `store_dir` without holding it in memory: spatially coherent chunks (`chunk_triangles`) with bounding boxes and `levels` of detail with stated error bounds; optional `scale`, `format`, `keep_maps`, `overwrite`. Does not add an object to the document.",
        ImportStreamIn,
        StoreOut,
        import_stream
    ),
    command!(
        "mesh.store_info",
        "Chunk store info",
        "Mesh",
        false,
        "Counts, bounding box, area and per-level error bounds of the chunk store in `store_dir`; `verify` reads every block and checks it (a damaged store is an error).",
        StoreInfoIn,
        StoreOut,
        store_info
    ),
];

#[cfg(all(test, not(target_arch = "wasm32")))]
mod appended_tests {
    use super::*;

    #[test]
    fn a_restore_failure_is_appended_in_a_coded_message_that_keeps_the_class() {
        let extra = CmdError::Failed("disk full".into());
        let params = appended(CmdError::Params("bad".into()), &extra);
        assert!(matches!(&params, CmdError::Coded(super::super::Class::Params, d)
            if d.code() == Some("error_then_restore_failed") && d.text() == "bad; disk full"));
        let unavailable = appended(CmdError::Unavailable("busy".into()), &extra);
        assert_eq!(unavailable.class(), Some(super::super::Class::Unavailable));
        assert_eq!(unavailable.text(), "busy; disk full");
    }

    #[test]
    fn a_cancelled_command_stays_cancelled() {
        let extra = CmdError::Failed("disk full".into());
        assert_eq!(appended(CmdError::Cancelled, &extra), CmdError::Cancelled);
    }
}
