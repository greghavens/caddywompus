//! Result post-processing (§7 of the extensions reference): the document-side
//! result model of the study's mesh database, the blob persistence of mesh and values
//! fragments, the blobs zip naming and packing rules, and the five §7.3 text
//! commands.
//!
//! [`MeshDb`] is the one-per-study-result result database: it owns domains,
//! domain points, sample points, meshes, mesh fragments, fields, values
//! fragments, the results descriptor, the solver data payloads, the element
//! dimensions and the revision id (§7.1). The viewport-side result display
//! (scene meshes, probes, clipping planes, legend settings and the display
//! filter pipeline of §7.4) belongs to the rendering layer and is not part
//! of this crate.
//!
//! [`BinaryFile`] is the seekable binary stream the blob layer is built on
//! (§7.1); it is an in-memory stream and returns `std::io::Result` — the
//! blob layer maps failures onto the named §7.2 errors.
//!
//! §7.6 (the consolidated generative-design result XML) is excluded
//! (cloud): stored generative payloads are preserved unchanged through
//! document round trips (see [`crate::persist`]), with no generative
//! setup, result parser or viewer required.
//!
//! Error-code mapping for the named blob errors (a port choice): the
//! *missing-file* errors are caller-triggerable state
//! checks, so code 3; the read/write failures are operation failures, code 5.

use std::cell::RefCell;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use cw_math::Vector3;
use cw_zip::ZipArchive;
use cw_zip::layout::ArchiveBuilder;
use cw_zip::write::WriterOptions;

use crate::error::{ErrorCode, SimError};
mod native;

/// The blob extension of a mesh fragment (§7.2).
pub const MESH_FRAGMENT_BLOB_EXTENSION: &str = ".msh_frag";
/// The blob extension of a values fragment (§7.2).
pub const VALUES_FRAGMENT_BLOB_EXTENSION: &str = ".res_frag";
/// The manifest file a mesh preview requires (§7.2).
pub const MESH_PREVIEW_MANIFEST_FILE: &str = "meshManifest.xml";

/// The error message when the mesh fragment blob file is missing.
pub const MESH_FRAGMENT_BLOB_FILE_DOESNT_EXIST: &str = "the mesh fragment blob file does not exist";
/// The error message when the values fragment blob file is missing.
pub const VALUES_FRAGMENT_BLOB_FILE_DOESNT_EXIST: &str =
    "the values fragment blob file does not exist";
/// The error message when a mesh fragment blob cannot be read.
pub const FAIL_UNABLE_TO_READ_MESH_FRAGMENT_BLOB_DATA: &str =
    "the mesh fragment blob data could not be read";
/// The error message when a mesh fragment blob cannot be written.
pub const FAIL_UNABLE_TO_WRITE_MESH_FRAGMENT_BLOB_DATA: &str =
    "the mesh fragment blob data could not be written";
/// The error message when a values fragment blob cannot be read.
pub const FAIL_UNABLE_TO_READ_VALUES_FRAGMENT_BLOB_DATA: &str =
    "the values fragment blob data could not be read";
/// The error message when a values fragment blob cannot be written.
pub const FAIL_UNABLE_TO_WRITE_VALUES_FRAGMENT_BLOB_DATA: &str =
    "the values fragment blob data could not be written";
/// The error message when a mesh preview has no manifest file.
pub const MESH_PREVIEW_MANIFEST_MISSING: &str = "the mesh preview manifest file is missing";
/// The status entry a failed blob adds while the blobs zip is packed (§7.2:
/// the failure adds an "archiving failed" error to the status and continues).
pub const ARCHIVING_FAILED: &str = "archiving failed";
/// A seekable binary stream over a shared byte buffer (§7.1: the I/O
/// primitive for blobs, implementing the binary read/write stream
/// interfaces).
/// interfaces).
///
/// Sub-streams made with [`BinaryFile::make_sub_stream`] share the bytes with
/// their parent but keep an independent cursor. `read_s` reads a length-prefixed
/// (u32 little-endian) UTF-8 string and `read_byte_array` / `write_byte_array`
/// transfer a u32 little-endian length followed by the raw bytes; the specification
/// does not fix the exact prefix encoding, so this is the direct
/// reading.
#[derive(Debug, Clone)]
pub struct BinaryFile {
    data: Rc<RefCell<Vec<u8>>>,
    pos: usize,
}

impl BinaryFile {
    /// An empty stream.
    #[must_use]
    pub fn new() -> Self {
        Self {
            data: Rc::new(RefCell::new(Vec::new())),
            pos: 0,
        }
    }

    /// Reads exactly `n` bytes at the cursor and advances it.
    ///
    /// # Errors
    /// [`io::ErrorKind::UnexpectedEof`] when fewer than `n` bytes remain;
    /// [`io::ErrorKind::InvalidInput`] when the length overflows.
    pub fn read(&mut self, n: usize) -> io::Result<Vec<u8>> {
        let end = self
            .pos
            .checked_add(n)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "read length overflows"))?;
        let out = {
            let data = self.data.borrow();
            if end > data.len() {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "read past the end of the stream",
                ));
            }
            data[self.pos..end].to_vec()
        };
        self.pos = end;
        Ok(out)
    }

    /// Reads a length-prefixed (u32 little-endian) UTF-8 string.
    ///
    /// # Errors
    /// Whatever [`BinaryFile::read_byte_array`] reports, plus
    /// [`io::ErrorKind::InvalidData`] for invalid UTF-8.
    pub fn read_s(&mut self) -> io::Result<String> {
        let bytes = self.read_byte_array()?;
        String::from_utf8(bytes).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
    }

    /// Reads a u32 little-endian length followed by that many raw bytes.
    ///
    /// # Errors
    /// [`io::ErrorKind::UnexpectedEof`] when the prefix or the payload runs
    /// past the end of the stream.
    pub fn read_byte_array(&mut self) -> io::Result<Vec<u8>> {
        let prefix = self.read(4)?;
        let mut arr = [0u8; 4];
        arr.copy_from_slice(&prefix);
        let n = u32::from_le_bytes(arr) as usize;
        self.read(n)
    }

    /// Writes raw bytes at the cursor and advances it. When the cursor
    /// sits past the end of the buffer (after a seek beyond the end), the
    /// gap is zero-filled.
    ///
    /// # Errors
    /// Never fails in this in-memory port; the signature mirrors the
    /// reference's stream interface.
    pub fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        let mut data = self.data.borrow_mut();
        let end = self.pos + bytes.len();
        if end > data.len() {
            data.resize(end, 0);
        }
        data[self.pos..end].copy_from_slice(bytes);
        self.pos = end;
        Ok(())
    }

    /// Writes a u32 little-endian length followed by the raw bytes.
    ///
    /// # Errors
    /// [`io::ErrorKind::InvalidInput`] when the payload exceeds `u32::MAX` bytes.
    pub fn write_byte_array(&mut self, bytes: &[u8]) -> io::Result<()> {
        let n = u32::try_from(bytes.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "byte array too long"))?;
        self.write(&n.to_le_bytes())?;
        self.write(bytes)
    }

    /// Moves the cursor. Seeking past the end is allowed; a later read then
    /// fails with `UnexpectedEof`.
    ///
    /// # Errors
    /// [`io::ErrorKind::InvalidInput`] when the position overflows the address
    /// space.
    pub fn seek(&mut self, pos: u64) -> io::Result<()> {
        self.pos = usize::try_from(pos)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "position overflows"))?;
        Ok(())
    }

    /// The cursor position in bytes.
    #[must_use]
    pub fn get_cur_pos(&self) -> u64 {
        self.pos as u64
    }

    /// The buffer length in bytes.
    #[must_use]
    pub fn size(&self) -> u64 {
        self.data.borrow().len() as u64
    }

    /// True when the cursor is at or past the end of the buffer.
    #[must_use]
    pub fn eof(&self) -> bool {
        self.pos >= self.data.borrow().len()
    }

    /// Flushes the stream. An in-memory buffer has nothing pending, so this
    /// always succeeds.
    pub fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }

    /// A sub-stream sharing these bytes with an independent cursor starting at
    /// the beginning.
    #[must_use]
    pub fn make_sub_stream(&self) -> Self {
        Self {
            data: Rc::clone(&self.data),
            pos: 0,
        }
    }
}

impl Default for BinaryFile {
    fn default() -> Self {
        Self::new()
    }
}

/// Parses a GUID string (hyphens optional, 32 hex digits) into its 16 bytes
/// in memory order: the first three groups are little-endian per group, the
/// last group is big-endian (the standard GUID string layout).
fn parse_uuid(text: &str) -> Option<[u8; 16]> {
    let mut hex = [0u8; 32];
    let mut filled = 0;
    for ch in text.bytes() {
        if ch == b'-' {
            continue;
        }
        if filled == 32 {
            return None;
        }
        hex[filled] = ch;
        filled += 1;
    }
    if filled != 32 {
        return None;
    }
    let mut pairs = [0u8; 16];
    for i in 0..16 {
        let hi = (hex[2 * i] as char).to_digit(16)?;
        let lo = (hex[2 * i + 1] as char).to_digit(16)?;
        pairs[i] = (hi * 16 + lo) as u8;
    }
    Some([
        pairs[3], pairs[2], pairs[1], pairs[0], pairs[5], pairs[4], pairs[7], pairs[6], pairs[8],
        pairs[9], pairs[10], pairs[11], pairs[12], pairs[13], pairs[14], pairs[15],
    ])
}

/// Formats 16 bytes into the GUID string form: bytes in increasing memory order,
/// high nibble first, lowercase hex grouped 8-4-4-4-12 (§7.2).
fn format_uuid(bytes: &[u8; 16]) -> String {
    fn group(bytes: &[u8]) -> String {
        bytes.iter().map(|b| format!("{b:02x}")).collect()
    }
    format!(
        "{}-{}-{}-{}-{}",
        group(&bytes[0..4]),
        group(&bytes[4..6]),
        group(&bytes[6..8]),
        group(&bytes[8..10]),
        group(&bytes[10..16])
    )
}

/// The blobs zip name (§7.2, `blobsZipFilename`): an absent or empty
/// `ContentRevision` gives the empty string. Otherwise the revision is parsed
/// as a UUID and three 16-byte values — the bytes the mesh DB stores at
/// offset `0x08`, the asset GUID and the parsed revision UUID — are combined
/// by independent byte-wise addition modulo 256, formatted with
/// [`format_uuid`] and wrapped as `sim-<uuid>.zip`. A malformed revision gives
/// the empty string (the reference's behaviour is UNCERTAIN U-18).
#[must_use]
pub fn blobs_zip_name(revision: &str, mesh_db_bytes: &[u8; 16], asset_guid: &[u8; 16]) -> String {
    if revision.is_empty() {
        return String::new();
    }
    let Some(revision_uuid) = parse_uuid(revision) else {
        return String::new();
    };
    let mut sum = [0u8; 16];
    for i in 0..16 {
        sum[i] = mesh_db_bytes[i]
            .wrapping_add(asset_guid[i])
            .wrapping_add(revision_uuid[i]);
    }
    format!("sim-{}.zip", format_uuid(&sum))
}

/// Checks the mesh preview prerequisite (§7.2): a `meshManifest.xml` must
/// exist in `folder` for a mesh preview.
///
/// # Errors
/// [`MESH_PREVIEW_MANIFEST_MISSING`] (code 3) when the manifest file is absent.
pub fn check_mesh_preview_manifest(folder: &Path) -> Result<(), SimError> {
    if folder.join(MESH_PREVIEW_MANIFEST_FILE).exists() {
        Ok(())
    } else {
        Err(SimError::new(
            ErrorCode::BadApiCall,
            MESH_PREVIEW_MANIFEST_MISSING,
        ))
    }
}

/// Which fragment a blob belongs to; selects the named §7.2 error pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BlobKind {
    MeshFragment,
    ValuesFragment,
}

fn blob_missing_name(kind: BlobKind) -> &'static str {
    match kind {
        BlobKind::MeshFragment => MESH_FRAGMENT_BLOB_FILE_DOESNT_EXIST,
        BlobKind::ValuesFragment => VALUES_FRAGMENT_BLOB_FILE_DOESNT_EXIST,
    }
}

fn blob_read_failure_name(kind: BlobKind) -> &'static str {
    match kind {
        BlobKind::MeshFragment => FAIL_UNABLE_TO_READ_MESH_FRAGMENT_BLOB_DATA,
        BlobKind::ValuesFragment => FAIL_UNABLE_TO_READ_VALUES_FRAGMENT_BLOB_DATA,
    }
}

fn blob_write_failure_name(kind: BlobKind) -> &'static str {
    match kind {
        BlobKind::MeshFragment => FAIL_UNABLE_TO_WRITE_MESH_FRAGMENT_BLOB_DATA,
        BlobKind::ValuesFragment => FAIL_UNABLE_TO_WRITE_VALUES_FRAGMENT_BLOB_DATA,
    }
}

fn map_read_failure(kind: BlobKind, err: io::Error) -> SimError {
    if err.kind() == io::ErrorKind::NotFound {
        SimError::new(ErrorCode::BadApiCall, blob_missing_name(kind))
    } else {
        SimError::new(ErrorCode::OperationFailed, blob_read_failure_name(kind))
    }
}

fn map_write_failure(kind: BlobKind, _err: io::Error) -> SimError {
    SimError::new(ErrorCode::OperationFailed, blob_write_failure_name(kind))
}

fn zip_failure(what: &str, err: cw_zip::ZipError) -> SimError {
    SimError::new(
        ErrorCode::OperationFailed,
        format!("blobs zip {what} failed: {err}"),
    )
}

/// Where the fragment blobs live (§7.2): inside the document stream when
/// external blobs are off, or as separate files in the `.Blobs` side folder
/// when they are on.
#[derive(Debug, Clone)]
enum BlobStore {
    /// The document stream: one in-memory byte buffer with a name-to-(offset,
    /// length) index.
    Internal {
        stream: BinaryFile,
        index: Vec<(String, u64, u64)>,
    },
    /// The `.Blobs` side folder: one file per blob.
    External { folder: PathBuf },
}

impl BlobStore {
    fn new_internal() -> Self {
        Self::Internal {
            stream: BinaryFile::new(),
            index: Vec::new(),
        }
    }

    fn new_external(folder: PathBuf) -> Self {
        Self::External { folder }
    }

    const fn use_external(&self) -> bool {
        matches!(self, Self::External { .. })
    }

    fn write_blob(&mut self, name: &str, data: &[u8]) -> io::Result<()> {
        match self {
            Self::Internal { stream, index } => {
                let offset = stream.size();
                stream.seek(offset)?;
                stream.write(data)?;
                match index.iter_mut().find(|(n, _, _)| n == name) {
                    Some(entry) => {
                        entry.1 = offset;
                        entry.2 = data.len() as u64;
                    }
                    None => index.push((name.to_string(), offset, data.len() as u64)),
                }
                Ok(())
            }
            Self::External { folder } => {
                fs::create_dir_all(folder.as_path())?;
                fs::write(folder.join(name), data)
            }
        }
    }

    fn read_blob(&self, name: &str) -> io::Result<Vec<u8>> {
        match self {
            Self::Internal { stream, index } => {
                let (offset, len) = index
                    .iter()
                    .find(|(n, _, _)| n == name)
                    .map(|(_, o, l)| (*o, *l))
                    .ok_or_else(|| {
                        io::Error::new(
                            io::ErrorKind::NotFound,
                            format!("blob {name:?} is not in the document stream"),
                        )
                    })?;
                let mut stream = stream.clone();
                stream.seek(offset)?;
                let n = usize::try_from(len).map_err(|_| {
                    io::Error::new(io::ErrorKind::InvalidInput, "blob length overflows")
                })?;
                stream.read(n)
            }
            Self::External { folder } => fs::read(folder.join(name)),
        }
    }

    /// The names of every stored blob, for the blobs zip (§7.2: the zip packs
    /// the blobs of every domain and every scene mesh container; the port's
    /// only blobs are the fragment blobs, so every stored blob is packed).
    /// An absent external folder holds no blobs.
    fn blob_names(&mut self) -> io::Result<Vec<String>> {
        match self {
            Self::Internal { index, .. } => Ok(index.iter().map(|(n, _, _)| n.clone()).collect()),
            Self::External { folder } => {
                let mut names = Vec::new();
                match fs::read_dir(folder) {
                    Err(err) if err.kind() == io::ErrorKind::NotFound => {}
                    Err(err) => return Err(err),
                    Ok(entries) => {
                        for entry in entries {
                            names.push(entry?.file_name().to_string_lossy().into_owned());
                        }
                    }
                }
                Ok(names)
            }
        }
    }
}

/// A packed blobs zip (§7.2): the zip bytes plus the status entries the
/// failed blobs added while packing.
#[derive(Debug, Clone, PartialEq)]
pub struct BlobsZip {
    /// The zip archive bytes.
    pub bytes: Vec<u8>,
    /// One `"archiving failed"` status entry per blob that could not be read
    /// or added (packing continued past each failure).
    pub archiving_failures: Vec<String>,
}

/// A result domain (§7.1): one of the domains the mesh DB owns.
#[derive(Debug, Clone, PartialEq)]
pub struct Domain {
    /// The stable id inside the mesh DB, from 1.
    pub id: u32,
}

/// A point of a result domain (§7.1).
#[derive(Debug, Clone, PartialEq)]
pub struct DomainPoint {
    /// The stable id inside the mesh DB, from 1.
    pub id: u32,
    /// The domain the point belongs to.
    pub domain_id: u32,
    /// The point's position.
    pub position: Vector3,
}

/// A sample point (§7.1).
#[derive(Debug, Clone, PartialEq)]
pub struct SamplePoint {
    /// The stable id inside the mesh DB, from 1.
    pub id: u32,
    /// The point's position.
    pub position: Vector3,
}

/// A mesh (§7.1).
#[derive(Debug, Clone, PartialEq)]
pub struct Mesh {
    /// The stable id inside the mesh DB, from 1.
    pub id: u32,
}

/// A mesh fragment (§7.1): a blob-backed piece of mesh data, stored as a
/// `.msh_frag` blob keyed by the fragment id (§7.2).
#[derive(Debug, Clone, PartialEq)]
pub struct MeshFragment {
    /// The stable id inside the mesh DB, from 1; the blob file is named
    /// `<id>.msh_frag`.
    pub id: u32,
}

/// A values fragment (§7.1): a blob-backed piece of result values, stored as
/// a `.res_frag` blob keyed by the fragment id (§7.2).
#[derive(Debug, Clone, PartialEq)]
pub struct ValuesFragment {
    /// The stable id inside the mesh DB, from 1; the blob file is named
    /// `<id>.res_frag`.
    pub id: u32,
}

/// The kind of a result field (§7.1). This is not one of the 35 §20 API
/// enums; the specification gives no numeric values for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FieldKind {
    /// A scalar field: one value per entry.
    Scalar,
    /// A vector field: one vector per entry.
    Vector,
    /// A tensor2 field: one tensor per entry.
    Tensor2,
    /// A displacement field: one displacement vector per entry.
    Displacement,
}

/// The per-entry values of a field (§7.1).
#[derive(Debug, Clone, PartialEq)]
pub enum FieldValues {
    /// One scalar value per entry.
    Scalar(Vec<f64>),
    /// One vector per entry.
    Vector(Vec<Vector3>),
    /// One tensor per entry, six independent components in Reissner order
    /// xx, yy, zz, xy, yz, zx. The component count is not specified by the
    /// reference (open spec question).
    Tensor2(Vec<[f64; 6]>),
    /// One displacement vector per entry.
    Displacement(Vec<Vector3>),
}

/// A result field (§7.1): a named result quantity over the mesh entries.
#[derive(Debug, Clone, PartialEq)]
pub struct Field {
    /// The stable id inside the mesh DB, from 1.
    pub id: u32,
    /// The field kind, matching [`Field::values`].
    pub kind: FieldKind,
    /// The field name.
    pub name: String,
    /// The per-entry values.
    pub values: FieldValues,
}

/// The result mesh database (§7.1): one per study result, owned by the
/// [`crate::study::Study`]. A document entity (meta type, version) owning
/// domains, domain points, sample points, meshes, mesh fragments, fields,
/// values fragments, the results descriptor, the solver data payloads, the
/// element dimensions and the revision id.
///
/// The fragment blobs persist through the blob store (§7.2): inside the
/// document stream by default, or as separate files in the `.Blobs` side
/// folder when external blobs are on.
#[derive(Debug, Clone)]
pub struct MeshDb {
    /// The entity version (§7.1).
    /// Migration of older result layouts is not specified and is not modelled.
    version: u32,
    /// The `ContentRevision` string member (§7.2); absent or empty gives the
    /// empty blobs zip name.
    content_revision: Option<String>,
    /// The 16 identity bytes of the mesh DB
    /// entity (§7.2: one of the three values the blobs zip name combines).
    entity_bytes: [u8; 16],
    /// The revision id (§7.1).
    revision_id: u64,
    /// The results descriptor payload (§7.1); the specification does not fix its
    /// structure, so it is stored opaquely.
    results_descriptor: Vec<u8>,
    /// The element dimensions payload (§7.1); likewise stored opaquely.
    element_dimensions: Vec<u8>,
    /// `solverDataSummary` (§7.1): the solver summary payload, opaque.
    solver_data_summary: Option<Vec<u8>>,
    /// `solverDataMeshDetails` (§7.1): the mesh details payload, opaque.
    solver_data_mesh_details: Option<Vec<u8>>,
    /// `solverOutput` (§7.1): the solver output payload, opaque.
    solver_output: Option<Vec<u8>>,
    domains: Vec<Domain>,
    domain_points: Vec<DomainPoint>,
    sample_points: Vec<SamplePoint>,
    meshes: Vec<Mesh>,
    mesh_fragments: Vec<MeshFragment>,
    fields: Vec<Field>,
    values_fragments: Vec<ValuesFragment>,
    blobs: BlobStore,
    next_domain_id: u32,
    next_domain_point_id: u32,
    next_sample_point_id: u32,
    next_mesh_id: u32,
    next_mesh_fragment_id: u32,
    next_field_id: u32,
    next_values_fragment_id: u32,
}

impl MeshDb {
    /// A fresh mesh DB with the blobs inside the document stream (external
    /// blobs off, §7.2).
    #[must_use]
    pub fn new() -> Self {
        Self {
            version: 1,
            content_revision: None,
            entity_bytes: [0; 16],
            revision_id: 0,
            results_descriptor: Vec::new(),
            element_dimensions: Vec::new(),
            solver_data_summary: None,
            solver_data_mesh_details: None,
            solver_output: None,
            domains: Vec::new(),
            domain_points: Vec::new(),
            sample_points: Vec::new(),
            meshes: Vec::new(),
            mesh_fragments: Vec::new(),
            fields: Vec::new(),
            values_fragments: Vec::new(),
            blobs: BlobStore::new_internal(),
            next_domain_id: 1,
            next_domain_point_id: 1,
            next_sample_point_id: 1,
            next_mesh_id: 1,
            next_mesh_fragment_id: 1,
            next_field_id: 1,
            next_values_fragment_id: 1,
        }
    }

    /// A mesh DB whose blobs are separate files in the `.Blobs` side folder
    /// `folder` (§7.2: external blobs on).
    #[must_use]
    pub fn with_external_blobs(folder: impl Into<PathBuf>) -> Self {
        Self {
            blobs: BlobStore::new_external(folder.into()),
            ..Self::new()
        }
    }

    /// The entity's meta type (§7.1).
    #[must_use]
    pub const fn meta_type(&self) -> &'static str {
        "MeshDatabase"
    }

    /// The entity version (§7.1). A fresh entity carries version 1.
    #[must_use]
    pub const fn version(&self) -> u32 {
        self.version
    }

    /// The `ContentRevision` string member (§7.2), if present.
    #[must_use]
    pub fn content_revision(&self) -> Option<&str> {
        self.content_revision.as_deref()
    }

    /// Stores the `ContentRevision` string member.
    pub fn set_content_revision(&mut self, revision: Option<String>) {
        self.content_revision = revision;
    }

    /// The 16 bytes stored at offset `0x08` of the entity (§7.2), zero until
    /// set.
    #[must_use]
    pub const fn entity_bytes(&self) -> &[u8; 16] {
        &self.entity_bytes
    }

    /// Stores the 16 bytes at offset `0x08` of the entity (§7.2).
    pub const fn set_entity_bytes(&mut self, bytes: [u8; 16]) {
        self.entity_bytes = bytes;
    }

    /// The revision id (§7.1).
    #[must_use]
    pub const fn revision_id(&self) -> u64 {
        self.revision_id
    }

    /// Stores the revision id.
    pub const fn set_revision_id(&mut self, revision_id: u64) {
        self.revision_id = revision_id;
    }

    /// The results descriptor payload (§7.1).
    #[must_use]
    pub fn results_descriptor(&self) -> &[u8] {
        &self.results_descriptor
    }

    /// Stores the results descriptor payload.
    pub fn set_results_descriptor(&mut self, payload: Vec<u8>) {
        self.results_descriptor = payload;
    }

    /// The element dimensions payload (§7.1).
    #[must_use]
    pub fn element_dimensions(&self) -> &[u8] {
        &self.element_dimensions
    }

    /// Stores the element dimensions payload.
    pub fn set_element_dimensions(&mut self, payload: Vec<u8>) {
        self.element_dimensions = payload;
    }

    /// `solverDataSummary` (§7.1): the opaque solver summary payload, if any.
    #[must_use]
    pub fn solver_data_summary(&self) -> Option<&[u8]> {
        self.solver_data_summary.as_deref()
    }

    /// Stores the solver summary payload.
    pub fn set_solver_data_summary(&mut self, data: Option<Vec<u8>>) {
        self.solver_data_summary = data;
    }

    /// `solverDataMeshDetails` (§7.1): the opaque mesh details payload, if any.
    #[must_use]
    pub fn solver_data_mesh_details(&self) -> Option<&[u8]> {
        self.solver_data_mesh_details.as_deref()
    }

    /// Stores the mesh details payload.
    pub fn set_solver_data_mesh_details(&mut self, data: Option<Vec<u8>>) {
        self.solver_data_mesh_details = data;
    }

    /// `solverOutput` (§7.1): the opaque solver output payload, if any.
    #[must_use]
    pub fn solver_output(&self) -> Option<&[u8]> {
        self.solver_output.as_deref()
    }

    /// Stores the solver output payload.
    pub fn set_solver_output(&mut self, data: Option<Vec<u8>>) {
        self.solver_output = data;
    }

    /// True when the blobs live as separate files in the `.Blobs` side folder
    /// (§7.2: the on state of the external-blobs text command).
    #[must_use]
    pub const fn use_external_blobs(&self) -> bool {
        self.blobs.use_external()
    }

    /// `makeDomain`: creates a domain with the next id (§7.1).
    pub fn make_domain(&mut self) -> Domain {
        let id = self.next_domain_id;
        self.next_domain_id += 1;
        let domain = Domain { id };
        self.domains.push(domain.clone());
        domain
    }

    /// `domain`: the domain with the given id, if any.
    #[must_use]
    pub fn domain(&self, id: u32) -> Option<&Domain> {
        self.domains.iter().find(|domain| domain.id == id)
    }

    /// `domains`: every domain, in creation order.
    #[must_use]
    pub fn domains(&self) -> &[Domain] {
        &self.domains
    }

    /// Creates a point of the domain `domain_id` (§7.1 domain points; the
    /// `make*` prefix follows the reference's creation-method naming).
    pub fn make_domain_point(&mut self, domain_id: u32, position: Vector3) -> DomainPoint {
        let id = self.next_domain_point_id;
        self.next_domain_point_id += 1;
        let point = DomainPoint {
            id,
            domain_id,
            position,
        };
        self.domain_points.push(point.clone());
        point
    }

    /// Every domain point, in creation order (§7.1).
    #[must_use]
    pub fn domain_points(&self) -> &[DomainPoint] {
        &self.domain_points
    }

    /// `makeSamplePoint`: creates a sample point (§7.1 sample points).
    pub fn make_sample_point(&mut self, position: Vector3) -> SamplePoint {
        let id = self.next_sample_point_id;
        self.next_sample_point_id += 1;
        let point = SamplePoint { id, position };
        self.sample_points.push(point.clone());
        point
    }

    /// Every sample point, in creation order (§7.1).
    #[must_use]
    pub fn sample_points(&self) -> &[SamplePoint] {
        &self.sample_points
    }

    /// `makeMesh`: creates a mesh with the next id (§7.1).
    pub fn make_mesh(&mut self) -> Mesh {
        let id = self.next_mesh_id;
        self.next_mesh_id += 1;
        let mesh = Mesh { id };
        self.meshes.push(mesh.clone());
        mesh
    }

    /// Every mesh, in creation order (§7.1).
    #[must_use]
    pub fn meshes(&self) -> &[Mesh] {
        &self.meshes
    }

    /// `makeMeshFragment`: creates a mesh fragment with the next id (§7.1).
    /// The fragment's blob is written and read separately (§7.2).
    pub fn make_mesh_fragment(&mut self) -> MeshFragment {
        let id = self.next_mesh_fragment_id;
        self.next_mesh_fragment_id += 1;
        let fragment = MeshFragment { id };
        self.mesh_fragments.push(fragment.clone());
        fragment
    }

    // A preview-only run must not re-use a previous grid, even when their
    // vertex counts coincide. A later analysis fragment advances the key.
    fn preview_key(&self, standalone: bool) -> String {
        let name = if standalone {
            "display-only"
        } else {
            "preview"
        };
        format!("{name}-{}.msh_light", self.next_mesh_fragment_id)
    }
    pub(crate) fn keep_mesh_preview(
        &mut self,
        standalone: bool,
        bytes: &[u8],
    ) -> Result<(), SimError> {
        self.blobs
            .write_blob(&self.preview_key(standalone), bytes)
            .map_err(|e| map_write_failure(BlobKind::MeshFragment, e))
    }

    fn optional_grid_blob(&self, name: &str) -> Result<Option<Vec<u8>>, SimError> {
        match self.blobs.read_blob(name) {
            Ok(data) => Ok(Some(data)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(map_read_failure(BlobKind::MeshFragment, e)),
        }
    }

    fn field_key(&self) -> String {
        format!("field-grid-{}.id", self.next_field_id)
    }

    // Mesh generation preserves previous fields. Remember their ordered
    // analysis nodes before changing either the display or the solver mesh.
    pub(crate) fn pin_field_grid(&mut self) -> Result<(), SimError> {
        if self.fields.is_empty() {
            return Ok(());
        }
        let name = self.field_key();
        if self.optional_grid_blob(&name)?.is_none() {
            let id = self.mesh_fragments.last().map(|m| m.id.to_le_bytes());
            self.blobs
                .write_blob(&name, id.as_ref().map_or(&[], |a| a.as_slice()))
                .map_err(|e| map_write_failure(BlobKind::MeshFragment, e))?;
        }
        Ok(())
    }
    /// Select the latest display grid for mesh-only commands, or the grid
    /// associated with the current fields for a results plot.
    ///
    /// # Errors
    /// Missing, incompatible or unreadable mesh or field binding.
    pub fn display_mesh(&self, mesh_only: bool) -> Result<Vec<u8>, SimError> {
        let missing = || SimError::new(ErrorCode::BadApiCall, "no analysis mesh for this result");
        if !mesh_only
            && !self.fields.is_empty()
            && let Some(key) = self.optional_grid_blob(&self.field_key())?
        {
            let id = u32::from_le_bytes(key.as_slice().try_into().map_err(|_| missing())?);
            let bound = self.read_mesh_fragment_blob(id)?;
            if bound.starts_with(&[0; 4]) {
                return Err(missing());
            }
            return Ok(bound);
        }
        if let Some(bytes) = self.optional_grid_blob(&self.preview_key(true))? {
            if bytes.is_empty() || !mesh_only {
                return Err(missing());
            }
            return Ok(bytes);
        }
        if mesh_only && let Some(data) = self.optional_grid_blob(&self.preview_key(false))? {
            return Ok(data);
        }
        let fragment = self.mesh_fragments.last().ok_or_else(missing)?;
        let data = self.read_mesh_fragment_blob(fragment.id)?;
        if !mesh_only && data.starts_with(&[0; 4]) {
            return Err(missing());
        }
        Ok(data)
    }

    /// Every mesh fragment, in creation order (§7.1).
    #[must_use]
    pub fn mesh_fragments(&self) -> &[MeshFragment] {
        &self.mesh_fragments
    }

    /// `makeValuesFragment`: creates a values fragment with the next id
    /// (§7.1). The fragment's blob is written and read separately (§7.2).
    pub fn make_values_fragment(&mut self) -> ValuesFragment {
        let id = self.next_values_fragment_id;
        self.next_values_fragment_id += 1;
        let fragment = ValuesFragment { id };
        self.values_fragments.push(fragment.clone());
        fragment
    }

    /// `firstValuesFragment`: the first values fragment created, if any.
    #[must_use]
    pub fn first_values_fragment(&self) -> Option<&ValuesFragment> {
        self.values_fragments.first()
    }

    /// Every values fragment, in creation order (§7.1).
    #[must_use]
    pub fn values_fragments(&self) -> &[ValuesFragment] {
        &self.values_fragments
    }

    /// `makeScalarField`: creates a scalar field (§7.1).
    pub fn make_scalar_field(&mut self, name: &str, values: Vec<f64>) -> Field {
        let id = self.next_field_id;
        self.next_field_id += 1;
        let field = Field {
            id,
            kind: FieldKind::Scalar,
            name: name.to_string(),
            values: FieldValues::Scalar(values),
        };
        self.fields.push(field.clone());
        field
    }

    /// `makeVectorField`: creates a vector field (§7.1).
    pub fn make_vector_field(&mut self, name: &str, values: Vec<Vector3>) -> Field {
        let id = self.next_field_id;
        self.next_field_id += 1;
        let field = Field {
            id,
            kind: FieldKind::Vector,
            name: name.to_string(),
            values: FieldValues::Vector(values),
        };
        self.fields.push(field.clone());
        field
    }

    /// `makeTensor2Field`: creates a tensor2 field (§7.1), six independent
    /// components per entry in Reissner order xx, yy, zz, xy, yz, zx.
    pub fn make_tensor2_field(&mut self, name: &str, values: Vec<[f64; 6]>) -> Field {
        let id = self.next_field_id;
        self.next_field_id += 1;
        let field = Field {
            id,
            kind: FieldKind::Tensor2,
            name: name.to_string(),
            values: FieldValues::Tensor2(values),
        };
        self.fields.push(field.clone());
        field
    }

    /// `makeDisplacementField`: creates a displacement field (§7.1).
    pub fn make_displacement_field(&mut self, name: &str, values: Vec<Vector3>) -> Field {
        let id = self.next_field_id;
        self.next_field_id += 1;
        let field = Field {
            id,
            kind: FieldKind::Displacement,
            name: name.to_string(),
            values: FieldValues::Displacement(values),
        };
        self.fields.push(field.clone());
        field
    }

    /// `fields`: every field, in creation order (§7.1).
    #[must_use]
    pub fn fields(&self) -> &[Field] {
        &self.fields
    }

    /// `removeField`: removes the field with the given id; true when a field
    /// was removed.
    pub fn remove_field(&mut self, id: u32) -> bool {
        let before = self.fields.len();
        self.fields.retain(|field| field.id != id);
        self.fields.len() != before
    }

    /// `resetFields`: removes every field (§7.1).
    pub fn reset_fields(&mut self) {
        self.fields.clear();
    }

    /// Writes the mesh fragment blob `id` as a `.msh_frag` blob (§7.2).
    ///
    /// # Errors
    /// [`FAIL_UNABLE_TO_WRITE_MESH_FRAGMENT_BLOB_DATA`] (code 5) when the write
    /// fails.
    pub fn write_mesh_fragment_blob(&mut self, id: u32, data: &[u8]) -> Result<(), SimError> {
        let name = format!("{id}{MESH_FRAGMENT_BLOB_EXTENSION}");
        self.blobs
            .write_blob(&name, data)
            .map_err(|e| map_write_failure(BlobKind::MeshFragment, e))
    }

    /// Reads the mesh fragment blob `id` (§7.2).
    ///
    /// # Errors
    /// [`MESH_FRAGMENT_BLOB_FILE_DOESNT_EXIST`] (code 3) when the blob is
    /// missing; [`FAIL_UNABLE_TO_READ_MESH_FRAGMENT_BLOB_DATA`] (code 5) when the
    /// read fails.
    pub fn read_mesh_fragment_blob(&self, id: u32) -> Result<Vec<u8>, SimError> {
        let name = format!("{id}{MESH_FRAGMENT_BLOB_EXTENSION}");
        self.blobs
            .read_blob(&name)
            .map_err(|e| map_read_failure(BlobKind::MeshFragment, e))
    }

    /// Writes the values fragment blob `id` as a `.res_frag` blob (§7.2).
    ///
    /// # Errors
    /// [`FAIL_UNABLE_TO_WRITE_VALUES_FRAGMENT_BLOB_DATA`] (code 5) when the write
    /// fails.
    pub fn write_values_fragment_blob(&mut self, id: u32, data: &[u8]) -> Result<(), SimError> {
        let name = format!("{id}{VALUES_FRAGMENT_BLOB_EXTENSION}");
        self.blobs
            .write_blob(&name, data)
            .map_err(|e| map_write_failure(BlobKind::ValuesFragment, e))
    }

    /// Reads the values fragment blob `id` (§7.2).
    ///
    /// # Errors
    /// [`VALUES_FRAGMENT_BLOB_FILE_DOESNT_EXIST`] (code 3) when the blob is
    /// missing; [`FAIL_UNABLE_TO_READ_VALUES_FRAGMENT_BLOB_DATA`] (code 5) when the
    /// read fails.
    pub fn read_values_fragment_blob(&self, id: u32) -> Result<Vec<u8>, SimError> {
        let name = format!("{id}{VALUES_FRAGMENT_BLOB_EXTENSION}");
        self.blobs
            .read_blob(&name)
            .map_err(|e| map_read_failure(BlobKind::ValuesFragment, e))
    }

    /// `createBlobsZip` (§7.2): packs every stored blob into one zip. A blob
    /// that cannot be read or added contributes one `"archiving failed"`
    /// status entry and packing continues.
    ///
    /// # Errors
    /// Code 5 when the blob enumeration or the zip creation itself fails.
    pub fn create_blobs_zip(&mut self) -> Result<BlobsZip, SimError> {
        let names = self.blobs.blob_names().map_err(|e| {
            SimError::new(
                ErrorCode::OperationFailed,
                format!("blobs zip enumeration failed: {e}"),
            )
        })?;
        let mut payloads: Vec<(String, Vec<u8>)> = Vec::new();
        let mut failures = Vec::new();
        for name in &names {
            match self.blobs.read_blob(name) {
                Ok(data) => payloads.push((name.clone(), data)),
                Err(_) => failures.push(ARCHIVING_FAILED.to_string()),
            }
        }
        let mut builder = ArchiveBuilder::new();
        for (name, data) in &payloads {
            if builder.add_file(name, data).is_err() {
                failures.push(ARCHIVING_FAILED.to_string());
            }
        }
        let bytes = builder
            .to_vec(WriterOptions::default())
            .map_err(|e| zip_failure("creation", e))?;
        Ok(BlobsZip {
            bytes,
            archiving_failures: failures,
        })
    }

    /// `extractBlobsFromZip` (§7.2): the reverse of [`MeshDb::create_blobs_zip`] —
    /// every non-directory entry is written back as a blob, the fragment kind
    /// taken from the entry's extension.
    ///
    /// # Errors
    /// Code 5 for a malformed archive or a failing blob write (named per the
    /// fragment kind).
    pub fn extract_blobs_from_zip(&mut self, zip: &[u8]) -> Result<(), SimError> {
        let archive = ZipArchive::new(zip).map_err(|e| zip_failure("extraction", e))?;
        for entry in archive.entries() {
            if entry.is_dir() {
                continue;
            }
            let Some(name) = entry.name() else {
                return Err(SimError::new(
                    ErrorCode::OperationFailed,
                    "blobs zip entry has a non-UTF-8 name",
                ));
            };
            let data = archive
                .read(entry)
                .map_err(|e| zip_failure("extraction", e))?;
            let kind = if name.ends_with(VALUES_FRAGMENT_BLOB_EXTENSION) {
                BlobKind::ValuesFragment
            } else {
                BlobKind::MeshFragment
            };
            self.blobs
                .write_blob(name, &data)
                .map_err(|e| map_write_failure(kind, e))?;
        }
        Ok(())
    }

    /// `blobsZipFilename` (§7.2) for this entity: the stored
    /// [`content_revision`](Self::content_revision) and the 16 bytes at
    /// offset `0x08` combined with `asset_guid`.
    #[must_use]
    pub fn blobs_zip_name(&self, asset_guid: &[u8; 16]) -> String {
        blobs_zip_name(
            self.content_revision.as_deref().unwrap_or(""),
            &self.entity_bytes,
            asset_guid,
        )
    }
}

impl Default for MeshDb {
    fn default() -> Self {
        Self::new()
    }
}

/// The §7.3 post-processing settings, written by the five text commands.
///
/// Each setter applies the command's clamping and stores the result; the
/// setters return the stored value. The factory defaults come from the
/// default-result settings (§7.3). The external-blobs default is not
/// specified; the port keeps it off (blobs inside the document
/// stream), the direct reading of "otherwise inside the document stream".
#[derive(Debug, Clone, PartialEq)]
pub struct PostProcessingSettings {
    use_external_blobs: bool,
    default_render_style: u8,
    default_shading_style: u8,
    default_displacement_scale: u8,
    default_number_of_shading_intervals: u8,
}

impl PostProcessingSettings {
    /// The factory defaults (§7.3): external blobs off, render style 2,
    /// shading style 1, displacement scale 3, shading intervals 5.
    #[must_use]
    pub fn new() -> Self {
        Self {
            use_external_blobs: false,
            default_render_style: 2,
            default_shading_style: 1,
            default_displacement_scale: 3,
            default_number_of_shading_intervals: 5,
        }
    }

    /// The external-blobs state: non-zero stores on.
    #[must_use]
    pub const fn use_external_blobs(&self) -> bool {
        self.use_external_blobs
    }

    /// Stores the external-blobs command value: any integer, non-zero =
    /// on (§7.3). Returns the stored state.
    pub fn set_use_external_blobs(&mut self, value: i32) -> bool {
        self.use_external_blobs = value != 0;
        self.use_external_blobs
    }

    /// The default render style: 0 = exact colour bands,
    /// 1 = lightly shaded, 2 = presentation (§7.3).
    #[must_use]
    pub const fn default_render_style(&self) -> u8 {
        self.default_render_style
    }

    /// Stores the `DefaultRenderStyle` value clamped to 0–2 (§7.3).
    /// Returns the stored value.
    pub fn set_default_render_style(&mut self, value: i32) -> u8 {
        self.default_render_style = value.clamp(0, 2) as u8;
        self.default_render_style
    }

    /// The default shading style: the registered handler
    /// documents 0 = smooth, 1 = banded (§7.3; whether the renderer honours
    /// this mapping is UNCERTAIN U-20).
    #[must_use]
    pub const fn default_shading_style(&self) -> u8 {
        self.default_shading_style
    }

    /// Stores the `DefaultShadingStyle` value clamped to 0–1, unchanged (§7.3).
    /// Returns the stored value.
    pub fn set_default_shading_style(&mut self, value: i32) -> u8 {
        self.default_shading_style = value.clamp(0, 1) as u8;
        self.default_shading_style
    }

    /// The default displacement scale: 0 none, 1 actual, 2 = 5 %,
    /// 3 = 10 %, 4 = 25 %, 5 = 50 % (§7.3).
    #[must_use]
    pub const fn default_displacement_scale(&self) -> u8 {
        self.default_displacement_scale
    }

    /// Stores the `DefaultDisplacementScale` value: clamped to 2–5, with 0 and
    /// 1 becoming 2 (§7.3 — values below 2 cannot be stored through this
    /// command). Returns the stored value.
    pub fn set_default_displacement_scale(&mut self, value: i32) -> u8 {
        self.default_displacement_scale = if value < 2 {
            2
        } else {
            value.clamp(0, 5) as u8
        };
        self.default_displacement_scale
    }

    /// The default number of shading intervals: the number of
    /// legend shading intervals (§7.3).
    #[must_use]
    pub const fn default_number_of_shading_intervals(&self) -> u8 {
        self.default_number_of_shading_intervals
    }

    /// Stores the `DefaultNumberOfShadingIntervals` value clamped to 2–9
    /// (§7.3). Returns the stored value.
    pub fn set_default_number_of_shading_intervals(&mut self, value: i32) -> u8 {
        self.default_number_of_shading_intervals = value.clamp(2, 9) as u8;
        self.default_number_of_shading_intervals
    }
}

impl Default for PostProcessingSettings {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::OwnerId;
    use crate::enums::StudyTypes;
    use crate::reference::EntityRegistry;
    use crate::study::Study;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// A scratch directory under `TMPDIR`, removed on drop (external blob
    /// folders and the mesh preview manifest live on disk).
    struct ScratchDir(PathBuf);

    impl ScratchDir {
        fn new(label: &str) -> Self {
            static NEXT: AtomicUsize = AtomicUsize::new(0);
            let dir = std::env::temp_dir().join(format!(
                "cw-sim-results-{label}-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::SeqCst)
            ));
            fs::create_dir_all(&dir).expect("scratch dir");
            Self(dir)
        }

        fn path(&self) -> &Path {
            &self.0
        }
    }

    impl Drop for ScratchDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    // ------------------------------------------------------------- BinaryFile

    /// A written block reads back byte-for-byte and the cursor tracks it.
    #[test]
    fn binary_file_write_read_round_trip() {
        let mut file = BinaryFile::new();
        assert_eq!(file.size(), 0);
        assert!(file.eof());
        file.write(b"abc").expect("write");
        assert_eq!(file.get_cur_pos(), 3);
        assert_eq!(file.size(), 3);
        // The cursor sits at the end of the buffer, so the stream is EOF.
        assert!(file.eof());
        file.seek(0).expect("seek");
        assert!(!file.eof(), "a cursor before the end is not EOF");
        let out = file.read(3).expect("read");
        assert_eq!(out, b"abc");
        assert_eq!(file.get_cur_pos(), 3);
        assert!(file.eof());
    }

    /// Reading past the end fails with `UnexpectedEof`.
    #[test]
    fn binary_file_read_past_end_fails() {
        let mut file = BinaryFile::new();
        file.write(b"ab").expect("write");
        let err = file.read(4).expect_err("read past end must fail");
        assert_eq!(err.kind(), io::ErrorKind::UnexpectedEof);
    }

    /// Seek moves the cursor; seeking past the end is allowed and makes the
    /// stream EOF until a write grows it.
    #[test]
    fn binary_file_seek_and_eof() {
        let mut file = BinaryFile::new();
        file.write(b"01234").expect("write");
        file.seek(2).expect("seek");
        assert_eq!(file.get_cur_pos(), 2);
        assert_eq!(file.read(3).expect("read"), b"234");
        assert!(file.eof());
        file.seek(10).expect("seek past end");
        assert_eq!(file.get_cur_pos(), 10);
        assert!(file.eof());
        let err = file.read(1).expect_err("read past end must fail");
        assert_eq!(err.kind(), io::ErrorKind::UnexpectedEof);
    }

    /// The length-prefixed layouts are u32 little-endian, checked against
    /// hand-built byte sequences (not a write/read round-trip).
    #[test]
    fn binary_file_prefix_encodings_are_u32_le() {
        let mut file = BinaryFile::new();
        // readByteArray: 4-byte LE length then the payload.
        file.write(&[3, 0, 0, 0, b'a', b'b', b'c']).expect("write");
        file.seek(0).expect("seek");
        assert_eq!(file.read_byte_array().expect("read"), b"abc".to_vec());
        // read_s: the same prefix carries a UTF-8 string.
        file.seek(0).expect("seek");
        assert_eq!(file.read_s().expect("read_s"), "abc");
        // A prefix longer than the remaining payload hits the end.
        file.write(&[9, 0, 0, 0, b'x']).expect("write");
        let err = file.read_byte_array().expect_err("short array must fail");
        assert_eq!(err.kind(), io::ErrorKind::UnexpectedEof);
    }

    /// `write_byte_array` emits the LE length prefix before the payload.
    #[test]
    fn binary_file_write_byte_array_prefix() {
        let mut file = BinaryFile::new();
        file.write_byte_array(&[0xde, 0xad, 0xbe, 0xef])
            .expect("write");
        assert_eq!(file.size(), 8);
        file.seek(0).expect("seek");
        assert_eq!(
            file.read(8).expect("read"),
            vec![4, 0, 0, 0, 0xde, 0xad, 0xbe, 0xef]
        );
    }

    /// Sub-streams share the bytes but keep independent cursors.
    #[test]
    fn binary_file_sub_stream_shares_bytes() {
        let mut file = BinaryFile::new();
        file.write(b"hello").expect("write");
        let mut sub = file.make_sub_stream();
        assert_eq!(sub.get_cur_pos(), 0);
        assert_eq!(sub.size(), 5);
        assert_eq!(sub.read(5).expect("read"), b"hello");
        // The parent cursor did not move.
        assert_eq!(file.get_cur_pos(), 5);
        // A write through the sub-stream is visible to the parent.
        sub.seek(0).expect("seek");
        sub.write(b"HE").expect("write");
        file.seek(0).expect("seek");
        assert_eq!(file.read(2).expect("read"), b"HE");
    }

    /// Flush of an in-memory stream succeeds.
    #[test]
    fn binary_file_flush_ok() {
        let mut file = BinaryFile::new();
        file.write(b"x").expect("write");
        file.flush().expect("flush");
    }

    // ------------------------------------------------------- UUID and zip name

    /// A GUID string parses into the standard memory-order bytes: the first
    /// three groups little-endian per group, the last group big-endian.
    #[test]
    fn parse_uuid_memory_layout() {
        let bytes = parse_uuid("aabbccdd-eeff-0011-2233-445566778899").expect("parse");
        assert_eq!(
            bytes,
            [
                0xdd, 0xcc, 0xbb, 0xaa, 0xff, 0xee, 0x11, 0x00, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
                0x88, 0x99
            ]
        );
    }

    /// Formatting emits bytes in increasing memory order, high nibble first,
    /// grouped 8-4-4-4-12 (§7.2).
    #[test]
    fn format_uuid_memory_order_groups() {
        let bytes = [
            0xdd, 0xcc, 0xbb, 0xaa, 0xff, 0xee, 0x11, 0x00, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
            0x88, 0x99,
        ];
        assert_eq!(format_uuid(&bytes), "ddccbbaa-ffee-1100-2233-445566778899");
    }

    /// The zip-name combination is hand-computed: the three 16-byte values
    /// added byte-wise modulo 256, formatted and wrapped in `sim-<uuid>.zip`.
    #[test]
    fn blobs_zip_name_hand_computed() {
        // Revision 01020304-0506-0708-090a-0b0c0d0e0f10 parses to the memory
        // order [04 03 02 01 06 05 08 07 09 0a 0b 0c 0d 0e 0f 10].
        // 0x10 + 0x20 + that, byte-wise, gives the sums below.
        let mesh = [0x10u8; 16];
        let asset = [0x20u8; 16];
        let name = blobs_zip_name("01020304-0506-0708-090a-0b0c0d0e0f10", &mesh, &asset);
        assert_eq!(name, "sim-34333231-3635-3837-393a-3b3c3d3e3f40.zip");
    }

    /// The byte-wise addition wraps modulo 256: 0xff + 0x01 + 0x00 = 0x00.
    #[test]
    fn blobs_zip_name_wraps_mod_256() {
        let mesh = [0xffu8; 16];
        let asset = [0x01u8; 16];
        let name = blobs_zip_name("00000000-0000-0000-0000-000000000000", &mesh, &asset);
        assert_eq!(name, "sim-00000000-0000-0000-0000-000000000000.zip");
    }

    /// An empty revision gives the empty string; so does a malformed one
    /// (UNCERTAIN U-18: the port's direct reading).
    #[test]
    fn blobs_zip_name_empty_and_malformed_revision() {
        let mesh = [0x11u8; 16];
        let asset = [0x22u8; 16];
        assert_eq!(blobs_zip_name("", &mesh, &asset), "");
        assert_eq!(blobs_zip_name("not-a-uuid", &mesh, &asset), "");
        assert_eq!(
            blobs_zip_name("01020304-0506-0708-090a-0b0c0d0e0f1g", &mesh, &asset),
            ""
        );
    }

    /// The `MeshDb` method feeds the entity's stored revision and `0x08`
    /// bytes into the free function.
    #[test]
    fn mesh_db_blobs_zip_name_uses_stored_fields() {
        let mut db = MeshDb::new();
        let asset = [0x77u8; 16];
        // No revision stored yet: the name is empty (§7.2).
        assert_eq!(db.blobs_zip_name(&asset), "");
        db.set_content_revision(Some("01020304-0506-0708-090a-0b0c0d0e0f10".to_string()));
        db.set_entity_bytes([0x10u8; 16]);
        assert_eq!(
            db.blobs_zip_name(&asset),
            blobs_zip_name(
                "01020304-0506-0708-090a-0b0c0d0e0f10",
                &[0x10u8; 16],
                &asset
            )
        );
    }

    // ------------------------------------------------- §7.3 post-processing settings

    /// The factory defaults: external blobs off, render 2, shading 1,
    /// displacement 3, intervals 5.
    #[test]
    fn settings_factory_defaults() {
        let settings = PostProcessingSettings::new();
        assert!(!settings.use_external_blobs());
        assert_eq!(settings.default_render_style(), 2);
        assert_eq!(settings.default_shading_style(), 1);
        assert_eq!(settings.default_displacement_scale(), 3);
        assert_eq!(settings.default_number_of_shading_intervals(), 5);
    }

    /// Render style clamps to 0–2 and shading style to 0–1, stored unchanged
    /// within the range.
    #[test]
    fn settings_clamp_render_and_shading() {
        let mut settings = PostProcessingSettings::new();
        assert_eq!(settings.set_default_render_style(5), 2);
        assert_eq!(settings.set_default_render_style(-1), 0);
        assert_eq!(settings.set_default_render_style(1), 1);
        assert_eq!(settings.set_default_shading_style(7), 1);
        assert_eq!(settings.set_default_shading_style(-3), 0);
        assert_eq!(settings.set_default_shading_style(0), 0);
    }

    /// Displacement scale maps 0 and 1 to 2 and clamps to 2–5; intervals
    /// clamp to 2–9.
    #[test]
    fn settings_clamp_displacement_and_intervals() {
        let mut settings = PostProcessingSettings::new();
        assert_eq!(settings.set_default_displacement_scale(0), 2);
        assert_eq!(settings.set_default_displacement_scale(1), 2);
        assert_eq!(settings.set_default_displacement_scale(-5), 2);
        assert_eq!(settings.set_default_displacement_scale(9), 5);
        assert_eq!(settings.set_default_displacement_scale(4), 4);
        assert_eq!(settings.set_default_number_of_shading_intervals(1), 2);
        assert_eq!(settings.set_default_number_of_shading_intervals(99), 9);
        assert_eq!(settings.set_default_number_of_shading_intervals(5), 5);
    }

    /// The external-blobs command stores any integer, non-zero = on.
    #[test]
    fn settings_use_external_blobs_any_integer() {
        let mut settings = PostProcessingSettings::new();
        assert!(!settings.set_use_external_blobs(0));
        assert!(settings.set_use_external_blobs(1));
        assert!(settings.set_use_external_blobs(-7));
        assert!(settings.set_use_external_blobs(42));
        assert!(!settings.set_use_external_blobs(0));
    }

    // ------------------------------------------------------------ MeshDb model

    /// A fresh mesh DB carries the entity meta data and an empty model.
    #[test]
    fn mesh_db_meta_and_defaults() {
        let db = MeshDb::new();
        assert_eq!(db.meta_type(), "MeshDatabase");
        assert_eq!(db.version(), 1);
        assert_eq!(db.revision_id(), 0);
        assert_eq!(db.content_revision(), None);
        assert_eq!(db.entity_bytes(), &[0u8; 16]);
        assert!(!db.use_external_blobs());
        assert!(db.domains().is_empty());
        assert!(db.fields().is_empty());
        assert!(db.first_values_fragment().is_none());
    }

    /// Domains are created with ids from 1 and found by id.
    #[test]
    fn mesh_db_domains() {
        let mut db = MeshDb::new();
        let first = db.make_domain();
        let second = db.make_domain();
        assert_eq!(first.id, 1);
        assert_eq!(second.id, 2);
        assert_eq!(db.domains().len(), 2);
        assert_eq!(db.domain(1), Some(&Domain { id: 1 }));
        assert_eq!(db.domain(99), None);
    }

    /// Domain points and sample points carry ids and positions.
    #[test]
    fn mesh_db_points() {
        let mut db = MeshDb::new();
        let domain = db.make_domain();
        let point = db.make_domain_point(domain.id, Vector3::new(1.0, 2.0, 3.0));
        assert_eq!(point.id, 1);
        assert_eq!(point.domain_id, 1);
        assert_eq!(point.position, Vector3::new(1.0, 2.0, 3.0));
        let sample = db.make_sample_point(Vector3::new(-4.5, 0.0, 7.25));
        assert_eq!(sample.id, 1);
        assert_eq!(sample.position, Vector3::new(-4.5, 0.0, 7.25));
        assert_eq!(db.domain_points().len(), 1);
        assert_eq!(db.sample_points().len(), 1);
    }

    /// Meshes, mesh fragments and values fragments get ids from 1;
    /// `firstValuesFragment` returns the first one created.
    #[test]
    fn mesh_db_meshes_and_fragments() {
        let mut db = MeshDb::new();
        assert_eq!(db.make_mesh().id, 1);
        assert_eq!(db.make_mesh().id, 2);
        assert_eq!(db.meshes().len(), 2);
        assert_eq!(db.make_mesh_fragment().id, 1);
        assert_eq!(db.mesh_fragments().len(), 1);
        assert_eq!(db.make_values_fragment().id, 1);
        assert_eq!(db.make_values_fragment().id, 2);
        assert_eq!(
            db.first_values_fragment().map(|f| f.id),
            Some(1),
            "firstValuesFragment is the first created"
        );
        assert_eq!(db.values_fragments().len(), 2);
    }

    /// The four field kinds store their values; `removeField` removes by id
    /// and `resetFields` empties the set.
    #[test]
    fn mesh_db_fields() {
        let mut db = MeshDb::new();
        let scalar = db.make_scalar_field("VonMises", vec![1.5, 2.5, -0.25]);
        let vector =
            db.make_vector_field("DisplacementVelocity", vec![Vector3::new(1.0, 0.0, 0.0)]);
        let tensor = db.make_tensor2_field("StressTensor", vec![[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]]);
        let displacement = db.make_displacement_field("U", vec![Vector3::new(0.0, 0.0, -1.0)]);
        assert_eq!(scalar.kind, FieldKind::Scalar);
        assert_eq!(scalar.values, FieldValues::Scalar(vec![1.5, 2.5, -0.25]));
        assert_eq!(vector.kind, FieldKind::Vector);
        assert_eq!(tensor.kind, FieldKind::Tensor2);
        assert_eq!(
            tensor.values,
            FieldValues::Tensor2(vec![[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]])
        );
        assert_eq!(displacement.kind, FieldKind::Displacement);
        assert_eq!(db.fields().len(), 4);
        assert_eq!(db.fields()[3].name, "U");
        assert!(db.remove_field(vector.id));
        assert!(!db.remove_field(999), "removing an absent id reports false");
        assert_eq!(db.fields().len(), 3);
        db.reset_fields();
        assert!(db.fields().is_empty());
    }

    /// The opaque payloads and the entity members round-trip through their
    /// setters.
    #[test]
    fn mesh_db_payload_setters() {
        let mut db = MeshDb::new();
        db.set_results_descriptor(vec![1, 2, 3]);
        db.set_element_dimensions(vec![9, 8]);
        db.set_solver_data_summary(Some(vec![4, 5]));
        db.set_solver_data_mesh_details(None);
        db.set_solver_output(Some(b"solver output".to_vec()));
        db.set_revision_id(42);
        db.set_content_revision(Some("rev-1".to_string()));
        assert_eq!(db.results_descriptor(), &[1, 2, 3]);
        assert_eq!(db.element_dimensions(), &[9, 8]);
        assert_eq!(db.solver_data_summary(), Some(&[4u8, 5][..]));
        assert_eq!(db.solver_data_mesh_details(), None);
        assert_eq!(db.solver_output(), Some(&b"solver output"[..]));
        assert_eq!(db.revision_id(), 42);
        assert_eq!(db.content_revision(), Some("rev-1"));
    }

    // ---------------------------------------------------------- §7.2 blob layer

    /// Blob round-trip inside the document stream (external blobs off).
    #[test]
    fn remeshing_never_reindexes_saved_fields_or_shows_superseded_solution_grids() {
        let mut db = MeshDb::new();
        let first = db.make_mesh_fragment();
        db.write_mesh_fragment_blob(first.id, b"grid-A").unwrap();
        db.make_scalar_field("temperature", vec![50., 40.]);
        db.pin_field_grid().unwrap();
        db.keep_mesh_preview(true, b"only").unwrap();
        assert_eq!(db.display_mesh(true).unwrap(), b"only");
        assert_eq!(db.display_mesh(false).unwrap(), b"grid-A");
        db.pin_field_grid().unwrap();
        let next = db.make_mesh_fragment();
        db.write_mesh_fragment_blob(next.id, b"grid-B").unwrap();
        assert_eq!(db.display_mesh(true).unwrap(), b"grid-B");
        assert_eq!(db.display_mesh(false).unwrap(), b"grid-A");
        db.reset_fields();
        db.make_scalar_field("temperature", vec![20., 10.]);
        assert_eq!(db.display_mesh(false).unwrap(), b"grid-B");
        db.pin_field_grid().unwrap();
        db.write_mesh_fragment_blob(next.id, &[0; 8]).unwrap();
        assert!(db.display_mesh(false).is_err());
    }
    #[test]
    fn internal_blob_round_trip() {
        let mut db = MeshDb::new();
        let mesh_fragment = db.make_mesh_fragment();
        let values_fragment = db.make_values_fragment();
        db.write_mesh_fragment_blob(mesh_fragment.id, b"mesh-payload")
            .expect("write");
        db.write_values_fragment_blob(values_fragment.id, &[0u8, 1, 2, 3])
            .expect("write");
        assert_eq!(
            db.read_mesh_fragment_blob(mesh_fragment.id).expect("read"),
            b"mesh-payload"
        );
        assert_eq!(
            db.read_values_fragment_blob(values_fragment.id)
                .expect("read"),
            vec![0u8, 1, 2, 3]
        );
        // Overwriting the same blob replaces its bytes.
        db.write_mesh_fragment_blob(mesh_fragment.id, b"short")
            .expect("rewrite");
        assert_eq!(
            db.read_mesh_fragment_blob(mesh_fragment.id).expect("read"),
            b"short"
        );
    }

    /// A missing blob in the document stream reports the named does-not-exist
    /// error (code 3).
    #[test]
    fn internal_missing_blob_error() {
        let db = MeshDb::new();
        let err = db.read_mesh_fragment_blob(7).expect_err("missing blob");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(err.message(), MESH_FRAGMENT_BLOB_FILE_DOESNT_EXIST);
        let err = db.read_values_fragment_blob(7).expect_err("missing blob");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(err.message(), VALUES_FRAGMENT_BLOB_FILE_DOESNT_EXIST);
    }

    /// With external blobs on, the mesh fragment blob is a `.msh_frag` file
    /// in the side folder holding exactly the written bytes.
    #[test]
    fn external_blob_files_on_disk() {
        let scratch = ScratchDir::new("external");
        let folder = scratch.path().join(".Blobs");
        let mut db = MeshDb::with_external_blobs(folder.clone());
        assert!(db.use_external_blobs());
        let fragment = db.make_mesh_fragment();
        db.write_mesh_fragment_blob(fragment.id, b"blob-bytes")
            .expect("write");
        let path = folder.join(format!("1{MESH_FRAGMENT_BLOB_EXTENSION}"));
        assert_eq!(fs::read(&path).expect("file bytes"), b"blob-bytes");
        assert_eq!(
            db.read_mesh_fragment_blob(fragment.id).expect("read"),
            b"blob-bytes"
        );
    }

    /// A missing external blob file reports the named does-not-exist error.
    #[test]
    fn external_missing_blob_file_error() {
        let scratch = ScratchDir::new("missing");
        let db = MeshDb::with_external_blobs(scratch.path().join(".Blobs"));
        let err = db.read_mesh_fragment_blob(3).expect_err("missing file");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(err.message(), MESH_FRAGMENT_BLOB_FILE_DOESNT_EXIST);
        let err = db.read_values_fragment_blob(3).expect_err("missing file");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(err.message(), VALUES_FRAGMENT_BLOB_FILE_DOESNT_EXIST);
    }

    /// A blob path occupied by a directory makes the read fail, mapping to
    /// [`FAIL_UNABLE_TO_READ_MESH_FRAGMENT_BLOB_DATA`] (code 5).
    #[test]
    fn external_read_failure_maps() {
        let scratch = ScratchDir::new("read-fail");
        let folder = scratch.path().join(".Blobs");
        fs::create_dir_all(folder.join(format!("5{MESH_FRAGMENT_BLOB_EXTENSION}")))
            .expect("blob dir");
        let db = MeshDb::with_external_blobs(folder);
        let err = db.read_mesh_fragment_blob(5).expect_err("read must fail");
        assert_eq!(err.code(), ErrorCode::OperationFailed);
        assert_eq!(err.message(), FAIL_UNABLE_TO_READ_MESH_FRAGMENT_BLOB_DATA);
    }

    /// A blob path occupied by a directory makes the write fail, mapping to
    /// [`FAIL_UNABLE_TO_WRITE_MESH_FRAGMENT_BLOB_DATA`] (code 5).
    #[test]
    fn external_write_failure_maps() {
        let scratch = ScratchDir::new("write-fail");
        let folder = scratch.path().join(".Blobs");
        fs::create_dir_all(&folder).expect("folder");
        fs::create_dir_all(folder.join(format!("2{MESH_FRAGMENT_BLOB_EXTENSION}")))
            .expect("blob dir");
        let mut db = MeshDb::with_external_blobs(folder);
        let err = db
            .write_mesh_fragment_blob(2, b"data")
            .expect_err("write must fail");
        assert_eq!(err.code(), ErrorCode::OperationFailed);
        assert_eq!(err.message(), FAIL_UNABLE_TO_WRITE_MESH_FRAGMENT_BLOB_DATA);
    }

    // ------------------------------------------------------------ §7.2 blobs zip

    /// The zip packs every blob with its exact bytes; extraction writes them
    /// back into a fresh mesh DB.
    #[test]
    fn blobs_zip_round_trip() {
        let scratch = ScratchDir::new("zip");
        let folder = scratch.path().join(".Blobs");
        let mut db = MeshDb::with_external_blobs(folder.clone());
        db.make_mesh_fragment();
        db.make_mesh_fragment();
        db.make_values_fragment();
        db.write_mesh_fragment_blob(1, b"one").expect("w1");
        db.write_mesh_fragment_blob(2, b"two").expect("w2");
        db.write_values_fragment_blob(1, b"values").expect("w3");
        let zip = db.create_blobs_zip().expect("zip");
        assert!(zip.archiving_failures.is_empty());
        let archive = ZipArchive::new(&zip.bytes).expect("parse");
        assert_eq!(archive.len(), 3);
        assert_eq!(
            archive
                .read(archive.by_name("1.msh_frag").expect("entry"))
                .expect("read")
                .into_owned(),
            b"one".to_vec()
        );
        assert_eq!(
            archive
                .read(archive.by_name("2.msh_frag").expect("entry"))
                .expect("read")
                .into_owned(),
            b"two".to_vec()
        );
        assert_eq!(
            archive
                .read(archive.by_name("1.res_frag").expect("entry"))
                .expect("read")
                .into_owned(),
            b"values".to_vec()
        );
        // Extraction restores the blobs into a fresh DB on the same folder.
        let mut restored = MeshDb::with_external_blobs(folder);
        restored
            .extract_blobs_from_zip(&zip.bytes)
            .expect("extract");
        assert_eq!(restored.read_mesh_fragment_blob(1).expect("r1"), b"one");
        assert_eq!(restored.read_mesh_fragment_blob(2).expect("r2"), b"two");
        assert_eq!(
            restored.read_values_fragment_blob(1).expect("r3"),
            b"values"
        );
    }

    /// A blob that cannot be read adds one `"archiving failed"` status entry
    /// and packing continues with the remaining blobs (§7.2). A blob path
    /// occupied by a directory is enumerated but fails to read.
    #[test]
    fn blobs_zip_archiving_failure_continues() {
        let scratch = ScratchDir::new("zip-fail");
        let folder = scratch.path().join(".Blobs");
        let mut db = MeshDb::with_external_blobs(folder.clone());
        db.make_mesh_fragment();
        db.make_mesh_fragment();
        db.write_mesh_fragment_blob(1, b"kept").expect("w1");
        fs::create_dir_all(folder.join(format!("2{MESH_FRAGMENT_BLOB_EXTENSION}")))
            .expect("blob dir");
        let zip = db.create_blobs_zip().expect("zip");
        assert_eq!(zip.archiving_failures, vec![ARCHIVING_FAILED.to_string()]);
        let archive = ZipArchive::new(&zip.bytes).expect("parse");
        assert_eq!(archive.len(), 1);
        assert!(archive.by_name("1.msh_frag").is_some());
        assert!(archive.by_name("2.msh_frag").is_none());
    }

    /// A malformed archive fails extraction with code 5.
    #[test]
    fn blobs_zip_malformed_errors() {
        let mut db = MeshDb::new();
        let err = db
            .extract_blobs_from_zip(b"not a zip")
            .expect_err("must fail");
        assert_eq!(err.code(), ErrorCode::OperationFailed);
    }

    /// The internal (document stream) store also packs into a zip.
    #[test]
    fn internal_blobs_zip() {
        let mut db = MeshDb::new();
        db.make_values_fragment();
        db.write_values_fragment_blob(1, b"payload").expect("write");
        let zip = db.create_blobs_zip().expect("zip");
        assert!(zip.archiving_failures.is_empty());
        let archive = ZipArchive::new(&zip.bytes).expect("parse");
        assert_eq!(archive.len(), 1);
        assert_eq!(
            archive
                .read(archive.by_name("1.res_frag").expect("entry"))
                .expect("read")
                .into_owned(),
            b"payload".to_vec()
        );
    }

    /// An external mesh DB without a side folder holds no blobs: the zip is
    /// empty rather than an error.
    #[test]
    fn external_blobs_zip_without_folder_is_empty() {
        let scratch = ScratchDir::new("zip-empty");
        let mut db = MeshDb::with_external_blobs(scratch.path().join(".Blobs"));
        let zip = db.create_blobs_zip().expect("zip");
        assert!(zip.archiving_failures.is_empty());
        assert!(ZipArchive::new(&zip.bytes).expect("parse").is_empty());
    }

    // ------------------------------------------------- §7.2 mesh preview manifest

    /// A mesh preview without its `meshManifest.xml` raises
    /// [`MESH_PREVIEW_MANIFEST_MISSING`] (code 3); with it, the check passes.
    #[test]
    fn mesh_preview_manifest_check() {
        let scratch = ScratchDir::new("manifest");
        let err =
            check_mesh_preview_manifest(scratch.path()).expect_err("missing manifest must fail");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(err.message(), MESH_PREVIEW_MANIFEST_MISSING);
        fs::write(
            scratch.path().join(MESH_PREVIEW_MANIFEST_FILE),
            b"<manifest/>",
        )
        .expect("write manifest");
        check_mesh_preview_manifest(scratch.path()).expect("manifest present");
    }

    // ------------------------------------------------------------- Study wiring

    fn lss_study(id: u64) -> Study {
        let registry = EntityRegistry::new();
        Study::new(
            id,
            StudyTypes::LinearStaticStressStudyType,
            None,
            1,
            OwnerId(7),
            0,
            &registry,
        )
        .expect("study creation")
    }

    /// Every study owns one mesh DB (§7.1: one per study result) with the
    /// entity meta data of a fresh document entity.
    #[test]
    fn study_owns_one_mesh_db() {
        let mut study = lss_study(1);
        assert_eq!(study.mesh_db().meta_type(), "MeshDatabase");
        assert_eq!(study.mesh_db().version(), 1);
        assert!(study.mesh_db().domains().is_empty());
        study.mesh_db_mut().make_domain();
        assert_eq!(study.mesh_db().domains().len(), 1);
    }

    /// A cloned study gets a fresh mesh DB: the clone-support path recreates
    /// the per-type containers, and results are not part of the setup clone.
    #[test]
    fn cloned_study_gets_a_fresh_mesh_db() {
        let mut study = lss_study(1);
        study.mesh_db_mut().make_domain();
        study.mesh_db_mut().make_scalar_field("S", vec![1.0]);
        let clone = Study::clone_of(&study, 2, OwnerId(7), None, 1).expect("clone");
        assert!(clone.mesh_db().domains().is_empty());
        assert!(clone.mesh_db().fields().is_empty());
        assert_eq!(clone.mesh_db().version(), 1);
    }
}
