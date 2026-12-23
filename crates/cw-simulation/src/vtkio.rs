//! `SimVtkUtils` file formats (§7.5 of the extensions reference): the raw
//! unstructured-grid and raw polydata writers and readers, and the ASCII
//! VTK XML (VTU) exports behind the two the post-processing UI export
//! commands.
//!
//! The raw writers ([`write_ug`] for `mySaveUG`, [`write_pd`] for
//! `mySavePD`) and the raw readers ([`read_ug`] for `myReadUG`, [`read_pd`]
//! for `myReadPD`) do **not** agree: the writer stores cell locations and
//! point ids as 8-byte integers while the reader expects 4-byte ones, so a
//! written file that contains any cell is misread. Both layouts are
//! implemented separately, exactly as traced, and the mismatch is covered by
//! tests against hand-built fixtures.
//!
//! The VTU exports (`saveMeshDataToXMLFormat` / `saveResultsDataToXMLFormat`)
//! write VTK XML unstructured grids in ASCII data mode. The product's two
//! callers are text commands that check for a simulation asset, current case
//! and computed results before calling in; those command-level checks and
//! the declined-overwrite confirmation live in the UI layer and are not
//! modelled here. The fully traced path rule — append `.vtu` only when the
//! full path contains no period — is [`vtu_path_for`].
//!
//! Judgement calls (reported with the build, UNCERTAIN U-22 leaves the
//! exported arrays and further normalisation open):
//!
//! * The VTU header uses `version="1.0"` and `header_type="UInt64"`, the
//!   64-bit convention of the raw writer's cell block.
//! * `WholeExtent` / `Piece Extent` are the integer bounding box of the
//!   point coordinates (floor / ceil per axis; `0 0` per axis when empty).
//! * The mesh export writes geometry only (points and cells); the results
//!   export additionally writes the point scalars as a `Float32`
//!   `PointData` array.
//! * The raw writer emits component 0 of every point-scalar tuple; an empty
//!   tuple emits `0.0`. The reader stores its values as one-component
//!   tuples. Cell locations have no VTU counterpart and are dropped.
//!
//! The consumer of these formats is the §7.4 display pipeline
//! (the result display layer), which reads the saved grids and result arrays back
//! for display; that pipeline is name-level and recorded in
//! [`crate::results`]. The §7.6 generative result payloads are cloud
//! EXCLUDED data and pass through document round trips unchanged
//! (see [`crate::persist`]).

use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};

use cw_math::Vector3;

/// A raw-format unstructured grid: points, the point-scalar array (one
/// tuple per point; the raw writer emits component 0 of each tuple), the
/// VTK cell types, the cell locations and the cell point ids (§7.5).
#[derive(Debug, Clone, PartialEq)]
pub struct UnstructuredGrid {
    /// The point coordinates.
    pub points: Vec<Vector3>,
    /// The point-scalar array as tuples; the raw writer emits component 0 of
    /// each tuple as a float32 (`0.0` for an empty tuple), and the reader
    /// produces one-component tuples.
    pub point_scalars: Vec<Vec<f32>>,
    /// The VTK cell types, one byte per cell.
    pub cell_types: Vec<u8>,
    /// The cell locations; the raw writer emits them as int64, the reader
    /// reads them as int32.
    pub cell_locations: Vec<i64>,
    /// The cells as point-id lists; the raw writer emits the point-id count
    /// and the ids as int64, the reader reads them as int32.
    pub cells: Vec<Vec<i64>>,
}

impl UnstructuredGrid {
    /// An empty grid.
    #[must_use]
    pub fn new() -> Self {
        Self {
            points: Vec::new(),
            point_scalars: Vec::new(),
            cell_types: Vec::new(),
            cell_locations: Vec::new(),
            cells: Vec::new(),
        }
    }
}

impl Default for UnstructuredGrid {
    fn default() -> Self {
        Self::new()
    }
}

/// A raw-format polydata: points and polygon cells (§7.5). The raw format
/// carries no scalars, cell types or locations for polydata — only the point
/// block and the polygon cell block.
#[derive(Debug, Clone, PartialEq)]
pub struct PolyData {
    /// The point coordinates.
    pub points: Vec<Vector3>,
    /// The polygon cells as point-id lists; the raw writer emits the point-id
    /// count and the ids as int64, the reader reads them as int32.
    pub polygons: Vec<Vec<i64>>,
}

impl PolyData {
    /// An empty polydata.
    #[must_use]
    pub fn new() -> Self {
        Self {
            points: Vec::new(),
            polygons: Vec::new(),
        }
    }
}

impl Default for PolyData {
    fn default() -> Self {
        Self::new()
    }
}

// ------------------------------------------------------------ raw primitives

fn read_i32(r: &mut impl Read) -> io::Result<i32> {
    let mut buf = [0u8; 4];
    r.read_exact(&mut buf)?;
    Ok(i32::from_le_bytes(buf))
}

fn read_f64(r: &mut impl Read) -> io::Result<f64> {
    let mut buf = [0u8; 8];
    r.read_exact(&mut buf)?;
    Ok(f64::from_le_bytes(buf))
}

fn read_f32(r: &mut impl Read) -> io::Result<f32> {
    let mut buf = [0u8; 4];
    r.read_exact(&mut buf)?;
    Ok(f32::from_le_bytes(buf))
}

fn read_u8(r: &mut impl Read) -> io::Result<u8> {
    let mut buf = [0u8; 1];
    r.read_exact(&mut buf)?;
    Ok(buf[0])
}

fn write_i32(w: &mut impl Write, v: i32) -> io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_i64(w: &mut impl Write, v: i64) -> io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_f64(w: &mut impl Write, v: f64) -> io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_f32(w: &mut impl Write, v: f32) -> io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_u8(w: &mut impl Write, v: u8) -> io::Result<()> {
    w.write_all(&[v])
}

// ------------------------------------------------- raw unstructured grid (§7.5)

/// Writes the unstructured grid in the writer layout (`mySaveUG`): little
/// endian, no header or magic — int32 point count, float64 coordinate
/// triples, int32 scalar-tuple count with the float32 component 0 of each
/// tuple, int32 cell-type count with one byte per type, int32 location count
/// with **int64** locations, and int32 cell count with, per cell, an **int64**
/// point count followed by **int64** point ids.
///
/// # Errors
/// Whatever the underlying writer reports.
pub fn write_ug(ug: &UnstructuredGrid, w: &mut impl Write) -> io::Result<()> {
    write_i32(w, ug.points.len() as i32)?;
    for point in &ug.points {
        write_f64(w, point.x)?;
        write_f64(w, point.y)?;
        write_f64(w, point.z)?;
    }
    write_i32(w, ug.point_scalars.len() as i32)?;
    for tuple in &ug.point_scalars {
        write_f32(w, tuple.first().copied().unwrap_or(0.0))?;
    }
    write_i32(w, ug.cell_types.len() as i32)?;
    for cell_type in &ug.cell_types {
        write_u8(w, *cell_type)?;
    }
    write_i32(w, ug.cell_locations.len() as i32)?;
    for location in &ug.cell_locations {
        write_i64(w, *location)?;
    }
    write_i32(w, ug.cells.len() as i32)?;
    for cell in &ug.cells {
        write_i64(w, cell.len() as i64)?;
        for id in cell {
            write_i64(w, *id)?;
        }
    }
    Ok(())
}

/// Reads the unstructured grid in the reader layout (`myReadUG`): the point,
/// scalar and cell-type blocks match the writer, but locations and point ids
/// are **int32** — the mismatch that makes writer output misreadable when it
/// contains any cell.
///
/// # Errors
/// [`io::ErrorKind::UnexpectedEof`] when the stream ends mid-block; whatever
/// the underlying reader reports otherwise.
pub fn read_ug(r: &mut impl Read) -> io::Result<UnstructuredGrid> {
    let n_points = read_i32(r)?;
    let mut points = Vec::new();
    for _ in 0..n_points {
        let x = read_f64(r)?;
        let y = read_f64(r)?;
        let z = read_f64(r)?;
        points.push(Vector3::new(x, y, z));
    }
    let n_scalars = read_i32(r)?;
    let mut point_scalars = Vec::new();
    if n_scalars > 0 {
        for _ in 0..n_scalars {
            point_scalars.push(vec![read_f32(r)?]);
        }
    }
    let n_cell_types = read_i32(r)?;
    let mut cell_types = Vec::new();
    if n_cell_types > 0 {
        for _ in 0..n_cell_types {
            cell_types.push(read_u8(r)?);
        }
    }
    let n_locations = read_i32(r)?;
    let mut cell_locations = Vec::new();
    if n_locations > 0 {
        for _ in 0..n_locations {
            cell_locations.push(read_i32(r)? as i64);
        }
    }
    let n_cells = read_i32(r)?;
    let mut cells = Vec::new();
    for _ in 0..n_cells {
        let npts = read_i32(r)?;
        let mut ids = Vec::new();
        for _ in 0..npts {
            ids.push(read_i32(r)? as i64);
        }
        cells.push(ids);
    }
    Ok(UnstructuredGrid {
        points,
        point_scalars,
        cell_types,
        cell_locations,
        cells,
    })
}

/// Writes the unstructured grid to `path`, creating or truncating it
/// (`mySaveUG` opens the file `"wb"`).
///
/// # Errors
/// Whatever the file open or [`write_ug`] reports.
pub fn write_ug_to_file(path: impl AsRef<Path>, ug: &UnstructuredGrid) -> io::Result<()> {
    let mut file = File::create(path)?;
    write_ug(ug, &mut file)
}

/// Reads the unstructured grid from `path` (`myReadUG` opens the file
/// `"rb"` and returns null when the file cannot be opened; the port reports
/// that as an error).
///
/// # Errors
/// The file-open error when the file cannot be opened, otherwise whatever
/// [`read_ug`] reports.
pub fn read_ug_from_file(path: impl AsRef<Path>) -> io::Result<UnstructuredGrid> {
    let mut file = File::open(path)?;
    read_ug(&mut file)
}

// --------------------------------------------------------- raw polydata (§7.5)

/// Writes the polydata in the writer layout (`mySavePD`): the point block of
/// the unstructured grid writer (int32 count, float64 triples) followed by
/// the polygon cell block (int32 cell count, then per cell an **int64** point
/// count followed by **int64** point ids).
///
/// # Errors
/// Whatever the underlying writer reports.
pub fn write_pd(pd: &PolyData, w: &mut impl Write) -> io::Result<()> {
    write_i32(w, pd.points.len() as i32)?;
    for point in &pd.points {
        write_f64(w, point.x)?;
        write_f64(w, point.y)?;
        write_f64(w, point.z)?;
    }
    write_i32(w, pd.polygons.len() as i32)?;
    for polygon in &pd.polygons {
        write_i64(w, polygon.len() as i64)?;
        for id in polygon {
            write_i64(w, *id)?;
        }
    }
    Ok(())
}

/// Reads the polydata in the reader layout (`myReadPD`): the point block
/// matches the writer, but the cell block uses **int32** point counts and
/// **int32** point ids — the same mismatch as the unstructured grid.
///
/// # Errors
/// [`io::ErrorKind::UnexpectedEof`] when the stream ends mid-block; whatever
/// the underlying reader reports otherwise.
pub fn read_pd(r: &mut impl Read) -> io::Result<PolyData> {
    let n_points = read_i32(r)?;
    let mut points = Vec::new();
    for _ in 0..n_points {
        let x = read_f64(r)?;
        let y = read_f64(r)?;
        let z = read_f64(r)?;
        points.push(Vector3::new(x, y, z));
    }
    let n_cells = read_i32(r)?;
    let mut polygons = Vec::new();
    for _ in 0..n_cells {
        let npts = read_i32(r)?;
        let mut ids = Vec::new();
        for _ in 0..npts {
            ids.push(read_i32(r)? as i64);
        }
        polygons.push(ids);
    }
    Ok(PolyData { points, polygons })
}

/// Writes the polydata to `path`, creating or truncating it (`mySavePD`).
///
/// # Errors
/// Whatever the file open or [`write_pd`] reports.
pub fn write_pd_to_file(path: impl AsRef<Path>, pd: &PolyData) -> io::Result<()> {
    let mut file = File::create(path)?;
    write_pd(pd, &mut file)
}

/// Reads the polydata from `path` (`myReadPD`; the file-open failure of the
/// product's null return is an error here).
///
/// # Errors
/// The file-open error when the file cannot be opened, otherwise whatever
/// [`read_pd`] reports.
pub fn read_pd_from_file(path: impl AsRef<Path>) -> io::Result<PolyData> {
    let mut file = File::open(path)?;
    read_pd(&mut file)
}

// ------------------------------------------------------------- VTU export (§7.5)

/// The export path rule (§7.5): both export handlers search the full path
/// for a period and append `.vtu` only when none occurs — a period in a
/// directory name or a different extension suppresses the suffix.
#[must_use]
pub fn vtu_path_for(path: &Path) -> PathBuf {
    if path.to_string_lossy().contains('.') {
        path.to_path_buf()
    } else {
        path.with_extension("vtu")
    }
}

/// The integer bounding box of the points, floor / ceil per axis; `0 0` per
/// axis when there are no points (a judgement call under UNCERTAIN U-22).
fn grid_extent(points: &[Vector3]) -> String {
    if points.is_empty() {
        return "0 0 0 0 0 0".to_string();
    }
    let mut mins = [f64::INFINITY; 3];
    let mut maxs = [f64::NEG_INFINITY; 3];
    for point in points {
        let components = [point.x, point.y, point.z];
        for (axis, value) in components.into_iter().enumerate() {
            mins[axis] = mins[axis].min(value);
            maxs[axis] = maxs[axis].max(value);
        }
    }
    format!(
        "{} {} {} {} {} {}",
        mins[0].floor() as i64,
        maxs[0].ceil() as i64,
        mins[1].floor() as i64,
        maxs[1].ceil() as i64,
        mins[2].floor() as i64,
        maxs[2].ceil() as i64
    )
}

/// Writes the VTK XML unstructured grid in ASCII data mode
/// (`vtkXMLUnstructuredGridWriter`'s output shape). `include_scalars` selects
/// between the mesh export (geometry only) and the results export (point
/// scalars as a `Float32` `PointData` array).
///
/// # Errors
/// Whatever the underlying writer reports.
pub fn write_vtu(
    ug: &UnstructuredGrid,
    include_scalars: bool,
    w: &mut impl Write,
) -> io::Result<()> {
    let extent = grid_extent(&ug.points);
    writeln!(w, "<?xml version=\"1.0\"?>")?;
    writeln!(
        w,
        "<VTKFile type=\"UnstructuredGrid\" version=\"1.0\" byte_order=\"LittleEndian\" header_type=\"UInt64\">"
    )?;
    writeln!(w, "  <UnstructuredGrid WholeExtent=\"{extent}\">")?;
    writeln!(w, "    <Piece Extent=\"{extent}\">")?;
    if include_scalars && !ug.point_scalars.is_empty() {
        let components = ug.point_scalars[0].len().max(1);
        let values: Vec<String> = ug
            .point_scalars
            .iter()
            .flat_map(|tuple| tuple.iter())
            .map(|value| value.to_string())
            .collect();
        writeln!(w, "      <PointData Scalars=\"point_scalars\">")?;
        writeln!(
            w,
            "        <DataArray type=\"Float32\" Name=\"point_scalars\" NumberOfComponents=\"{components}\" format=\"ascii\">{}</DataArray>",
            values.join(" ")
        )?;
        writeln!(w, "      </PointData>")?;
    }
    let coordinates: Vec<String> = ug
        .points
        .iter()
        .flat_map(|point| {
            [
                point.x.to_string(),
                point.y.to_string(),
                point.z.to_string(),
            ]
        })
        .collect();
    writeln!(
        w,
        "      <Coordinates format=\"ascii\">{}</Coordinates>",
        coordinates.join(" ")
    )?;
    let mut connectivity: Vec<String> = Vec::new();
    let mut offsets: Vec<String> = Vec::new();
    let mut running: i64 = 0;
    for cell in &ug.cells {
        running += cell.len() as i64;
        offsets.push(running.to_string());
        connectivity.extend(cell.iter().map(|id| id.to_string()));
    }
    let types: Vec<String> = ug.cell_types.iter().map(|t| t.to_string()).collect();
    writeln!(w, "      <Cells>")?;
    writeln!(
        w,
        "        <DataArray type=\"UInt64\" Name=\"connectivity\" format=\"ascii\">{}</DataArray>",
        connectivity.join(" ")
    )?;
    writeln!(
        w,
        "        <DataArray type=\"UInt64\" Name=\"offsets\" format=\"ascii\">{}</DataArray>",
        offsets.join(" ")
    )?;
    writeln!(
        w,
        "        <DataArray type=\"UInt64\" Name=\"types\" format=\"ascii\">{}</DataArray>",
        types.join(" ")
    )?;
    writeln!(w, "      </Cells>")?;
    writeln!(w, "    </Piece>")?;
    writeln!(w, "  </UnstructuredGrid>")?;
    writeln!(w, "</VTKFile>")?;
    Ok(())
}

fn save_vtu(ug: &UnstructuredGrid, include_scalars: bool, path: &Path) -> io::Result<()> {
    let target = vtu_path_for(path);
    if let Some(parent) = target.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }
    let mut file = File::create(&target)?;
    write_vtu(ug, include_scalars, &mut file)
}

/// `saveMeshDataToXMLFormat`: writes the mesh data (points and cells, no
/// result arrays) as an ASCII VTK XML unstructured grid, applying the
/// `.vtu` suffix rule and creating missing parent directories. The product's
/// caller additionally checks for a simulation asset, current case and
/// computed mesh results, and confirms an overwrite; those UI-level checks
/// are not modelled.
///
/// # Errors
/// The directory-creation or file-write error, otherwise whatever
/// [`write_vtu`] reports.
pub fn save_mesh_data_to_xml_format(
    ug: &UnstructuredGrid,
    path: impl AsRef<Path>,
) -> io::Result<()> {
    save_vtu(ug, false, path.as_ref())
}

/// `saveResultsDataToXMLFormat`: writes the results data (points, cells and
/// the point scalars as a `Float32` `PointData` array) as an ASCII VTK XML
/// unstructured grid, applying the `.vtu` suffix rule and creating missing
/// parent directories.
///
/// # Errors
/// The directory-creation or file-write error, otherwise whatever
/// [`write_vtu`] reports.
pub fn save_results_data_to_xml_format(
    ug: &UnstructuredGrid,
    path: impl AsRef<Path>,
) -> io::Result<()> {
    save_vtu(ug, true, path.as_ref())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn f64_bytes(values: &[f64]) -> Vec<u8> {
        let mut out = Vec::new();
        for value in values {
            out.extend_from_slice(&value.to_le_bytes());
        }
        out
    }

    fn i32_le(value: i32) -> Vec<u8> {
        value.to_le_bytes().to_vec()
    }

    fn i64_le(value: i64) -> Vec<u8> {
        value.to_le_bytes().to_vec()
    }

    fn f32_le(value: f32) -> Vec<u8> {
        value.to_le_bytes().to_vec()
    }

    /// A scratch directory under `TMPDIR`, removed on drop.
    struct ScratchDir(PathBuf);

    impl ScratchDir {
        fn new(label: &str) -> Self {
            static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
            let dir = std::env::temp_dir().join(format!(
                "cw-sim-vtkio-{label}-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, std::sync::atomic::Ordering::SeqCst)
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

    // ------------------------------------------------- raw UG writer layout

    /// The writer output matches the traced layout byte-for-byte: int32
    /// counts, float64 coordinate triples, one byte per cell type, int64
    /// locations and int64 per-cell point counts and ids.
    #[test]
    fn write_ug_writer_layout_bytes() {
        let ug = UnstructuredGrid {
            points: vec![
                Vector3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 2.0, 3.0),
                Vector3::new(4.0, 5.0, 6.0),
            ],
            point_scalars: Vec::new(),
            cell_types: vec![5],
            cell_locations: vec![0],
            cells: vec![vec![0, 1, 2]],
        };
        let mut out = Vec::new();
        write_ug(&ug, &mut out).expect("write");
        let mut expected = i32_le(3);
        expected.extend(f64_bytes(&[0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]));
        expected.extend(i32_le(0)); // no scalars
        expected.extend(i32_le(1)); // one cell type
        expected.push(5);
        expected.extend(i32_le(1)); // one location
        expected.extend(i64_le(0)); // int64 location
        expected.extend(i32_le(1)); // one cell
        expected.extend(i64_le(3)); // int64 point count
        expected.extend(i64_le(0));
        expected.extend(i64_le(1));
        expected.extend(i64_le(2));
        assert_eq!(out, expected);
    }

    /// The scalar block emits component 0 of each tuple as float32, and an
    /// empty tuple emits `0.0`.
    #[test]
    fn write_ug_scalar_component_zero() {
        let ug = UnstructuredGrid {
            points: Vec::new(),
            point_scalars: vec![vec![1.5, 99.0], vec![-2.5], Vec::new()],
            cell_types: Vec::new(),
            cell_locations: Vec::new(),
            cells: Vec::new(),
        };
        let mut out = Vec::new();
        write_ug(&ug, &mut out).expect("write");
        let mut expected = i32_le(0); // no points
        expected.extend(i32_le(3)); // three scalar tuples
        expected.extend(f32_le(1.5));
        expected.extend(f32_le(-2.5));
        expected.extend(f32_le(0.0)); // empty tuple
        expected.extend(i32_le(0)); // no cell types
        expected.extend(i32_le(0)); // no locations
        expected.extend(i32_le(0)); // no cells
        assert_eq!(out, expected);
    }

    // ------------------------------------------------ raw UG reader layout

    /// A hand-built file in the reader layout parses completely: int32
    /// locations and point ids, one-component scalar tuples.
    #[test]
    fn read_ug_reader_layout_hand_built() {
        let mut bytes = i32_le(2);
        bytes.extend(f64_bytes(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0]));
        bytes.extend(i32_le(1)); // one scalar tuple
        bytes.extend(f32_le(1.5));
        bytes.extend(i32_le(1)); // one cell type
        bytes.push(3);
        bytes.extend(i32_le(1)); // one location
        bytes.extend(i32_le(7)); // int32 location
        bytes.extend(i32_le(1)); // one cell
        bytes.extend(i32_le(2)); // int32 point count
        bytes.extend(i32_le(0));
        bytes.extend(i32_le(1));
        let ug = read_ug(&mut bytes.as_slice()).expect("read");
        assert_eq!(
            ug.points,
            vec![Vector3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)]
        );
        assert_eq!(ug.point_scalars, vec![vec![1.5f32]]);
        assert_eq!(ug.cell_types, vec![3]);
        assert_eq!(ug.cell_locations, vec![7]);
        assert_eq!(ug.cells, vec![vec![0, 1]]);
    }

    /// Writer output containing a cell is misread by the reader layout: the
    /// int64 cell block desynchronises the int32 reads and the cell vanishes
    /// (§7.5: "a file written by mySaveUG that contains any cell is therefore
    /// misread by myReadUG"). The point block is unaffected.
    #[test]
    fn ug_writer_output_is_misread() {
        let ug = UnstructuredGrid {
            points: vec![
                Vector3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 2.0, 3.0),
                Vector3::new(4.0, 5.0, 6.0),
            ],
            point_scalars: Vec::new(),
            cell_types: vec![5],
            cell_locations: vec![0],
            cells: vec![vec![0, 1, 2]],
        };
        let mut written = Vec::new();
        write_ug(&ug, &mut written).expect("write");
        let misread = read_ug(&mut written.as_slice()).expect("read");
        assert_eq!(misread.points, ug.points, "the point block matches");
        assert!(
            misread.cells.is_empty(),
            "the int64 cell block reads as zero cells, got {:?}",
            misread.cells
        );
        assert_eq!(misread.cell_types, vec![5]);
    }

    /// A truncated stream fails with `UnexpectedEof`.
    #[test]
    fn read_ug_truncated_fails() {
        let mut bytes = i32_le(2);
        bytes.extend(f64_bytes(&[0.0, 0.0, 0.0])); // only one point of two
        let err = read_ug(&mut bytes.as_slice()).expect_err("truncated");
        assert_eq!(err.kind(), io::ErrorKind::UnexpectedEof);
    }

    /// A file that cannot be opened is an error (the product's null return).
    #[test]
    fn read_ug_from_file_missing_is_err() {
        let scratch = ScratchDir::new("missing-ug");
        let err = read_ug_from_file(scratch.path().join("no-such.ug")).expect_err("open must fail");
        assert_eq!(err.kind(), io::ErrorKind::NotFound);
    }

    /// The file wrappers round-trip the reader layout: writing the hand-built
    /// bytes and reading them back through the file API gives the same grid.
    #[test]
    fn ug_file_round_trip_reader_layout() {
        let scratch = ScratchDir::new("round-trip");
        let path = scratch.path().join("grid.ug");
        let mut bytes = i32_le(1);
        bytes.extend(f64_bytes(&[1.0, 2.0, 3.0]));
        bytes.extend(i32_le(0));
        bytes.extend(i32_le(0));
        bytes.extend(i32_le(0));
        bytes.extend(i32_le(0));
        write_ug_to_file(&path, &read_ug(&mut bytes.as_slice()).expect("read")).expect("save");
        let loaded = read_ug_from_file(&path).expect("load");
        assert_eq!(loaded.points, vec![Vector3::new(1.0, 2.0, 3.0)]);
        assert!(loaded.cells.is_empty());
    }

    // ------------------------------------------------- raw PD writer layout

    /// The polydata writer emits the point block then the polygon cell block
    /// with int64 counts and ids.
    #[test]
    fn write_pd_writer_layout_bytes() {
        let pd = PolyData {
            points: vec![Vector3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 1.0, 0.0)],
            polygons: vec![vec![0, 1]],
        };
        let mut out = Vec::new();
        write_pd(&pd, &mut out).expect("write");
        let mut expected = i32_le(2);
        expected.extend(f64_bytes(&[0.0, 0.0, 0.0, 1.0, 1.0, 0.0]));
        expected.extend(i32_le(1)); // one polygon
        expected.extend(i64_le(2)); // int64 point count
        expected.extend(i64_le(0));
        expected.extend(i64_le(1));
        assert_eq!(out, expected);
    }

    /// A hand-built polydata file in the reader layout parses completely.
    #[test]
    fn read_pd_reader_layout_hand_built() {
        let mut bytes = i32_le(2);
        bytes.extend(f64_bytes(&[0.0, 0.0, 0.0, 1.0, 1.0, 0.0]));
        bytes.extend(i32_le(1)); // one polygon
        bytes.extend(i32_le(2)); // int32 point count
        bytes.extend(i32_le(0));
        bytes.extend(i32_le(1));
        let pd = read_pd(&mut bytes.as_slice()).expect("read");
        assert_eq!(pd.points.len(), 2);
        assert_eq!(pd.polygons, vec![vec![0, 1]]);
    }

    /// Writer polydata output is misread by the reader layout: the int64
    /// point count and ids desynchronise into a wrong polygon.
    #[test]
    fn pd_writer_output_is_misread() {
        let pd = PolyData {
            points: vec![Vector3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 1.0, 0.0)],
            polygons: vec![vec![0, 1]],
        };
        let mut written = Vec::new();
        write_pd(&pd, &mut written).expect("write");
        let misread = read_pd(&mut written.as_slice()).expect("read");
        assert_eq!(misread.points.len(), 2);
        assert_eq!(
            misread.polygons,
            vec![vec![0, 0]],
            "the int64 ids desynchronise into [0, 0]"
        );
    }

    /// A polydata file that cannot be opened is an error (the product's null
    /// return), and a truncated stream fails.
    #[test]
    fn pd_file_errors() {
        let scratch = ScratchDir::new("pd-errors");
        let err = read_pd_from_file(scratch.path().join("no-such.pd")).expect_err("open must fail");
        assert_eq!(err.kind(), io::ErrorKind::NotFound);
        let mut bytes = i32_le(1);
        bytes.extend(f64_bytes(&[0.0, 0.0])); // truncated triple
        let err = read_pd(&mut bytes.as_slice()).expect_err("truncated");
        assert_eq!(err.kind(), io::ErrorKind::UnexpectedEof);
    }

    // ------------------------------------------------------ VTU suffix rule

    /// `.vtu` is appended only when the full path contains no period; a
    /// period in a directory name or a different extension suppresses it.
    #[test]
    fn vtu_path_suffix_rule() {
        assert_eq!(vtu_path_for(Path::new("model")), Path::new("model.vtu"));
        assert_eq!(
            vtu_path_for(Path::new("/x/y/results")),
            Path::new("/x/y/results.vtu")
        );
        assert_eq!(vtu_path_for(Path::new("model.vtu")), Path::new("model.vtu"));
        assert_eq!(
            vtu_path_for(Path::new("model.vtk")),
            Path::new("model.vtk"),
            "a different extension suppresses the suffix"
        );
        assert_eq!(
            vtu_path_for(Path::new("dir.d/model")),
            Path::new("dir.d/model"),
            "a period in a directory name suppresses the suffix"
        );
        assert_eq!(vtu_path_for(Path::new("a/b.c/d")), Path::new("a/b.c/d"));
    }

    // ------------------------------------------------------------ VTU export

    fn sample_grid() -> UnstructuredGrid {
        UnstructuredGrid {
            points: vec![
                Vector3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 2.0, 3.0),
                Vector3::new(4.0, 5.0, 6.0),
                Vector3::new(7.0, 8.0, 9.0),
            ],
            point_scalars: vec![vec![0.5], vec![1.5], vec![-0.25], vec![2.0]],
            cell_types: vec![5, 5],
            cell_locations: vec![0, 1],
            cells: vec![vec![0, 1, 2], vec![1, 2, 3]],
        }
    }

    /// The mesh export writes geometry only: no `PointData` even when the
    /// grid carries scalars, and the `.vtu` suffix is applied.
    #[test]
    fn mesh_export_is_geometry_only() {
        let scratch = ScratchDir::new("mesh-export");
        let path = scratch.path().join("out");
        save_mesh_data_to_xml_format(&sample_grid(), &path).expect("save");
        let written = scratch.path().join("out.vtu");
        let text = fs::read_to_string(&written).expect("read file");
        assert!(text.contains("<Coordinates"));
        assert!(text.contains("<Cells>"));
        assert!(
            !text.contains("PointData"),
            "the mesh export carries no result arrays"
        );
        assert!(!path.exists(), "the suffix rule redirected the file");
    }

    /// The results export writes the point scalars as a Float32 PointData
    /// array alongside the geometry.
    #[test]
    fn results_export_includes_scalars() {
        let scratch = ScratchDir::new("results-export");
        let path = scratch.path().join("res.vtu");
        save_results_data_to_xml_format(&sample_grid(), &path).expect("save");
        let text = fs::read_to_string(&path).expect("read file");
        assert!(text.contains("<PointData Scalars=\"point_scalars\">"));
        assert!(text.contains("type=\"Float32\" Name=\"point_scalars\""));
        assert!(text.contains("0.5 1.5 -0.25 2"));
        assert!(text.contains("<Coordinates"));
        assert!(text.contains("<Cells>"));
    }

    /// The VTU shape: ASCII data mode, LittleEndian unstructured grid with
    /// UInt64 connectivity, offsets and types; offsets are cumulative point
    /// counts.
    #[test]
    fn vtu_ascii_structure() {
        let mut out = Vec::new();
        write_vtu(&sample_grid(), true, &mut out).expect("write");
        let text = String::from_utf8(out).expect("utf8");
        assert!(text.starts_with("<?xml version=\"1.0\"?>\n"));
        assert!(text.contains(
            "<VTKFile type=\"UnstructuredGrid\" version=\"1.0\" byte_order=\"LittleEndian\" header_type=\"UInt64\">"
        ));
        assert!(text.contains("format=\"ascii\""));
        assert!(text.contains("Name=\"connectivity\" format=\"ascii\">0 1 2 1 2 3</DataArray>"));
        assert!(text.contains("Name=\"offsets\" format=\"ascii\">3 6</DataArray>"));
        assert!(text.contains("Name=\"types\" format=\"ascii\">5 5</DataArray>"));
    }

    /// WholeExtent and Piece Extent are the integer bounding box of the
    /// points (floor / ceil per axis).
    #[test]
    fn vtu_extent_is_integer_bounding_box() {
        let ug = UnstructuredGrid {
            points: vec![Vector3::new(0.0, 0.0, 0.0), Vector3::new(1.5, 2.0, -0.5)],
            ..UnstructuredGrid::new()
        };
        let mut out = Vec::new();
        write_vtu(&ug, false, &mut out).expect("write");
        let text = String::from_utf8(out).expect("utf8");
        assert!(text.contains("WholeExtent=\"0 2 0 2 -1 0\""), "{text}");
    }

    /// An empty grid still exports: zero extent, empty blocks, no failure.
    #[test]
    fn vtu_empty_grid_exports() {
        let mut out = Vec::new();
        write_vtu(&UnstructuredGrid::new(), true, &mut out).expect("write");
        let text = String::from_utf8(out).expect("utf8");
        assert!(text.contains("WholeExtent=\"0 0 0 0 0 0\""));
        assert!(text.contains("<Coordinates format=\"ascii\"></Coordinates>"));
        assert!(text.contains("Name=\"connectivity\" format=\"ascii\"></DataArray>"));
        assert!(!text.contains("PointData"), "no scalars to export");
    }

    /// Missing parent directories are created before the file is written.
    #[test]
    fn vtu_creates_parent_directories() {
        let scratch = ScratchDir::new("dirs");
        let path = scratch.path().join("sub/deep/out");
        save_results_data_to_xml_format(&sample_grid(), &path).expect("save");
        assert!(scratch.path().join("sub/deep/out.vtu").exists());
    }
}
