//! Debugging aids for cell maps: text forms of cells and maps, and picture dumps written as
//! 24-bit bitmaps, plus the process-wide interface object of the cell map library.

use std::cell::Cell as StdCell;
use std::collections::BTreeMap;
use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::io::Write;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::cellmap::{AliveCell, Cell, Cellmap};

const ALPHABET: &[u8; 62] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";

/// The colours a labelled dump picks from, as red, green, blue.
const PALETTE: [[u8; 3]; 50] = [
    [255, 255, 255],
    [255, 0, 0],
    [255, 31, 0],
    [255, 63, 0],
    [255, 95, 0],
    [255, 127, 0],
    [255, 159, 0],
    [255, 191, 0],
    [255, 223, 0],
    [255, 255, 0],
    [223, 255, 0],
    [191, 255, 0],
    [159, 255, 0],
    [127, 255, 0],
    [95, 255, 0],
    [63, 255, 0],
    [31, 255, 0],
    [0, 255, 0],
    [0, 255, 31],
    [0, 255, 63],
    [0, 255, 95],
    [0, 255, 127],
    [0, 255, 159],
    [0, 255, 191],
    [0, 255, 223],
    [0, 255, 255],
    [0, 223, 255],
    [0, 191, 255],
    [0, 159, 255],
    [0, 127, 255],
    [0, 95, 255],
    [0, 63, 255],
    [0, 31, 255],
    [0, 0, 255],
    [31, 0, 255],
    [63, 0, 255],
    [95, 0, 255],
    [127, 0, 255],
    [159, 0, 255],
    [191, 0, 255],
    [223, 0, 255],
    [255, 0, 255],
    [255, 0, 223],
    [255, 0, 191],
    [255, 0, 159],
    [255, 0, 127],
    [255, 0, 95],
    [255, 0, 63],
    [255, 0, 31],
    [0, 0, 0],
];

thread_local! {
    static RAND_STATE: StdCell<u32> = const { StdCell::new(1) };
}

/// The C runtime's pseudo-random generator: 15-bit values from a linear congruence that
/// starts from seed 1 on every thread.
fn crt_rand() -> u32 {
    RAND_STATE.with(|s| {
        let next = s.get().wrapping_mul(214_013).wrapping_add(2_531_011);
        s.set(next);
        (next >> 16) & 0x7fff
    })
}

fn random_char() -> char {
    ALPHABET[crt_rand() as usize % 62] as char
}

/// Settings for the debugging dumps.
#[derive(Debug)]
pub struct DebugSettings;

static DUMP_PATH: Mutex<String> = Mutex::new(String::new());
static DUMP_PATH_SET: AtomicBool = AtomicBool::new(false);
static EMPTY_CELL_COLOUR: Mutex<[u8; 3]> = Mutex::new([255, 255, 255]);

impl DebugSettings {
    /// The folder prefix dumps are written under. It starts as `D:\Cellmaps\`.
    pub fn cellmap_dump_path() -> String {
        if DUMP_PATH_SET.load(Ordering::Acquire) {
            DUMP_PATH.lock().map(|p| p.clone()).unwrap_or_default()
        } else {
            "D:\\Cellmaps\\".to_string()
        }
    }

    /// Changes the folder prefix dumps are written under.
    pub fn set_cellmap_dump_path(path: &str) {
        if let Ok(mut p) = DUMP_PATH.lock() {
            *p = path.to_string();
            DUMP_PATH_SET.store(true, Ordering::Release);
        }
    }

    /// The colour empty cells take in a heat map dump, as red, green, blue (white at start).
    pub fn get_empty_cell_colour() -> [u8; 3] {
        EMPTY_CELL_COLOUR
            .lock()
            .map(|c| *c)
            .unwrap_or([255, 255, 255])
    }

    /// Changes the colour of empty cells in heat map dumps.
    pub fn set_empty_cell_colour(colour: [u8; 3]) {
        if let Ok(mut c) = EMPTY_CELL_COLOUR.lock() {
            *c = colour;
        }
    }

    /// The file a dump named `name` goes to: the dump folder, the name, then (unless
    /// `exact` is set and the name is not empty) `_` and five random characters, then
    /// `.bmp`.
    pub fn get_file_name(name: &str, exact: bool) -> String {
        let mut out = Self::cellmap_dump_path();
        out.push_str(name);
        if !exact || name.is_empty() {
            out.push('_');
            for _ in 0..5 {
                out.push(random_char());
            }
        }
        out.push_str(".bmp");
        out
    }

    /// `len` random letters and digits.
    pub fn random_string(len: usize) -> String {
        (0..len).map(|_| random_char()).collect()
    }
}

/// The 32-bit Mersenne Twister, as seeded from one 32-bit value.
struct Mt19937 {
    state: [u32; 624],
    index: usize,
}

impl Mt19937 {
    fn new(seed: u32) -> Mt19937 {
        let mut state = [0u32; 624];
        state[0] = seed;
        for i in 1..624 {
            state[i] = (state[i - 1] ^ (state[i - 1] >> 30))
                .wrapping_mul(0x6c07_8965)
                .wrapping_add(i as u32);
        }
        Mt19937 { state, index: 624 }
    }

    fn next(&mut self) -> u32 {
        if self.index >= 624 {
            for i in 0..624 {
                let y = (self.state[i] & 0x8000_0000) | (self.state[(i + 1) % 624] & 0x7fff_ffff);
                let mut v = self.state[(i + 397) % 624] ^ (y >> 1);
                if y & 1 != 0 {
                    v ^= 0x9908_b0df;
                }
                self.state[i] = v;
            }
            self.index = 0;
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }

    /// A value spread evenly over `lo..=hi`.
    fn uniform(&mut self, lo: i32, hi: i32) -> i32 {
        let span = (hi as u32 ^ 0x8000_0000).wrapping_sub(lo as u32 ^ 0x8000_0000);
        let base = lo as u32 ^ 0x8000_0000;
        let pick = if span == u32::MAX {
            self.next()
        } else {
            let n = span + 1;
            let mut m = self.next() as u64 * n as u64;
            if (m as u32) < n {
                let floor = n.wrapping_neg() % n;
                while (m as u32) < floor {
                    m = self.next() as u64 * n as u64;
                }
            }
            (m >> 32) as u32
        };
        (pick.wrapping_add(base) ^ 0x8000_0000) as i32
    }
}

fn random_seed() -> u32 {
    let mut h = RandomState::new().build_hasher();
    h.write_u8(0);
    h.finish() as u32
}

/// A 24-bit picture kept top row first, three bytes (blue, green, red) per pixel.
struct Bitmap {
    width: u32,
    height: u32,
    data: Vec<u8>,
}

impl Bitmap {
    fn new(width: u32, height: u32) -> Bitmap {
        Bitmap {
            width,
            height,
            data: vec![0; (width * 3 * height) as usize],
        }
    }

    fn set(&mut self, row: u32, col: u32, rgb: [u8; 3]) {
        let at = (row * self.width * 3 + col * 3) as usize;
        self.data[at] = rgb[2];
        self.data[at + 1] = rgb[1];
        self.data[at + 2] = rgb[0];
    }

    /// Writes the picture as a bitmap file, bottom row first; reports on standard error
    /// when the file cannot be opened.
    fn save(&self, path: &str) {
        let Ok(mut file) = std::fs::File::create(path) else {
            eprintln!("cell map dump: cannot open {path} to write the picture");
            return;
        };
        let row_bytes = self.width * 3;
        let image_size = ((row_bytes + 3) & 0xfffc).wrapping_mul(self.height);
        let mut out = Vec::with_capacity(54 + image_size as usize);
        out.extend_from_slice(b"BM");
        out.extend_from_slice(&(image_size.wrapping_add(54)).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&54u32.to_le_bytes());
        out.extend_from_slice(&40u32.to_le_bytes());
        out.extend_from_slice(&self.width.to_le_bytes());
        out.extend_from_slice(&self.height.to_le_bytes());
        out.extend_from_slice(&1u16.to_le_bytes());
        out.extend_from_slice(&24u16.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
        out.extend_from_slice(&image_size.to_le_bytes());
        for _ in 0..4 {
            out.extend_from_slice(&0u32.to_le_bytes());
        }
        let pad = (self.width & 3) as usize;
        for i in 0..self.height {
            let row = self.height - 1 - i;
            let at = (row * row_bytes) as usize;
            out.extend_from_slice(&self.data[at..at + row_bytes as usize]);
            out.extend(std::iter::repeat_n(0u8, pad));
        }
        let _ = file.write_all(&out);
    }
}

fn paint(map: &Cellmap, colours: &BTreeMap<u64, [u8; 3]>, key: impl Fn(Cell) -> u64) -> Bitmap {
    let (rows, cols) = (map.rows(), map.cols());
    let mut picture = Bitmap::new(cols, rows);
    for y in 0..rows {
        for x in 0..cols {
            let value = key(map.get_cell(rows - y - 1, x));
            let rgb = colours.get(&value).copied().unwrap_or([0, 0, 0]);
            picture.set(y, x, rgb);
        }
    }
    picture
}

/// Writes a picture of the map to `path`: each distinct cell value takes a random colour
/// of the palette, the smallest value white. Map row 0 is at the bottom.
pub fn dump_cellmap_bmp(map: &Cellmap, path: &str) -> bool {
    let mut colours: BTreeMap<u64, [u8; 3]> = BTreeMap::new();
    for cell in map.cells() {
        colours.entry(cell.0).or_insert([0, 0, 0]);
    }
    let mut rng = Mt19937::new(random_seed());
    for colour in colours.values_mut() {
        let pick = rng.uniform(1, 49) % 50;
        *colour = PALETTE[pick as usize];
    }
    if let Some(first) = colours.values_mut().next() {
        *first = [255, 255, 255];
    }
    paint(map, &colours, |c| c.0).save(path);
    true
}

/// Writes a grey-scale picture of `heat` (applied to each cell) to `path`: the hottest cell
/// black, cold cells light, a heat of 0 in the empty-cell colour.
pub fn dump_heatmap_bmp(map: &Cellmap, path: &str, heat: &dyn Fn(Cell) -> u64) -> bool {
    let cells = map.cells();
    let mut hottest = 0u64;
    if let Some(first) = cells.first() {
        hottest = heat(*first);
        for c in &cells[1..] {
            let h = heat(*c);
            if hottest < h {
                hottest = h;
            }
        }
    }
    if hottest == 0 {
        hottest = 1;
    }
    let mut colours: BTreeMap<u64, [u8; 3]> = BTreeMap::new();
    for cell in cells {
        let h = heat(*cell);
        let grey = !((h as f64 * (255.0 / hottest as f64)) as i32 as u8);
        colours.insert(h, [grey, grey, grey]);
    }
    colours.insert(0, DebugSettings::get_empty_cell_colour());
    paint(map, &colours, heat).save(path);
    true
}

/// Writes a labelled picture of the map under the dump folder (see
/// [`DebugSettings::get_file_name`]).
pub fn dump_cellmap(map: &Cellmap, name: &str, exact: bool) -> bool {
    dump_cellmap_bmp(map, &DebugSettings::get_file_name(name, exact))
}

/// Writes a heat picture of the map under the dump folder.
pub fn dump_heatmap(map: &Cellmap, name: &str, heat: &dyn Fn(Cell) -> u64, exact: bool) -> bool {
    dump_heatmap_bmp(map, &DebugSettings::get_file_name(name, exact), heat)
}

/// A number the way a text stream writes it by default: six significant digits, trailing
/// zeros dropped, in exponent form below 1e-4 or from 1e6.
fn general(v: f64) -> String {
    if v.is_nan() {
        return if v.is_sign_negative() {
            "-nan(ind)".into()
        } else {
            "nan".into()
        };
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf".into() } else { "inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0".into()
        } else {
            "0".into()
        };
    }
    let sci = format!("{:.5e}", v);
    let (mantissa, exp) = sci.split_once('e').unwrap_or((&sci, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let trim = |s: String| -> String {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s
        }
    };
    if (-4..6).contains(&exp) {
        trim(format!("{:.*}", (5 - exp) as usize, v))
    } else {
        let m = trim(mantissa.to_string());
        let sign = if exp < 0 { '-' } else { '+' };
        format!("{m}e{sign}{:02}", exp.abs())
    }
}

/// A cell as 64 binary digits, highest bit first.
pub fn cell_to_string(cell: Cell) -> String {
    format!("{:064b}", cell.0)
}

/// A cell's value in upper-case hexadecimal.
pub fn cell_to_hex(cell: Cell) -> String {
    format!("{:X}", cell.0)
}

/// A cell's value as a signed decimal number.
pub fn cell_to_int(cell: Cell) -> String {
    format!("{}", cell.0 as i64)
}

/// A point value as `x <x>\ty <y>\t` and its 64 binary digits.
pub fn alive_cell_to_string(cell: &AliveCell) -> String {
    format!(
        "x {}\ty {}\t{}",
        general(cell.x),
        general(cell.y),
        cell_to_string(cell.cell)
    )
}

/// A point value as `x <x>\ty <y>\t` (whole numbers) and its value in hexadecimal.
pub fn alive_cell_to_hex(cell: &AliveCell) -> String {
    format!(
        "x {}\ty {}\t{:X}",
        cell.x as i32, cell.y as i32, cell.cell.0
    )
}

fn map_text(map: &Cellmap, each: impl Fn(Cell) -> String) -> String {
    let mut out = String::new();
    let (rows, cols) = (map.rows(), map.cols());
    for i in 0..rows {
        for c in 0..cols {
            out.push_str(&each(map.get_cell(rows - i - 1, c)));
            out.push('\t');
        }
        out.push('\n');
    }
    out
}

/// The map as text, top row first, each cell in hexadecimal and followed by a tab.
pub fn cellmap_to_hex(map: &Cellmap) -> String {
    map_text(map, cell_to_hex)
}

/// The map as text, top row first, each cell as a signed number and followed by a tab.
pub fn cellmap_to_int(map: &Cellmap) -> String {
    map_text(map, cell_to_int)
}

static GLOBAL_INTERFACE: AtomicBool = AtomicBool::new(false);

/// The library's process-wide interface object; only one can exist at a time.
#[derive(Debug)]
pub struct GlobalInterface {
    _private: (),
}

/// A second interface object was asked for while one exists.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MultipleGlobalInterface;

impl GlobalInterface {
    /// Makes the interface object.
    pub fn new() -> Result<GlobalInterface, MultipleGlobalInterface> {
        if GLOBAL_INTERFACE.swap(true, Ordering::AcqRel) {
            return Err(MultipleGlobalInterface);
        }
        Ok(GlobalInterface { _private: () })
    }

    /// Whether the interface object exists.
    pub fn get() -> bool {
        GLOBAL_INTERFACE.load(Ordering::Acquire)
    }
}

impl Drop for GlobalInterface {
    fn drop(&mut self) {
        GLOBAL_INTERFACE.store(false, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cellmap::{MapStrategy, Resolution};

    #[test]
    fn text_forms() {
        assert_eq!(cell_to_hex(Cell(0xab)), "AB");
        assert_eq!(cell_to_int(Cell(u64::MAX)), "-1");
        assert_eq!(cell_to_string(Cell(5)).len(), 64);
        assert!(cell_to_string(Cell(5)).ends_with("101"));
        assert_eq!(general(0.5), "0.5");
        assert_eq!(general(1234567.0), "1.23457e+06");
        assert_eq!(general(0.0001), "0.0001");
        assert_eq!(general(0.00001), "1e-05");
        let a = AliveCell::new(1.5, 2.0, 0x1f);
        assert_eq!(alive_cell_to_hex(&a), "x 1\ty 2\t1F");
        let res = Resolution::new(1.0, MapStrategy::Ceil, 0);
        let mut m = Cellmap::with_cells(res, 2, 2, 0, 0, 0);
        *m.get_cell_mut(1, 0) = Cell(10);
        assert_eq!(cellmap_to_hex(&m), "A\t0\t\n0\t0\t\n");
    }

    #[test]
    fn file_names() {
        assert_eq!(
            DebugSettings::get_file_name("loops", true),
            "D:\\Cellmaps\\loops.bmp"
        );
        let random = DebugSettings::get_file_name("loops", false);
        assert_eq!(random.len(), "D:\\Cellmaps\\loops_12345.bmp".len());
    }

    #[test]
    fn the_twister_matches_its_reference_output() {
        // The 10000th output of the generator seeded with 5489 is 4123659995.
        let mut g = Mt19937::new(5489);
        let mut last = 0;
        for _ in 0..10000 {
            last = g.next();
        }
        assert_eq!(last, 4_123_659_995);
    }
}
