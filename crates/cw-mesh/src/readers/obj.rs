//! The OBJ reader (§7.1 step 6).
//!
//! The file is read in two stages, as the product does.
//!
//! **Parsing.** The file is split into lines at `\n`. Each line is normalised: one
//! trailing `\r` is removed, tabs become spaces, one left-to-right pass replaces each
//! pair of spaces by one space (the scan resumes one character after each replacement,
//! so three spaces become two), and leading and trailing spaces are removed. Empty
//! lines, a lone space and lines starting with `#` or `$` are skipped. A line ending in
//! `\` is continued: the following lines are read and normalised, and each non-empty one
//! replaces the `\` by a space and is appended, until the line no longer ends in `\`.
//! A line is then recognised only by its exact prefix: `v `, `vn `, `vt `, `f `, `g `
//! (`o `, `mtllib `, `usemtl ` and everything else have no effect on the result).
//!
//! - `v`: up to three numbers read one after the other from the rest of the line with
//!   C `strtod` (leading white space skipped; hexadecimal, `inf` and `nan` accepted;
//!   so `1.5-2.5+3e1` is three numbers). Each coordinate starts at 0; the first number
//!   that cannot be read, or is out of range (including subnormal results), stops the
//!   line and leaves it and the following coordinates at 0. A coordinate within 1e-13
//!   of zero becomes 0. Extra numbers are ignored. The vertex is always added.
//! - `vn`, `vt`: counted (`vt` reads two numbers); their values never reach the body.
//! - `f`: corners are read as white-space separated tokens until the end of the line;
//!   each corner is `v`, `v/vt`, `v//vn` or `v/vt/vn`, each index read with C `strtol`
//!   (so `1.7` reads 1 and `+1` reads 1). A vertex index that cannot be read stays -1.
//!   An index below 1 counts back from the vertices read so far (`0` is one past the
//!   last), any other index is 1-based. A face needs three corners; shorter ones are
//!   dropped. An index too large for a 32-bit integer, or a `/` ending the token,
//!   fails the whole import.
//! - `g`: the names after `g` are joined with single spaces into the group's full name
//!   and its last name is the group's short name (a name-less `g ` gives the short
//!   name `Group: 0` and an empty full name). A `g` whose last name is not empty and
//!   whose full name matches an earlier group makes that group current again; otherwise
//!   a new group starts. Faces belong to the current group (none before the first `g`).
//!
//! **Bodies.** A file without faces fails. Without groups, one body named after the
//! file (extension included) holds every vertex in file order and every face, each
//! face first losing repeated consecutive corners (and a last corner equal to the
//! first); faces left with fewer than three corners are dropped. With groups, the faces
//! outside any group are dropped and each group with faces becomes one body named by its
//! short name; it holds the vertices its faces use, in order of first use. A grouped face
//! keeps its corners as written, except that a triangle repeating a corner is dropped and
//! a quad repeating a corner fails the whole import (larger faces are kept). A negative
//! vertex index in a group fails the whole import; a too-large one drops the group. A
//! group whose full name equals an earlier group's (only possible for name-less groups)
//! gets that earlier group's geometry. Body names repeated within the import get
//! ` (1)`, ` (2)`, … appended.
//!
//! In each body, a face of three corners is a triangle, of four a quad (or, in a body
//! that also has a triangle, two triangles), and of more a fan of triangles around its
//! first corner. A face with an index outside the body's
//! vertices drops the body. An import that produces no body fails. Coordinates are
//! taken in single precision, then scaled into cm and stored in single precision; a
//! vertex with a coordinate that is not finite is stored as three NaNs. A body without
//! faces is dropped.

use crate::MeshError;
use crate::body::MeshBody;
use crate::mesh_data::{PolygonFace, PolygonMesh};

/// A coordinate this close to zero is read as zero.
const ZERO_TOLERANCE: f64 = 1e-13;

/// Reads OBJ bytes, producing one [`MeshBody`] per group (a file without groups
/// produces one body named `file_name`).
///
/// # Errors
/// Code 2 for every import failure.
pub fn read(bytes: &[u8], file_name: &str, cm_per_unit: f64) -> Result<Vec<MeshBody>, MeshError> {
    let file = parse(bytes)?;
    let parts = build_parts(&file, file_name)?;
    let mut bodies = Vec::new();
    let mut names: Vec<String> = Vec::new();
    for part in &parts {
        let Some(mesh) = part_mesh(part, cm_per_unit) else {
            continue;
        };
        let name = unique_name(&part.name, &names);
        names.push(name.clone());
        let mut body = MeshBody::new(name);
        body.set_mesh(mesh);
        bodies.push(body);
    }
    if bodies.is_empty() {
        return Err(MeshError::internal("obj: the file produced no mesh"));
    }
    Ok(bodies)
}

/// One `g` group: its short name (last name), full name (all names) and faces.
#[derive(Debug)]
struct Group {
    short: Vec<u8>,
    full: Vec<u8>,
    faces: Vec<usize>,
}

/// The parsed file.
#[derive(Debug, Default)]
struct ObjFile {
    vertices: Vec<[f64; 3]>,
    normal_count: usize,
    texture_count: usize,
    /// Each face's vertex indices, 0-based (-1 for an unreadable index).
    faces: Vec<Vec<i64>>,
    /// Each face's material (the last `usemtl` name before it).
    materials: Vec<Option<Vec<u8>>>,
    groups: Vec<Group>,
}

/// A fatal parse failure: the whole import fails.
struct Fatal;

fn parse(bytes: &[u8]) -> Result<ObjFile, MeshError> {
    let fatal = |_: Fatal| MeshError::internal("obj: the file cannot be read");
    let mut file = ObjFile::default();
    let mut current: i64 = -1;
    let mut material: Option<Vec<u8>> = None;
    let mut lines = Lines::new(bytes);
    while let Some(raw) = lines.next_line() {
        let mut line = normalise(raw);
        if line.is_empty() || line == b" " || line[0] == b'#' || line[0] == b'$' {
            continue;
        }
        while line.last() == Some(&b'\\') {
            let Some(next) = lines.next_line() else {
                break;
            };
            let next = normalise(next);
            if !next.is_empty() {
                let last = line.len() - 1;
                line[last] = b' ';
                line.extend_from_slice(&next);
            }
        }
        if line.starts_with(b"v ") {
            file.vertices.push(read_coordinates(&line[2..], 3));
        } else if line.starts_with(b"vn ") {
            read_coordinates(&line[3..], 3);
            file.normal_count += 1;
        } else if line.starts_with(b"vt ") {
            read_coordinates(&line[3..], 2);
            file.texture_count += 1;
        } else if line.starts_with(b"f ") {
            if let Some(face) = read_face(&line[2..], &file).map_err(fatal)? {
                let index = file.faces.len();
                file.faces.push(face);
                file.materials.push(material.clone());
                if let Ok(group) = usize::try_from(current) {
                    file.groups[group].faces.push(index);
                }
            }
        } else if line.starts_with(b"g ") {
            current = read_group(&line[2..], &mut file.groups);
        } else if line.starts_with(b"usemtl ") {
            material = Some(line[7..].to_vec());
        }
    }
    Ok(file)
}

/// The lines of the file, split at `\n` (a last line without `\n` included).
struct Lines<'a> {
    rest: Option<&'a [u8]>,
}

impl<'a> Lines<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self {
            rest: (!bytes.is_empty()).then_some(bytes),
        }
    }

    fn next_line(&mut self) -> Option<&'a [u8]> {
        let rest = self.rest?;
        match rest.iter().position(|&b| b == b'\n') {
            Some(end) => {
                let after = &rest[end + 1..];
                self.rest = (!after.is_empty()).then_some(after);
                Some(&rest[..end])
            }
            None => {
                self.rest = None;
                Some(rest)
            }
        }
    }
}

/// The line normalisation: one trailing `\r` removed, tabs to spaces, one pass of
/// two spaces to one (resuming one past each replacement), then leading and trailing
/// spaces removed (a line of spaces only is left as it is).
fn normalise(raw: &[u8]) -> Vec<u8> {
    let mut line = raw.to_vec();
    if line.last() == Some(&b'\r') {
        line.pop();
    }
    for b in &mut line {
        if *b == b'\t' {
            *b = b' ';
        }
    }
    let mut pos = 0;
    while pos + 2 <= line.len() {
        match line[pos..].windows(2).position(|w| w == b"  ") {
            Some(found) => {
                let at = pos + found;
                line.remove(at);
                pos = at + 1;
            }
            None => break,
        }
    }
    let Some(first) = line.iter().position(|&b| b != b' ') else {
        return line;
    };
    let last = line.iter().rposition(|&b| b != b' ').unwrap_or(first);
    line[first..=last].to_vec()
}

/// C `isspace` in the C locale.
fn is_space(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

/// Reads up to `count` numbers one after the other; see the module documentation.
fn read_coordinates(text: &[u8], count: usize) -> [f64; 3] {
    let mut out = [0.0; 3];
    let mut pos = 0;
    for slot in out.iter_mut().take(count) {
        let Some((value, used)) = strtod(&text[pos..]) else {
            break;
        };
        pos += used;
        *slot = if value.abs() <= ZERO_TOLERANCE {
            0.0
        } else {
            value
        };
    }
    out
}

/// C `strtod` as used by `std::stod`: the value and the bytes consumed, or `None`
/// when nothing converts or the result is out of range (overflow, or an underflow
/// to zero or to a subnormal).
fn strtod(text: &[u8]) -> Option<(f64, usize)> {
    let mut i = 0;
    while i < text.len() && is_space(text[i]) {
        i += 1;
    }
    let start = i;
    let negative = match text.get(i) {
        Some(b'-') => {
            i += 1;
            true
        }
        Some(b'+') => {
            i += 1;
            false
        }
        _ => false,
    };
    let sign = |v: f64| if negative { -v } else { v };
    let rest = &text[i..];
    let lower = |n: usize| -> Vec<u8> { rest.iter().take(n).map(u8::to_ascii_lowercase).collect() };
    if lower(8) == b"infinity" {
        return Some((sign(f64::INFINITY), i + 8));
    }
    if lower(3) == b"inf" {
        return Some((sign(f64::INFINITY), i + 3));
    }
    if lower(3) == b"nan" {
        let mut end = i + 3;
        if text.get(end) == Some(&b'(') {
            let mut k = end + 1;
            while k < text.len() && (text[k].is_ascii_alphanumeric() || text[k] == b'_') {
                k += 1;
            }
            if text.get(k) == Some(&b')') {
                end = k + 1;
            }
        }
        return Some((sign(f64::NAN), end));
    }
    if rest.len() >= 2 && rest[0] == b'0' && (rest[1] | 0x20) == b'x' {
        if let Some((value, used)) = hex_float(&rest[2..]) {
            return checked(sign(value), used.1, i + 2 + used.0);
        }
        // "0x" without hexadecimal digits reads the 0 alone.
        return Some((sign(0.0), i + 1));
    }
    let mut k = 0;
    let mut digits = 0;
    let mut nonzero = false;
    while k < rest.len() && rest[k].is_ascii_digit() {
        nonzero |= rest[k] != b'0';
        k += 1;
        digits += 1;
    }
    if k < rest.len() && rest[k] == b'.' {
        k += 1;
        while k < rest.len() && rest[k].is_ascii_digit() {
            nonzero |= rest[k] != b'0';
            k += 1;
            digits += 1;
        }
    }
    if digits == 0 {
        let _ = start;
        return None;
    }
    if k < rest.len() && (rest[k] | 0x20) == b'e' {
        let mut e = k + 1;
        if e < rest.len() && (rest[e] == b'+' || rest[e] == b'-') {
            e += 1;
        }
        if e < rest.len() && rest[e].is_ascii_digit() {
            while e < rest.len() && rest[e].is_ascii_digit() {
                e += 1;
            }
            k = e;
        }
    }
    let literal = std::str::from_utf8(&rest[..k]).ok()?;
    let literal = if literal.starts_with('.') {
        format!("0{literal}")
    } else {
        literal.to_string()
    };
    let value: f64 = literal.parse().ok()?;
    checked(sign(value), nonzero, i + k)
}

/// The range check `strtod` applies: an infinite result, a zero result from a
/// nonzero literal, or a subnormal result is out of range.
fn checked(value: f64, nonzero: bool, used: usize) -> Option<(f64, usize)> {
    if value.is_infinite() || (value == 0.0 && nonzero) || value.is_subnormal() {
        return None;
    }
    Some((value, used))
}

/// A hexadecimal floating literal after `0x`: the value, and (bytes consumed, whether
/// a nonzero digit was read); `None` when no hexadecimal digit follows.
fn hex_float(text: &[u8]) -> Option<(f64, (usize, bool))> {
    let mut mantissa: u64 = 0;
    let mut exponent: i64 = 0;
    let mut sticky = false;
    let mut digits = 0;
    let mut nonzero = false;
    let mut k = 0;
    let mut seen_point = false;
    while k < text.len() {
        let c = text[k];
        if c == b'.' && !seen_point {
            seen_point = true;
            k += 1;
            continue;
        }
        let Some(d) = (c as char).to_digit(16) else {
            break;
        };
        digits += 1;
        nonzero |= d != 0;
        if mantissa >> 60 == 0 {
            mantissa = (mantissa << 4) | u64::from(d);
            if seen_point {
                exponent -= 4;
            }
        } else {
            sticky |= d != 0;
            if !seen_point {
                exponent += 4;
            }
        }
        k += 1;
    }
    if digits == 0 {
        return None;
    }
    if k < text.len() && (text[k] | 0x20) == b'p' {
        let mut e = k + 1;
        let mut negative = false;
        if e < text.len() && (text[e] == b'+' || text[e] == b'-') {
            negative = text[e] == b'-';
            e += 1;
        }
        if e < text.len() && text[e].is_ascii_digit() {
            let mut value: i64 = 0;
            while e < text.len() && text[e].is_ascii_digit() {
                value = (value * 10 + i64::from(text[e] - b'0')).min(1 << 40);
                e += 1;
            }
            exponent += if negative { -value } else { value };
            k = e;
        }
    }
    Some((scale_binary(mantissa, sticky, exponent), (k, nonzero)))
}

/// `mantissa × 2^exponent`, correctly rounded to the nearest double (ties to even),
/// `sticky` marking nonzero bits below the mantissa.
fn scale_binary(mantissa: u64, sticky: bool, exponent: i64) -> f64 {
    if mantissa == 0 {
        return 0.0;
    }
    let width = 64 - i64::from(mantissa.leading_zeros());
    // The value is in [2^(width-1+exponent), 2^(width+exponent)).
    let top = width - 1 + exponent;
    if top > 1023 {
        return f64::INFINITY;
    }
    // Bits kept: 53 for a normal result, fewer for a subnormal one.
    let keep = if top >= -1022 { 53 } else { 53 - (-1022 - top) };
    if keep <= 0 {
        // Below half the smallest subnormal, or exactly at most half: rounds to zero
        // or to the smallest subnormal.
        if keep == 0 {
            let half_exact = mantissa.is_power_of_two() && !sticky;
            return if half_exact { 0.0 } else { f64::from_bits(1) };
        }
        return 0.0;
    }
    let drop = width - keep;
    let (mut kept, round_up) = if drop > 0 {
        let kept = mantissa >> drop;
        let rest = mantissa & ((1u64 << drop) - 1);
        let half = 1u64 << (drop - 1);
        let up = rest > half || (rest == half && (sticky || kept & 1 == 1));
        (kept, up)
    } else {
        (mantissa << (-drop), false)
    };
    if round_up {
        kept += 1;
    }
    let shift = exponent + drop;
    // kept × 2^shift, exact in f64 (kept has at most 54 bits after rounding).
    let mut value = kept as f64;
    let mut s = shift;
    while s > 0 {
        let step = s.min(1000);
        value *= 2f64.powi(step as i32);
        s -= step;
    }
    while s < 0 {
        let step = (-s).min(1000);
        value /= 2f64.powi(step as i32);
        s += step;
    }
    value
}

/// C `strtol` (base 10, 32-bit `long`) as used by `std::stoi` from `pos`: `Ok(None)`
/// when nothing converts, `Err` when the value is out of range.
fn stoi(token: &[u8], pos: &mut usize) -> Result<Option<i64>, Fatal> {
    let text = &token[*pos..];
    let mut i = 0;
    while i < text.len() && is_space(text[i]) {
        i += 1;
    }
    let negative = match text.get(i) {
        Some(b'-') => {
            i += 1;
            true
        }
        Some(b'+') => {
            i += 1;
            false
        }
        _ => false,
    };
    let digits_start = i;
    let mut value: i128 = 0;
    while i < text.len() && text[i].is_ascii_digit() {
        value = (value * 10 + i128::from(text[i] - b'0')).min(1 << 40);
        i += 1;
    }
    if i == digits_start {
        return Ok(None);
    }
    let value = if negative { -value } else { value };
    if value < i128::from(i32::MIN) || value > i128::from(i32::MAX) {
        return Err(Fatal);
    }
    *pos += i;
    Ok(Some(value as i64))
}

/// The tokens of a line as `>>` reads them: `(token, at end)` where `at end` is set
/// when the read reached the end of the text (an empty token when only white space
/// was left).
struct Tokens<'a> {
    text: &'a [u8],
    pos: usize,
}

impl<'a> Tokens<'a> {
    fn next_token(&mut self) -> (Option<&'a [u8]>, bool) {
        while self.pos < self.text.len() && is_space(self.text[self.pos]) {
            self.pos += 1;
        }
        if self.pos >= self.text.len() {
            return (None, true);
        }
        let start = self.pos;
        while self.pos < self.text.len() && !is_space(self.text[self.pos]) {
            self.pos += 1;
        }
        (
            Some(&self.text[start..self.pos]),
            self.pos >= self.text.len(),
        )
    }
}

/// Resolves a 1-based or relative index against `count` items read so far.
fn resolve(index: i64, count: usize) -> i64 {
    if index < 1 {
        count as i64 + index
    } else {
        index - 1
    }
}

/// One `f` line: the corners' vertex indices, `None` when fewer than three corners.
fn read_face(text: &[u8], file: &ObjFile) -> Result<Option<Vec<i64>>, Fatal> {
    let mut tokens = Tokens { text, pos: 0 };
    let mut corners = Vec::new();
    loop {
        let (token, at_end) = tokens.next_token();
        corners.push(read_corner(token.unwrap_or(b""), file)?);
        if at_end {
            break;
        }
    }
    Ok((corners.len() > 2).then_some(corners))
}

/// One corner token: its vertex index (texture and normal indices are read, and
/// their failures count, but they are not kept).
fn read_corner(token: &[u8], file: &ObjFile) -> Result<i64, Fatal> {
    let vertices = file.vertices.len();
    let mut pos = 0;
    let Some(v) = stoi(token, &mut pos)? else {
        return Ok(-1);
    };
    if pos < token.len() && token[pos] == b'/' {
        let next = pos + 1;
        if next >= token.len() {
            // `v/` ends the token: the position check fails the import.
            return Err(Fatal);
        }
        if token[next] == b'/' {
            pos += 2;
            let _ = stoi(token, &mut pos)?;
            return Ok(resolve(v, vertices));
        }
        pos = next;
        if stoi(token, &mut pos)?.is_some() && pos < token.len() && token[pos] == b'/' {
            pos += 1;
            let _ = stoi(token, &mut pos)?;
        }
    }
    let _ = (file.normal_count, file.texture_count);
    Ok(resolve(v, vertices))
}

/// One `g` line: returns the index of the current group afterwards.
fn read_group(text: &[u8], groups: &mut Vec<Group>) -> i64 {
    let mut tokens = Tokens { text, pos: 0 };
    let mut last: Vec<u8> = Vec::new();
    let mut full: Vec<u8> = Vec::new();
    loop {
        let (token, at_end) = tokens.next_token();
        // A read that finds no name leaves the previous name in place.
        if let Some(token) = token {
            last = token.to_vec();
        }
        if !full.is_empty() {
            full.push(b' ');
        }
        full.extend_from_slice(&last);
        if at_end {
            break;
        }
    }
    if !last.is_empty()
        && let Some(found) = groups.iter().position(|g| g.full == full)
    {
        return found as i64;
    }
    let short = if last.is_empty() {
        b"Group: 0".to_vec()
    } else {
        last
    };
    groups.push(Group {
        short,
        full,
        faces: Vec::new(),
    });
    (groups.len() - 1) as i64
}

/// One body before conversion: its name, vertices and faces (vertex indices into
/// `vertices`).
#[derive(Debug, Clone)]
struct Part {
    name: String,
    vertices: Vec<[f64; 3]>,
    faces: Vec<Vec<i64>>,
    materials: Vec<Option<Vec<u8>>>,
}

fn build_parts(file: &ObjFile, file_name: &str) -> Result<Vec<Part>, MeshError> {
    if file.faces.is_empty() {
        return Err(MeshError::internal("obj: the file has no faces"));
    }
    if file.groups.is_empty() {
        let mut faces = Vec::new();
        let mut materials = Vec::new();
        for (face, material) in file.faces.iter().zip(&file.materials) {
            let face = without_repeats(face);
            if face.len() > 2 {
                faces.push(face);
                materials.push(material.clone());
            }
        }
        return Ok(vec![Part {
            name: file_name.to_string(),
            vertices: file.vertices.clone(),
            faces,
            materials,
        }]);
    }
    let mut parts: Vec<(Vec<u8>, Part)> = Vec::new();
    for group in &file.groups {
        if group.faces.is_empty() {
            continue;
        }
        let Some(part) = group_part(file, group)? else {
            continue;
        };
        // A group with an earlier group's full name gets that group's geometry.
        let part = match parts.iter().find(|(full, _)| *full == group.full) {
            Some((_, earlier)) => Part {
                name: part.name,
                ..earlier.clone()
            },
            None => part,
        };
        parts.push((group.full.clone(), part));
    }
    Ok(parts.into_iter().map(|(_, part)| part).collect())
}

/// A group's body: the vertices in order of first use. `Ok(None)` drops the group (a
/// vertex index past the end); a negative index fails the import.
fn group_part(file: &ObjFile, group: &Group) -> Result<Option<Part>, MeshError> {
    let mut map: Vec<Option<i64>> = vec![None; file.vertices.len()];
    let mut vertices = Vec::new();
    let mut faces = Vec::new();
    let mut materials = Vec::new();
    for &f in &group.faces {
        let mut face = Vec::with_capacity(file.faces[f].len());
        for &v in &file.faces[f] {
            if v < 0 {
                return Err(MeshError::internal("obj: negative vertex index"));
            }
            let Some(slot) = map.get_mut(v as usize) else {
                return Ok(None);
            };
            let local = *slot.get_or_insert_with(|| {
                vertices.push(file.vertices[v as usize]);
                (vertices.len() - 1) as i64
            });
            face.push(local);
        }
        let repeated = (1..face.len()).any(|i| face[..i].contains(&face[i]));
        if repeated && face.len() == 3 {
            continue;
        }
        if repeated && face.len() == 4 {
            return Err(MeshError::internal("obj: a grouped quad repeats a corner"));
        }
        faces.push(face);
        materials.push(file.materials[f].clone());
    }
    Ok(Some(Part {
        name: String::from_utf8_lossy(&group.short).into_owned(),
        vertices,
        faces,
        materials,
    }))
}

/// A face without repeated consecutive corners, and without a last corner equal to
/// the first.
fn without_repeats(face: &[i64]) -> Vec<i64> {
    let mut out: Vec<i64> = Vec::with_capacity(face.len());
    for &v in face {
        if out.last() != Some(&v) {
            out.push(v);
        }
    }
    if out.len() > 1 && out.last() == out.first() {
        out.pop();
    }
    out
}

/// The body's mesh, or `None` when a face indexes outside its vertices.
fn part_mesh(part: &Part, cm_per_unit: f64) -> Option<PolygonMesh> {
    let count = part.vertices.len() as i64;
    if part.faces.is_empty() || part.faces.iter().flatten().any(|&v| v < 0 || v >= count) {
        return None;
    }
    // A body with any three-corner face keeps no quads: its quads are fanned into
    // triangles like larger faces (recorded: a triangle and a quad report no quads; a
    // quad and a pentagon keep the quad).
    let has_triangle = part.faces.iter().any(|f| f.len() == 3);
    let mut mesh = PolygonMesh::new();
    let mut source = Vec::with_capacity(part.vertices.len());
    for p in &part.vertices {
        // The file's coordinates reach the body in single precision and are then
        // scaled.
        let single = p.map(|c| c as f32);
        let scaled = single.map(|c| (f64::from(c) * cm_per_unit) as f32);
        if scaled.iter().all(|c| c.is_finite()) {
            mesh.add_node(scaled);
            source.push(single);
        } else {
            mesh.add_node([f32::NAN; 3]);
            source.push([f32::NAN; 3]);
        }
    }
    let mut keys: Vec<&Vec<u8>> = Vec::new();
    let mut materials = Vec::new();
    let mut triangles = 0;
    for (face, material) in part.faces.iter().zip(&part.materials) {
        let i: Vec<i32> = face.iter().map(|&v| v as i32).collect();
        let key = match material {
            Some(name) => match keys.iter().position(|k| *k == name) {
                Some(k) => k as i32,
                None => {
                    keys.push(name);
                    (keys.len() - 1) as i32
                }
            },
            None => -1,
        };
        triangles += i.len() - 2;
        match i.len() {
            3 => {
                mesh.add_face(PolygonFace::Triangle([i[0], i[1], i[2]]));
            }
            4 if !has_triangle => {
                mesh.add_face(PolygonFace::Quad([i[0], i[1], i[2], i[3]]));
            }
            n => {
                for k in 1..n - 1 {
                    mesh.add_face(PolygonFace::Triangle([i[0], i[k], i[k + 1]]));
                    materials.push(key);
                }
                continue;
            }
        }
        materials.push(key);
    }
    mesh.set_import_source(source, cm_per_unit);
    if !keys.is_empty() {
        mesh.set_face_materials(materials);
    }
    // Every triangle of an imported mesh is in face group 0.
    mesh.set_triangle_face_group_temp_ids(vec![0; triangles]);
    Some(mesh)
}

/// `name`, or `name (n)` with the smallest `n` not yet taken.
fn unique_name(name: &str, taken: &[String]) -> String {
    if !taken.iter().any(|t| t == name) {
        return name.to_string();
    }
    let mut n = 1;
    loop {
        let candidate = format!("{name} ({n})");
        if !taken.contains(&candidate) {
            return candidate;
        }
        n += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bodies(obj: &[u8]) -> Vec<MeshBody> {
        read(obj, "t.obj", 1.0).expect("read")
    }

    #[test]
    fn single_triangle_is_named_after_the_file() {
        let b = bodies(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].name(), "t.obj");
        assert_eq!(b[0].mesh().node_count(), 3);
    }

    #[test]
    fn line_normalisation() {
        assert_eq!(normalise(b"  v\t0   0 \r"), b"v 0  0".to_vec());
        assert_eq!(normalise(b"   "), b"  ".to_vec());
    }

    #[test]
    fn chained_coordinates_and_failures() {
        assert_eq!(read_coordinates(b"1.5-2.5+3e1", 3), [1.5, -2.5, 30.0]);
        assert_eq!(read_coordinates(b"1 x 3", 3), [1.0, 0.0, 0.0]);
        assert_eq!(read_coordinates(b"1e400 1 1", 3), [0.0, 0.0, 0.0]);
        assert_eq!(read_coordinates(b"1e-310 1 1", 3), [0.0, 0.0, 0.0]);
        assert_eq!(read_coordinates(b"0x1p1 0x10 1", 3), [2.0, 16.0, 1.0]);
        assert_eq!(read_coordinates(b"1e-13 2e-13 0", 3), [0.0, 2e-13, 0.0]);
    }

    #[test]
    fn groups_take_short_names_and_first_use_order() {
        let b = bodies(b"v 9 9 9\nv 0 0 0\nv 1 0 0\nv 0 1 0\ng a b\nf 4 3 2\n");
        assert_eq!(b[0].name(), "b");
        assert_eq!(b[0].mesh().node_coordinates_as_float()[0], [0.0, 1.0, 0.0]);
    }

    #[test]
    fn negative_index_past_the_start_in_a_group_fails() {
        assert!(read(b"v 0 0 0\nv 1 0 0\nv 0 1 0\ng a\nf -9 1 2\n", "t.obj", 1.0).is_err());
    }

    #[test]
    fn hex_rounding() {
        assert_eq!(scale_binary(1, false, 0), 1.0);
        assert_eq!(scale_binary((1 << 54) + 1, false, 0), (1u64 << 54) as f64);
        assert_eq!(
            scale_binary((1 << 54) + 3, false, 0),
            ((1u64 << 54) + 4) as f64
        );
    }
}
