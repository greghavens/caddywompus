//! The part geometry store: points, segments, shapes and their spline and arc tables.
//!
//! Every segment `s` owns two points, `2s - 1` (start) and `2s` (end). A shape is a run of
//! segments split into three consecutive ranges by its first three boundary fields; the first
//! boundary of the next shape closes the last range. Arcs refer to a centre in the arc table;
//! spline segments refer to a run of control points in the spline table. Both tables are
//! compacted from their top ends while shapes are rebuilt, so their indices are offset by the
//! table capacity in places.

use super::mem::{Block, near};

/// Point capacity.
pub(crate) const MAX_POINTS: i32 = 60_000;
/// Arc centre capacity.
pub(crate) const MAX_ARCS: i32 = 30_000;
/// Spline control point capacity.
pub(crate) const MAX_SPLINE_POINTS: i32 = 32_701;

// Geometry block layout (byte offsets of the first element; all arrays are one-based).
const PX: isize = 0;
const PY: isize = 240_000;
const PZ: isize = 480_000;
const S_KIND: isize = 720_000;
const S_REF: isize = 780_000;
const S_AUX1: isize = 840_000;
const S_AUX2: isize = 900_000;
const S_CODE: isize = 960_000;
const H_B: [isize; 6] = [
    1_020_000, 1_050_000, 1_080_000, 1_110_000, 1_140_000, 1_170_000,
];
const R_AREA: isize = 1_200_000;
const R_PERIM: isize = 1_260_000;
const R_BOX: isize = 1_320_000;
const R_CX: isize = 1_560_000;
const R_CY: isize = 1_620_000;
const NAME: isize = 1_680_000;
const N_SHAPES: isize = 1_680_016;
const GEO_LEN: usize = 1_680_032;

// Spline table layout.
const SP_X: isize = 0;
const SP_Y: isize = 130_800;
const SP_Z: isize = 261_600;
const SP_KIND: isize = 392_400;
const SP_START: isize = 457_800;
const SP_TOP: isize = 517_798;
const SP_COUNT: isize = 517_800;
const SPL_LEN: usize = 517_808;

// Arc table layout.
const AC_X: isize = 0;
const AC_Y: isize = 120_000;
const AC_Z: isize = 240_000;
const AC_COUNT: isize = 360_800;
const ARC_LEN: usize = 360_808;

/// Tolerance of the coincident-point tests.
pub(crate) const POINT_TOL: f32 = 0.001;

/// Segment kinds.
pub(crate) const KIND_LINE: i16 = 0;
pub(crate) const KIND_SPLINE: i16 = 5;
pub(crate) const KIND_MARK: i16 = 30;

fn o4(base: isize, i: i32) -> isize {
    base + (isize::try_from(i).expect("index") - 1) * 4
}

fn o2(base: isize, i: i32) -> isize {
    base + (isize::try_from(i).expect("index") - 1) * 2
}

/// The part geometry being loaded.
#[derive(Clone)]
pub(crate) struct Geo {
    g: Block,
    sp: Block,
    ac: Block,
}

/// Whether a segment code marks a nested (inner) contour.
pub(crate) fn is_nesting(code: i32) -> bool {
    (code as u32).wrapping_sub(7) < 2 || (code as u32) < 2
}

/// Whether a segment code marks a contour.
pub(crate) fn is_contour(code: i32) -> bool {
    (code as u32).wrapping_sub(100) < 0x97
}

/// Whether a segment code marks a label.
pub(crate) fn is_label(code: i32) -> bool {
    code == 3
}

impl Geo {
    pub(crate) fn new() -> Self {
        Self {
            g: Block::new(GEO_LEN),
            sp: Block::new(SPL_LEN),
            ac: Block::new(ARC_LEN),
        }
    }

    /// The store from raw block bytes (comparison tooling).
    pub(crate) fn from_raw(g: &[u8], sp: &[u8], ac: &[u8]) -> Self {
        Self {
            g: Block::from_raw(g, GEO_LEN),
            sp: Block::from_raw(sp, SPL_LEN),
            ac: Block::from_raw(ac, ARC_LEN),
        }
    }

    /// The raw block bytes (comparison tooling).
    pub(crate) fn to_raw(&self, out: &mut [Vec<u8>]) {
        out[0] = self.g.raw().to_vec();
        out[1] = self.sp.raw().to_vec();
        out[2] = self.ac.raw().to_vec();
    }

    // Points.
    pub(crate) fn px(&self, i: i32) -> f32 {
        self.g.f(o4(PX, i))
    }
    pub(crate) fn py(&self, i: i32) -> f32 {
        self.g.f(o4(PY, i))
    }
    pub(crate) fn pz(&self, i: i32) -> f32 {
        self.g.f(o4(PZ, i))
    }
    pub(crate) fn set_p(&mut self, i: i32, x: f32, y: f32, z: f32) {
        self.g.set_f(o4(PX, i), x);
        self.g.set_f(o4(PY, i), y);
        self.g.set_f(o4(PZ, i), z);
    }
    fn copy_point(&mut self, dst: i32, src: i32) {
        let (x, y, z) = (self.px(src), self.py(src), self.pz(src));
        self.set_p(dst, x, y, z);
    }

    // Segment fields.
    pub(crate) fn kind(&self, s: i32) -> i16 {
        self.g.h(o2(S_KIND, s))
    }
    pub(crate) fn set_kind(&mut self, s: i32, v: i16) {
        self.g.set_h(o2(S_KIND, s), v);
    }
    pub(crate) fn sref(&self, s: i32) -> i16 {
        self.g.h(o2(S_REF, s))
    }
    pub(crate) fn set_sref(&mut self, s: i32, v: i16) {
        self.g.set_h(o2(S_REF, s), v);
    }
    pub(crate) fn aux1(&self, s: i32) -> i16 {
        self.g.h(o2(S_AUX1, s))
    }
    pub(crate) fn set_aux1(&mut self, s: i32, v: i16) {
        self.g.set_h(o2(S_AUX1, s), v);
    }
    pub(crate) fn aux2(&self, s: i32) -> i16 {
        self.g.h(o2(S_AUX2, s))
    }
    pub(crate) fn set_aux2(&mut self, s: i32, v: i16) {
        self.g.set_h(o2(S_AUX2, s), v);
    }
    pub(crate) fn code(&self, s: i32) -> i16 {
        self.g.h(o2(S_CODE, s))
    }
    pub(crate) fn set_code(&mut self, s: i32, v: i16) {
        self.g.set_h(o2(S_CODE, s), v);
    }

    // Shape fields.
    pub(crate) fn hb(&self, k: usize, j: i32) -> i16 {
        self.g.h(o2(H_B[k], j))
    }
    pub(crate) fn set_hb(&mut self, k: usize, j: i32, v: i16) {
        self.g.set_h(o2(H_B[k], j), v);
    }
    pub(crate) fn area(&self, j: i32) -> f32 {
        self.g.f(o4(R_AREA, j))
    }
    pub(crate) fn set_area(&mut self, j: i32, v: f32) {
        self.g.set_f(o4(R_AREA, j), v);
    }
    pub(crate) fn perim(&self, j: i32) -> f32 {
        self.g.f(o4(R_PERIM, j))
    }
    pub(crate) fn set_perim(&mut self, j: i32, v: f32) {
        self.g.set_f(o4(R_PERIM, j), v);
    }
    /// Box field `c` of shape `j`: 0 max X, 1 max Y, 2 min X, 3 min Y.
    pub(crate) fn sbox(&self, j: i32, c: isize) -> f32 {
        self.g
            .f(R_BOX + (isize::try_from(j).expect("index") - 1) * 16 + c * 4)
    }
    pub(crate) fn set_sbox(&mut self, j: i32, c: isize, v: f32) {
        self.g.set_f(
            R_BOX + (isize::try_from(j).expect("index") - 1) * 16 + c * 4,
            v,
        );
    }
    pub(crate) fn cx(&self, j: i32) -> f32 {
        self.g.f(o4(R_CX, j))
    }
    pub(crate) fn set_cx(&mut self, j: i32, v: f32) {
        self.g.set_f(o4(R_CX, j), v);
    }
    pub(crate) fn cy(&self, j: i32) -> f32 {
        self.g.f(o4(R_CY, j))
    }
    pub(crate) fn set_cy(&mut self, j: i32, v: f32) {
        self.g.set_f(o4(R_CY, j), v);
    }
    pub(crate) fn n_shapes(&self) -> i32 {
        self.g.i(N_SHAPES)
    }
    pub(crate) fn set_n_shapes(&mut self, n: i32) {
        self.g.set_i(N_SHAPES, n);
    }
    pub(crate) fn set_name(&mut self, name: &[u8; 16]) {
        for (k, &c) in name.iter().enumerate() {
            self.g.set_b(NAME + isize::try_from(k).expect("index"), c);
        }
    }

    // Spline table.
    pub(crate) fn cp_x(&self, i: i32) -> f32 {
        self.spx(i)
    }
    pub(crate) fn cp_y(&self, i: i32) -> f32 {
        self.spy(i)
    }
    pub(crate) fn cp_z(&self, i: i32) -> f32 {
        self.spz(i)
    }
    pub(crate) fn cp_kind(&self, i: i32) -> i16 {
        self.sp_kind(i)
    }
    pub(crate) fn set_cp_xy(&mut self, i: i32, x: f32, y: f32) {
        self.sp.set_f(o4(SP_X, i), x);
        self.sp.set_f(o4(SP_Y, i), y);
    }
    pub(crate) fn set_cp_z(&mut self, i: i32, z: f32) {
        self.sp.set_f(o4(SP_Z, i), z);
    }
    pub(crate) fn set_cp_kind(&mut self, i: i32, k: i16) {
        self.set_sp_kind(i, k);
    }
    /// Copies control point `src` (position and kind) to `dst`.
    pub(crate) fn move_cp(&mut self, dst: i32, src: i32) {
        let (x, y, z, k) = (
            self.spx(src),
            self.spy(src),
            self.spz(src),
            self.sp_kind(src),
        );
        self.set_sp(dst, x, y, z);
        self.set_sp_kind(dst, k);
    }
    fn spx(&self, i: i32) -> f32 {
        self.sp.f(o4(SP_X, i))
    }
    fn spy(&self, i: i32) -> f32 {
        self.sp.f(o4(SP_Y, i))
    }
    fn spz(&self, i: i32) -> f32 {
        self.sp.f(o4(SP_Z, i))
    }
    fn set_sp(&mut self, i: i32, x: f32, y: f32, z: f32) {
        self.sp.set_f(o4(SP_X, i), x);
        self.sp.set_f(o4(SP_Y, i), y);
        self.sp.set_f(o4(SP_Z, i), z);
    }
    fn sp_kind(&self, i: i32) -> i16 {
        self.sp.h(o2(SP_KIND, i))
    }
    fn set_sp_kind(&mut self, i: i32, v: i16) {
        self.sp.set_h(o2(SP_KIND, i), v);
    }
    /// First control point of spline `k` (one-based; `k + 1` closes it).
    pub(crate) fn sp_start(&self, k: i32) -> i16 {
        self.sp.h(o2(SP_START, k))
    }
    pub(crate) fn set_sp_start(&mut self, k: i32, v: i16) {
        self.sp.set_h(o2(SP_START, k), v);
    }
    pub(crate) fn n_splines(&self) -> i32 {
        self.sp.i(SP_COUNT)
    }
    pub(crate) fn set_n_splines(&mut self, n: i32) {
        self.sp.set_i(SP_COUNT, n);
    }

    // Arc table.
    pub(crate) fn acx(&self, i: i32) -> f32 {
        self.ac.f(o4(AC_X, i))
    }
    pub(crate) fn acy(&self, i: i32) -> f32 {
        self.ac.f(o4(AC_Y, i))
    }
    pub(crate) fn acz(&self, i: i32) -> f32 {
        self.ac.f(o4(AC_Z, i))
    }
    pub(crate) fn set_ac(&mut self, i: i32, x: f32, y: f32, z: f32) {
        self.ac.set_f(o4(AC_X, i), x);
        self.ac.set_f(o4(AC_Y, i), y);
        self.ac.set_f(o4(AC_Z, i), z);
    }
    pub(crate) fn n_arcs(&self) -> i32 {
        self.ac.i(AC_COUNT)
    }
    pub(crate) fn set_n_arcs(&mut self, n: i32) {
        self.ac.set_i(AC_COUNT, n);
    }

    /// Whether segment `s` is a straight segment of zero length.
    pub(crate) fn is_point(&self, s: i32) -> bool {
        self.kind(s) == KIND_LINE
            && near(self.px(2 * s - 1), self.px(2 * s), POINT_TOL)
            && near(self.py(2 * s - 1), self.py(2 * s), POINT_TOL)
            && near(self.pz(2 * s - 1), self.pz(2 * s), POINT_TOL)
    }

    /// The last shape that is a real outline (not a mark, label, degenerate point or plain
    /// contour); the shape count when there is none.
    pub(crate) fn last_outline(&self) -> i32 {
        let n = self.n_shapes();
        let mut j = n;
        while j > 0 {
            let first = i32::from(self.hb(0, j));
            let end = i32::from(self.hb(0, j + 1));
            let c0 = i32::from(self.code(first));
            let c1 = i32::from(self.code(end - 1));
            let k = self.kind(first);
            let real = k != KIND_MARK
                && (first < end - 1
                    || k != 0
                    || !near(self.px(2 * first - 1), self.px(2 * first), POINT_TOL)
                    || !near(self.py(2 * first - 1), self.py(2 * first), POINT_TOL))
                && !is_label(c0)
                && !is_label(c1);
            if real && (is_nesting(c0) || is_contour(c0) || is_nesting(c1) || is_contour(c1)) {
                return j;
            }
            j -= 1;
        }
        n
    }

    /// Rebuilds the shapes with compacted spline and arc tables. Plain shapes keep their
    /// segments; every non-empty range of an outline or contour shape becomes one polyline
    /// segment whose arcs and splines are written out as control points.
    pub(crate) fn compact_tables(&mut self) {
        let n_spl = self.n_splines();
        self.set_sp_start(30_000, 0x7fbd);
        // Move the control points, spline starts and arc centres to the tops of their arrays.
        let n_cp = i32::from(self.sp_start(n_spl + 1)) - 1;
        let mut l = n_cp;
        while l > 0 {
            let d = 32_700 - n_cp + l;
            let (x, y, z, k) = (self.spx(l), self.spy(l), self.spz(l), self.sp_kind(l));
            self.set_sp(d, x, y, z);
            self.set_sp_kind(d, k);
            l -= 1;
        }
        for t in 0..n_spl {
            let v = self
                .sp_start(30_000 - t)
                .wrapping_sub(self.sp_start(n_spl + 1 - t))
                .wrapping_add(self.sp_start(n_spl - t));
            self.set_sp_start(29_999 - t, v);
        }
        let n_arc = self.n_arcs();
        for t in 0..n_arc {
            let (x, y, z) = (
                self.acx(n_arc - t),
                self.acy(n_arc - t),
                self.acz(n_arc - t),
            );
            self.set_ac(30_000 - t, x, y, z);
        }
        let mut cur = Cursor {
            seg: 1,
            arc: 1,
            spl: 1,
        };
        let n = self.n_shapes();
        let mut first = i32::from(self.hb(0, 1));
        for j in 1..=n {
            let b2 = i32::from(self.hb(1, j));
            let b3 = i32::from(self.hb(2, j));
            let end = i32::from(self.hb(0, j + 1));
            let c0 = i32::from(self.code(first));
            let c1 = i32::from(self.code(end - 1));
            let k0 = self.kind(first);
            let mut len = [b2 - first, b3 - b2, end - b3];
            let plain = (!is_nesting(c0) && !is_contour(c0) && !is_nesting(c1) && !is_contour(c1))
                || k0 == KIND_MARK
                || self.is_point(first);
            if plain {
                for src in first..end {
                    self.move_segment(&mut cur, src, Merge::None);
                }
            } else {
                if !(is_nesting(c0) && is_nesting(c1)) {
                    if is_nesting(c0) && !is_nesting(c1) {
                        self.set_code(end - 1, c0 as i16);
                    } else if is_nesting(c1) && !is_nesting(c0) {
                        self.set_code(first, c1 as i16);
                    }
                }
                let ranges = [(first, b2), (b2, b3), (b3, end)];
                for (r, &(a, b)) in ranges.iter().enumerate() {
                    if a < b {
                        for src in a..b {
                            let m = Merge::Into {
                                first: src == a,
                                last: src == b - 1,
                            };
                            self.move_segment(&mut cur, src, m);
                        }
                        len[r] = 1;
                    }
                }
            }
            let h1 = self.hb(0, j);
            let h2 = (len[0] as i16).wrapping_add(h1);
            self.set_hb(1, j, h2);
            let h3 = h2.wrapping_add(len[1] as i16);
            self.set_hb(2, j, h3);
            self.set_hb(0, j + 1, h3.wrapping_add(len[2] as i16));
            first = end;
        }
        self.set_n_arcs(cur.arc - 1);
        self.set_n_splines(cur.spl - 1);
    }

    /// Moves source segment `src` to the write cursor. Without merging the segment is copied
    /// with its arc centre or spline run; when merging, the segments of a range are joined into
    /// one polyline segment.
    fn move_segment(&mut self, cur: &mut Cursor, src: i32, m: Merge) {
        let d = cur.seg;
        let n_arc = self.n_arcs();
        let n_spl = self.n_splines();
        let merging = matches!(m, Merge::Into { .. });
        let mut w = match m {
            Merge::None => i32::from(self.sp_start(cur.spl)),
            Merge::Into { first: true, .. } => i32::from(self.sp_start(cur.spl)),
            Merge::Into { first: false, .. } => i32::from(self.sp_start(cur.spl + 1)),
        };
        let first = matches!(m, Merge::Into { first: true, .. });
        if d != src && (!merging || first) {
            // Copy the segment fields and the start point.
            let (k, r, c, a1, a2) = (
                self.kind(src),
                self.sref(src),
                self.code(src),
                self.aux1(src),
                self.aux2(src),
            );
            self.set_kind(d, k);
            self.set_sref(d, r);
            self.set_code(d, c);
            self.set_aux1(d, a1);
            self.set_aux2(d, a2);
            self.copy_point(2 * d - 1, 2 * src - 1);
            if !merging {
                self.copy_point(2 * d, 2 * src);
            }
        }
        let k = self.kind(src);
        if k.wrapping_abs() == 1 {
            let at = i32::from(self.sref(src)) + MAX_ARCS - n_arc;
            if merging {
                let (x, y, z) = (self.acx(at), self.acy(at), self.acz(at));
                self.set_sp(w, x, y, z);
                self.set_sp_kind(w, k);
                w += 1;
            } else {
                let a = cur.arc;
                let (x, y, z) = (self.acx(at), self.acy(at), self.acz(at));
                self.set_ac(a, x, y, z);
                self.set_sref(d, a as i16);
                cur.arc = a + 1;
                cur.seg = d + 1;
                return;
            }
        } else if k == KIND_SPLINE {
            let at = i32::from(self.sref(src)) + 30_000 - n_spl;
            let s0 = i32::from(self.sp_start(at - 1));
            let s1 = i32::from(self.sp_start(at));
            for l in s0..s1 {
                let (x, y, z, kk) = (self.spx(l), self.spy(l), self.spz(l), self.sp_kind(l));
                let to = w + (l - s0);
                self.set_sp(to, x, y, z);
                self.set_sp_kind(to, kk);
            }
            if s0 < s1 {
                w += s1 - s0;
            }
            if !merging {
                let a = cur.spl;
                self.set_sref(d, a as i16);
                cur.spl = a + 1;
                self.set_sp_start(a + 1, w as i16);
                cur.seg = d + 1;
                return;
            }
        } else if !merging {
            cur.seg = d + 1;
            return;
        }
        // Merging: close the range at its last segment, else record the joint as a vertex.
        if let Merge::Into { last: false, .. } = m {
            let (x, y, z) = (self.px(2 * src), self.py(2 * src), self.pz(2 * src));
            self.set_sp(w, x, y, z);
            self.set_sp_kind(w, 0);
            self.set_sp_start(cur.spl + 1, (w + 1) as i16);
        } else {
            let a = cur.spl;
            if i32::from(self.sp_start(a)) < w {
                self.set_kind(d, KIND_SPLINE);
                self.set_sref(d, a as i16);
                cur.spl = a + 1;
                self.set_sp_start(a + 1, w as i16);
            } else {
                self.set_kind(d, KIND_LINE);
                self.set_sref(d, 0);
            }
            self.copy_point(2 * d, 2 * src);
            cur.seg = d + 1;
        }
    }
}

/// Write positions while shapes are rebuilt.
struct Cursor {
    seg: i32,
    arc: i32,
    spl: i32,
}

/// How a segment is moved.
#[derive(Clone, Copy)]
enum Merge {
    /// Copied as it is.
    None,
    /// Joined into the polyline of its range.
    Into { first: bool, last: bool },
}
