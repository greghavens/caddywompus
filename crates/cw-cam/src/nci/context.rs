//! Compact NCI context records: the machining context of the following motion (units, work
//! plane, WCS, work offset, axis substitution, turning and pattern state, dynamic WCS and
//! fixture frame).
//!
//! The record tag selects how much of the context is written: each larger tag carries every
//! block of the smaller ones first. Planes are nine 32-bit floats in row-major order.

use super::{Cursor, NciError, NciWriter};

/// A 3×3 matrix, rows first.
pub type Plane = [[f32; 3]; 3];

/// The identity plane.
pub const IDENTITY: Plane = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Work offset value meaning "none" for the dynamic WCS.
pub const NO_WORK_OFFSET: u32 = 0xFFFF_FFFF;

/// Context tags, from the smallest payload to the largest.
pub mod tag {
    /// Legacy reader-only context (unit, compensation, work origin and plane).
    pub const LEGACY: u32 = 0x14;
    /// Plain context.
    pub const PLAIN: u32 = 0x18;
    /// Plus axis substitution.
    pub const AXIS_SUBSTITUTION: u32 = 0x1c;
    /// Plus context type, spindle, tailstock and feed mode.
    pub const TURNING: u32 = 0x1d;
    /// Plus internal id, pattern id and optional flag.
    pub const IDS: u32 = 0x407;
    /// Plus tool-change, group, part catcher, quality, jet mode, turning orientation, channel.
    pub const SECTION: u32 = 0x40a;
    /// Plus the dynamic WCS.
    pub const DYNAMIC_WCS: u32 = 0x40c;
    /// Plus the fixture frame.
    pub const FIXTURE: u32 = 0x40d;
}

/// True for a context tag (current or legacy).
#[must_use]
pub fn is_context_tag(t: u32) -> bool {
    matches!(
        t,
        tag::LEGACY
            | tag::PLAIN
            | tag::AXIS_SUBSTITUTION
            | tag::TURNING
            | tag::IDS
            | tag::SECTION
            | tag::DYNAMIC_WCS
            | tag::FIXTURE
    )
}

/// The context of the following motion.
#[derive(Clone, Debug, PartialEq)]
pub struct NciContext {
    /// Unit (0 or 1).
    pub unit: u32,
    /// Radius compensation on.
    pub radius_compensation: bool,
    /// Tool axis index (0 X, 1 Y, 2 Z).
    pub tool_axis: u32,
    /// Work plane origin.
    pub work_origin: [f32; 3],
    /// Work plane.
    pub work_plane: Plane,
    /// WCS origin.
    pub wcs_origin: [f32; 3],
    /// WCS plane.
    pub wcs_plane: Plane,
    /// Work offset.
    pub work_offset: u32,
    /// Disjoint flag.
    pub disjoint: bool,
    /// Axis substitution on.
    pub axis_substitution: bool,
    /// Axis substitution radius (+∞ when never set, −1 when set to a non-positive value).
    pub axis_substitution_radius: f32,
    /// Context type.
    pub context_type: u32,
    /// Spindle.
    pub spindle: u32,
    /// Tailstock on.
    pub tailstock: bool,
    /// Feed mode.
    pub feed_mode: u32,
    /// Internal id.
    pub internal_id: u32,
    /// Pattern id.
    pub pattern_id: u32,
    /// Optional section.
    pub optional: bool,
    /// Force a tool change.
    pub force_tool_change: bool,
    /// Internal group id.
    pub group_id: u32,
    /// Part catcher on.
    pub part_catcher: bool,
    /// Quality.
    pub quality: u32,
    /// Jet mode.
    pub jet_mode: u32,
    /// Turning tool orientation.
    pub turning_orientation: f32,
    /// Channel.
    pub channel: u32,
    /// Dynamic WCS origin.
    pub dynamic_wcs_origin: [f32; 3],
    /// Dynamic WCS plane.
    pub dynamic_wcs_plane: Plane,
    /// Dynamic work offset ([`NO_WORK_OFFSET`] for none).
    pub dynamic_work_offset: u32,
    /// Fixture frame origin.
    pub fixture_origin: [f32; 3],
    /// Fixture frame plane.
    pub fixture_plane: Plane,
}

impl Default for NciContext {
    fn default() -> Self {
        NciContext {
            unit: 0,
            radius_compensation: false,
            tool_axis: 2,
            work_origin: [0.0; 3],
            work_plane: IDENTITY,
            wcs_origin: [0.0; 3],
            wcs_plane: IDENTITY,
            work_offset: 0,
            disjoint: false,
            axis_substitution: false,
            axis_substitution_radius: f32::INFINITY,
            context_type: 0,
            spindle: 0,
            tailstock: false,
            feed_mode: 0,
            internal_id: 0,
            pattern_id: 0,
            optional: false,
            force_tool_change: false,
            group_id: 0,
            part_catcher: false,
            quality: 0,
            jet_mode: 0,
            turning_orientation: 0.0,
            channel: 0,
            dynamic_wcs_origin: [0.0; 3],
            dynamic_wcs_plane: IDENTITY,
            dynamic_work_offset: NO_WORK_OFFSET,
            fixture_origin: [0.0; 3],
            fixture_plane: IDENTITY,
        }
    }
}

fn transpose_mul(w: &Plane, v: [f32; 3]) -> [f32; 3] {
    let mut r = [0.0f32; 3];
    for (i, ri) in r.iter_mut().enumerate() {
        *ri = w[0][i] * v[0] + w[1][i] * v[1] + w[2][i] * v[2];
    }
    r
}

fn transpose_mat(w: &Plane, m: &Plane) -> Plane {
    let mut r = [[0.0f32; 3]; 3];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, x) in row.iter_mut().enumerate() {
            *x = w[0][i] * m[0][j] + w[1][i] * m[1][j] + w[2][i] * m[2][j];
        }
    }
    r
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

impl NciContext {
    /// Sets the axis-substitution radius: a non-positive value is stored as −1.
    pub fn set_axis_substitution_radius(&mut self, r: f32) {
        self.axis_substitution_radius = if r <= 0.0 { -1.0 } else { r };
    }

    /// The tag the writer selects: each check raises the level when its fields differ from
    /// the defaults (the channel never does); `pending_force` is the writer's pending
    /// force-tool-change flag.
    #[must_use]
    pub fn tag(&self, pending_force: bool) -> u32 {
        let mut t = tag::PLAIN;
        if self.axis_substitution {
            t = tag::AXIS_SUBSTITUTION;
        }
        if self.context_type != 0 || self.tailstock || self.spindle != 0 || self.feed_mode != 0 {
            t = tag::TURNING;
        }
        if self.internal_id != 0 || self.pattern_id != 0 || self.optional {
            t = tag::IDS;
        }
        if pending_force
            || self.force_tool_change
            || self.group_id != 0
            || self.part_catcher
            || self.quality != 0
            || self.jet_mode != 0
            || self.turning_orientation != 0.0
        {
            t = tag::SECTION;
        }
        if self.dynamic_work_offset != NO_WORK_OFFSET {
            t = tag::DYNAMIC_WCS;
        }
        if self.fixture_origin != [0.0; 3] || self.fixture_plane != IDENTITY {
            t = tag::FIXTURE;
        }
        t
    }

    /// The context expressed in its WCS: work plane, fixture frame and (when a dynamic work
    /// offset is set) the dynamic WCS are moved into WCS coordinates, an unset dynamic WCS is
    /// reset, and the WCS becomes the identity at the origin.
    #[must_use]
    pub fn mapped_to_wcs(&self) -> NciContext {
        let mut c = self.clone();
        let w = &self.wcs_plane;
        let o = self.wcs_origin;
        c.work_origin = transpose_mul(w, sub(self.work_origin, o));
        c.work_plane = transpose_mat(w, &self.work_plane);
        c.fixture_origin = transpose_mul(w, sub(self.fixture_origin, o));
        c.fixture_plane = transpose_mat(w, &self.fixture_plane);
        if self.dynamic_work_offset != NO_WORK_OFFSET {
            c.dynamic_wcs_origin = transpose_mul(w, sub(self.dynamic_wcs_origin, o));
            c.dynamic_wcs_plane = transpose_mat(w, &self.dynamic_wcs_plane);
        } else {
            c.dynamic_wcs_origin = [0.0; 3];
            c.dynamic_wcs_plane = IDENTITY;
        }
        c.wcs_origin = [0.0; 3];
        c.wcs_plane = IDENTITY;
        c
    }

    /// The model frame a reader rebuilds: the negated WCS origin and the transposed WCS plane.
    #[must_use]
    pub fn model_frame(&self) -> ([f32; 3], Plane) {
        let o = self.wcs_origin;
        let w = &self.wcs_plane;
        let mut t = [[0.0f32; 3]; 3];
        for (i, row) in t.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x = w[j][i];
            }
        }
        ([-o[0], -o[1], -o[2]], t)
    }
}

impl NciWriter {
    fn plane(&mut self, p: &Plane) {
        for row in p {
            self.v3f(*row);
        }
    }

    fn flag(&mut self, b: bool) {
        self.u32(u32::from(b));
    }

    /// Writes a context record with the smallest tag that carries it.
    pub(super) fn write_context(&mut self, c: &NciContext) {
        let t = c.tag(self.force_tool_change);
        self.u32(t);
        self.u32(c.unit);
        self.flag(c.radius_compensation);
        self.u32(c.tool_axis);
        self.v3f(c.work_origin);
        self.plane(&c.work_plane);
        self.v3f(c.wcs_origin);
        self.plane(&c.wcs_plane);
        self.u32(c.work_offset);
        self.flag(c.disjoint);
        if t == tag::PLAIN {
            return;
        }
        self.flag(c.axis_substitution);
        self.f32(c.axis_substitution_radius);
        if t == tag::AXIS_SUBSTITUTION {
            return;
        }
        self.u32(c.context_type);
        self.u32(c.spindle);
        self.flag(c.tailstock);
        self.u32(c.feed_mode);
        if t == tag::TURNING {
            return;
        }
        self.u32(c.internal_id);
        self.u32(c.pattern_id);
        self.flag(c.optional);
        if t == tag::IDS {
            return;
        }
        self.flag(self.force_tool_change || c.force_tool_change);
        self.u32(c.group_id);
        self.flag(c.part_catcher);
        self.u32(c.quality);
        self.u32(c.jet_mode);
        self.f32(c.turning_orientation);
        self.u32(c.channel);
        self.buf.extend_from_slice(&[0u8; 8]);
        if t == tag::SECTION {
            return;
        }
        self.v3f(c.dynamic_wcs_origin);
        self.plane(&c.dynamic_wcs_plane);
        self.u32(c.dynamic_work_offset);
        if t == tag::DYNAMIC_WCS {
            return;
        }
        self.v3f(c.fixture_origin);
        self.plane(&c.fixture_plane);
    }
}

fn plane(c: &mut Cursor<'_>) -> Result<Plane, NciError> {
    Ok([c.v3f()?, c.v3f()?, c.v3f()?])
}

/// Reads the payload of a context tag.
pub(super) fn read_context(t: u32, c: &mut Cursor<'_>) -> Result<NciContext, NciError> {
    let mut x = NciContext {
        unit: c.u32()?,
        ..NciContext::default()
    };
    if x.unit > 1 {
        return Err(NciError::BadValue(t));
    }
    x.radius_compensation = c.u32()? != 0;
    if t == tag::LEGACY {
        x.work_origin = c.v3f()?;
        x.work_plane = plane(c)?;
        return Ok(x);
    }
    x.tool_axis = c.u32()?;
    x.work_origin = c.v3f()?;
    x.work_plane = plane(c)?;
    x.wcs_origin = c.v3f()?;
    x.wcs_plane = plane(c)?;
    x.work_offset = c.u32()?;
    x.disjoint = c.u32()? != 0;
    if t == tag::PLAIN {
        return Ok(x);
    }
    x.axis_substitution = c.u32()? != 0;
    x.axis_substitution_radius = c.f32()?;
    if t == tag::AXIS_SUBSTITUTION {
        return Ok(x);
    }
    x.context_type = c.u32()?;
    x.spindle = c.u32()?;
    x.tailstock = c.u32()? != 0;
    x.feed_mode = c.u32()?;
    if t == tag::TURNING {
        return Ok(x);
    }
    x.internal_id = c.u32()?;
    x.pattern_id = c.u32()?;
    x.optional = c.u32()? != 0;
    if t == tag::IDS {
        return Ok(x);
    }
    x.force_tool_change = c.u32()? != 0;
    x.group_id = c.u32()?;
    x.part_catcher = c.u32()? != 0;
    x.quality = c.u32()?;
    x.jet_mode = c.u32()?;
    x.turning_orientation = c.f32()?;
    x.channel = c.u32()?;
    c.take(8)?;
    if t == tag::SECTION {
        return Ok(x);
    }
    x.dynamic_wcs_origin = c.v3f()?;
    x.dynamic_wcs_plane = plane(c)?;
    x.dynamic_work_offset = c.u32()?;
    if t == tag::DYNAMIC_WCS {
        return Ok(x);
    }
    x.fixture_origin = c.v3f()?;
    x.fixture_plane = plane(c)?;
    Ok(x)
}

#[cfg(test)]
mod tests {
    use super::super::{NciRecord, NciWriter, read};
    use super::*;

    fn written(c: &NciContext) -> (u32, usize) {
        let mut w = NciWriter::new();
        let start = w.buf.len();
        w.write(&NciRecord::Context(c.clone())).unwrap();
        let b = w.into_bytes();
        (
            u32::from_le_bytes(b[start..start + 4].try_into().unwrap()),
            b.len() - start - 4,
        )
    }

    #[test]
    fn tag_selection_and_payload_sizes() {
        let mut c = NciContext::default();
        assert_eq!(written(&c), (0x18, 0x74));
        c.axis_substitution = true;
        assert_eq!(written(&c), (0x1c, 0x7c));
        c.feed_mode = 1;
        assert_eq!(written(&c), (0x1d, 0x8c));
        c.optional = true;
        assert_eq!(written(&c), (0x407, 0x98));
        c.quality = 2;
        assert_eq!(written(&c), (0x40a, 0xbc));
        c.dynamic_work_offset = 54;
        assert_eq!(written(&c), (0x40c, 0xf0));
        c.fixture_origin = [1.0, 0.0, 0.0];
        assert_eq!(written(&c), (0x40d, 0x120));
        // Only the largest applicable level counts; the channel never raises it.
        let mut d = NciContext {
            channel: 3,
            ..NciContext::default()
        };
        assert_eq!(written(&d).0, 0x18);
        d.pattern_id = 1;
        assert_eq!(written(&d).0, 0x407);
    }

    #[test]
    fn pending_force_flag_raises_the_level_and_is_written() {
        let mut w = NciWriter::new();
        w.write(&NciRecord::ParamInt(
            super::super::FORCE_TOOL_CHANGE.into(),
            1,
        ))
        .unwrap();
        w.write(&NciRecord::Context(NciContext::default())).unwrap();
        let recs = read(&w.into_bytes()).unwrap();
        match &recs[1] {
            NciRecord::Context(c) => assert!(c.force_tool_change),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn round_trip_every_level() {
        let mut c = NciContext {
            unit: 1,
            radius_compensation: true,
            tool_axis: 0,
            work_origin: [1.0, 2.0, 3.0],
            wcs_origin: [4.0, 5.0, 6.0],
            work_offset: 2,
            disjoint: true,
            axis_substitution: true,
            context_type: 3,
            spindle: 1,
            tailstock: true,
            internal_id: 9,
            pattern_id: 4,
            group_id: 7,
            part_catcher: true,
            jet_mode: 1,
            turning_orientation: 0.5,
            channel: 2,
            dynamic_wcs_origin: [1.0, 1.0, 1.0],
            dynamic_work_offset: 55,
            fixture_plane: [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            ..NciContext::default()
        };
        c.set_axis_substitution_radius(-3.0);
        assert_eq!(c.axis_substitution_radius, -1.0);
        let mut w = NciWriter::new();
        w.write(&NciRecord::Context(c.clone())).unwrap();
        assert_eq!(read(&w.into_bytes()).unwrap(), vec![NciRecord::Context(c)]);
    }

    #[test]
    fn legacy_context_and_unit_check() {
        let mut b = NciWriter::new().into_bytes();
        b.extend_from_slice(&0x14u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes());
        for v in [
            1.0f32, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
        ] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        let recs = read(&b).unwrap();
        let NciRecord::Context(c) = &recs[0] else {
            panic!()
        };
        assert_eq!(c.unit, 1);
        assert_eq!(c.work_origin, [1.0, 2.0, 3.0]);
        assert_eq!(c.wcs_plane, IDENTITY);
        let mut bad = NciWriter::new().into_bytes();
        bad.extend_from_slice(&0x18u32.to_le_bytes());
        bad.extend_from_slice(&2u32.to_le_bytes());
        bad.extend_from_slice(&[0u8; 0x70]);
        assert_eq!(read(&bad), Err(NciError::BadValue(0x18)));
    }

    #[test]
    fn map_to_wcs() {
        let quarter: Plane = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
        let c = NciContext {
            wcs_origin: [10.0, 0.0, 0.0],
            wcs_plane: quarter,
            work_origin: [10.0, 2.0, 0.0],
            work_plane: quarter,
            ..NciContext::default()
        };
        let m = c.mapped_to_wcs();
        assert_eq!(m.wcs_origin, [0.0; 3]);
        assert_eq!(m.wcs_plane, IDENTITY);
        assert_eq!(m.work_origin, [-2.0, 0.0, 0.0]);
        assert_eq!(
            m.work_plane,
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        );
        assert_eq!(m.dynamic_wcs_plane, IDENTITY);
        let (o, t) = c.model_frame();
        assert_eq!(o, [-10.0, -0.0, -0.0]);
        assert_eq!(t[0], [0.0, -1.0, 0.0]);
    }
}
