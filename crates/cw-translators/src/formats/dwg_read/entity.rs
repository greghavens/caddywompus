//! Drawing object data, text and handle streams.

use super::{Bits, CadVersion, DwgDocument, DwgObject};
use crate::formats::cad::{CadColor, CadKind, LwVertex};
use crate::formats::dxf::spline_entity;
use crate::formats::dxf_spline::{SplineGroups, read_spline};
use cw_math::{Point3, Vector3};

/// The owner of a drawing entity.
#[derive(Debug, PartialEq, Eq)]
pub enum Space {
    /// Top-level model geometry.
    Model,
    /// Paper space of the active layout.
    Paper,
    /// Handle of the owning block record.
    Block(u64),
}

/// Geometry and style of an entity, in drawing units.
#[derive(Debug)]
pub struct DwgEntity {
    /// Model, paper or block space.
    pub space: Space,
    /// Layer table record handle.
    pub layer: u64,
    /// Indexed, inherited or true colour.
    pub color: CadColor,
    /// Entity visibility flag, independent of layer visibility.
    pub invisible: bool,
    /// Geometry in the same coordinate system as the drawing writer.
    pub kind: CadKind,
}

impl Bits<'_> {
    pub(super) fn short(&mut self) -> Option<u16> {
        Some(match self.bits(2)? {
            0 => self.little(2)? as u16,
            1 => self.bits(8)? as u16,
            2 => 0,
            _ => 256,
        })
    }
    fn long(&mut self) -> Option<usize> {
        Some(match self.bits(2)? {
            0 => self.little(4)? as usize,
            1 => self.bits(8)? as usize,
            2 => 0,
            _ => return None,
        })
    }
    fn raw(&mut self) -> Option<f64> {
        let v = f64::from_bits(self.little(8)?);
        v.is_finite().then_some(v)
    }
    fn number(&mut self) -> Option<f64> {
        match self.bits(2)? {
            0 => self.raw(),
            1 => Some(1.),
            2 => Some(0.),
            _ => None,
        }
    }
    fn delta(&mut self, base: f64) -> Option<f64> {
        let mut b = base.to_le_bytes();
        match self.bits(2)? {
            0 => return Some(base),
            3 => return self.raw(),
            2 => b[4..6].copy_from_slice(&(self.little(2)? as u16).to_le_bytes()),
            _ => (),
        }
        b[..4].copy_from_slice(&(self.little(4)? as u32).to_le_bytes());
        let v = f64::from_le_bytes(b);
        v.is_finite().then_some(v)
    }
    fn point(&mut self) -> Option<Point3> {
        Some(Point3::new(self.number()?, self.number()?, self.number()?))
    }
    fn vector(&mut self) -> Option<Vector3> {
        Some(self.point()? - Point3::ORIGIN)
    }
    fn normal(&mut self) -> Option<Vector3> {
        if self.bits(1)? == 1 {
            Some(Vector3::Z)
        } else {
            self.vector()
        }
    }
    fn thickness(&mut self) -> Option<()> {
        if self.bits(1)? == 0 {
            self.number()?;
        }
        Some(())
    }
    fn reference(&mut self, h: u64) -> Option<u64> {
        let (code, v) = self.handle()?;
        match code {
            0..=5 => Some(v),
            6 => h.checked_add(1),
            8 => h.checked_sub(1),
            10 => h.checked_add(v),
            12 => h.checked_sub(v),
            _ => None,
        }
    }
    fn polyline(&mut self) -> Option<CadKind> {
        let flags = self.short()?;
        if flags & 4 != 0 {
            self.number()?;
        }
        let elevation = if flags & 8 != 0 { self.number()? } else { 0. };
        if flags & 2 != 0 {
            self.number()?;
        }
        let normal = if flags & 1 != 0 {
            self.vector()?
        } else {
            Vector3::Z
        };
        let n = self.long()?;
        let bulges = if flags & 16 != 0 { self.long()? } else { 0 };
        if flags & 1024 != 0 {
            self.long()?;
        }
        if flags & 32 != 0 {
            self.long()?;
        }
        if n > self.data.len().saturating_mul(2) || bulges > n {
            return None;
        }
        let mut vertices = Vec::new();
        let (mut x, mut y) = (0., 0.);
        for i in 0..n {
            x = if i == 0 { self.raw()? } else { self.delta(x)? };
            y = if i == 0 { self.raw()? } else { self.delta(y)? };
            vertices.push(LwVertex { x, y, bulge: 0. });
        }
        for v in &mut vertices[..bulges] {
            v.bulge = self.number()?;
        }
        Some(CadKind::LwPolyline {
            vertices,
            elevation,
            normal,
            closed: flags & 512 != 0,
        })
    }
    fn text(&mut self, text: String) -> Option<CadKind> {
        let flags = self.bits(8)?;
        let z = if flags & 1 == 0 { self.raw()? } else { 0. };
        let position = Point3::new(self.raw()?, self.raw()?, z);
        let align = if flags & 2 == 0 {
            Point3::new(self.delta(position.x)?, self.delta(position.y)?, z)
        } else {
            position
        };
        self.normal()?;
        self.thickness()?;
        if flags & 4 == 0 {
            self.raw()?;
        }
        let rotation = if flags & 8 == 0 { self.raw()? } else { 0. };
        let height = self.raw()?;
        if flags & 16 == 0 {
            self.raw()?;
        }
        if flags & 32 == 0 {
            self.short()?;
        }
        let halign = if flags & 64 == 0 {
            self.short()? as i16
        } else {
            0
        };
        Some(CadKind::Text {
            position,
            height,
            rotation,
            text,
            align,
            halign,
        })
    }
    /// A spline's own data (see the writer's `spline_data`): by control points, or by fit
    /// points, which only the chord parameterization the reader builds is read from.
    fn spline(&mut self, version: CadVersion) -> Option<CadKind> {
        let mut scenario = self.long()?;
        let mut parameterization = 0;
        if matches!(version, CadVersion::R2013 | CadVersion::R2018) {
            let flags = self.long()?;
            parameterization = self.long()?;
            scenario = if flags & 8 != 0 { 2 } else { 1 };
        }
        if scenario == 2 {
            self.long()?;
            let fit_tolerance = self.number()?;
            let start = self.point()?;
            let end = self.point()?;
            let count = self.long()?;
            if count > self.data.len() {
                return None;
            }
            let mut fit_points = Vec::with_capacity(count);
            for _ in 0..count {
                let q = self.point()?;
                fit_points.push([q.x, q.y, q.z]);
            }
            if parameterization != 0 {
                return None;
            }
            let groups = SplineGroups {
                degree: 3,
                fit_points,
                start_tangent: [start.x, start.y, start.z],
                end_tangent: [end.x, end.y, end.z],
                fit_tolerance,
                ..SplineGroups::default()
            };
            let read = read_spline(&groups)?;
            return Some(spline_entity(&read.curve, read.fit.as_ref()));
        }
        if scenario != 1 {
            return None;
        }
        let degree = self.long()? as u32;
        self.bits(1)?;
        let closed = self.bits(1)? != 0;
        let periodic = self.bits(1)? != 0;
        let knot_tolerance = self.number()?;
        self.number()?;
        let nk = self.long()?;
        let nc = self.long()?;
        let weighted = self.bits(1)? != 0;
        // A periodic curve may be in its compact form: one knot more than control points.
        let compact = periodic && nc >= 1 && nk == nc + 1;
        if (!compact && nk != nc.checked_add(degree as usize)?.checked_add(1)?)
            || nk > self.data.len().saturating_mul(4)
        {
            return None;
        }
        let mut knots = Vec::new();
        for _ in 0..nk {
            knots.push(self.number()?);
        }
        let mut control_points = Vec::new();
        let mut weights = Vec::new();
        for _ in 0..nc {
            control_points.push(self.point()?);
            if weighted {
                weights.push(self.number()?);
            }
        }
        Some(CadKind::Spline {
            degree,
            knots,
            control_points,
            weighted_points: Vec::new(),
            weights,
            knot_tolerance,
            closed,
            periodic,
            ends_match: false,
            fit: None,
        })
    }

    fn geometry(&mut self, obj: &DwgObject, version: CadVersion) -> Option<CadKind> {
        Some(match obj.type_code {
            1 => self.text(obj.first_string()?)?,
            0x11 | 0x12 => {
                let center = self.point()?;
                let radius = self.number()?;
                self.thickness()?;
                let normal = self.normal()?;
                if obj.type_code == 0x12 {
                    CadKind::Circle {
                        center,
                        radius,
                        normal,
                    }
                } else {
                    CadKind::Arc {
                        center,
                        radius,
                        normal,
                        start_angle: self.number()?,
                        end_angle: self.number()?,
                    }
                }
            }
            0x13 => {
                let flat = self.bits(1)? != 0;
                let mut coord = || {
                    let a = self.raw()?;
                    Some((a, self.delta(a)?))
                };
                let (x, u) = coord()?;
                let (y, v) = coord()?;
                let (z, w) = if flat { (0., 0.) } else { coord()? };
                CadKind::Line {
                    start: Point3::new(x, y, z),
                    end: Point3::new(u, v, w),
                }
            }
            0x1b => CadKind::Point(self.point()?),
            0x1f => {
                self.thickness()?;
                let z = self.number()?;
                let mut corners = [Point3::ORIGIN; 4];
                for p in &mut corners {
                    *p = Point3::new(self.raw()?, self.raw()?, z);
                }
                CadKind::Solid { corners }
            }
            0x23 => CadKind::Ellipse {
                center: self.point()?,
                major_axis: self.vector()?,
                normal: self.vector()?,
                ratio: self.number()?,
                start: self.number()?,
                end: self.number()?,
            },
            0x24 => self.spline(version)?,
            0x4d => self.polyline()?,
            _ => return None,
        })
    }
}

fn strings(data: &[u8], end: usize) -> Option<(Bits<'_>, usize)> {
    let mut b = Bits {
        data,
        pos: end.checked_sub(1)?,
    };
    if b.bits(1)? == 0 {
        return None;
    }
    let mut at = end.checked_sub(17)?;
    b.pos = at;
    let mut size = b.little(2)? as usize;
    if size & 0x8000 != 0 {
        at = at.checked_sub(16)?;
        b.pos = at;
        size = (size & 0x7fff) | ((b.little(2)? as usize) << 15);
    }
    b.pos = at.checked_sub(size)?;
    Some((b, at))
}

fn string(b: &mut Bits<'_>, end: usize) -> Option<String> {
    let n = b.short()?;
    if b.pos + usize::from(n) * 16 > end {
        return None;
    }
    let mut units = (0..n)
        .map(|_| Some(b.little(2)? as u16))
        .collect::<Option<Vec<_>>>()?;
    if units.last() == Some(&0) {
        units.pop();
    }
    String::from_utf16(&units).ok()
}

pub(super) fn class_names(section: &[u8]) -> Option<std::collections::BTreeMap<u16, String>> {
    let offset = if super::word(section, 20)? == 0 {
        24
    } else {
        20
    };
    let data = section.get(offset..)?;
    let end = super::word(data, 0)? as usize;
    let mut d = Bits { data, pos: 32 };
    let last = d.short()?;
    d.bits(17)?;
    let (mut names, limit) = strings(data, end)?;
    let stop = names.pos;
    let mut classes = std::collections::BTreeMap::new();
    for _ in 500..=last {
        let id = d.short()?;
        d.short()?;
        string(&mut names, limit)?;
        string(&mut names, limit)?;
        let name = string(&mut names, limit)?;
        d.bits(1)?;
        d.short()?;
        for _ in 0..5 {
            d.long()?;
        }
        if d.pos > stop || classes.insert(id, name).is_some() {
            return None;
        }
    }
    Some(classes)
}

impl DwgObject {
    fn first_string(&self) -> Option<String> {
        let (mut b, at) = strings(&self.body, self.handle_start)?;
        string(&mut b, at)
    }
    /// Symbol name of a block, layer, text style or linetype record.
    #[must_use]
    pub fn symbol_name(&self) -> Option<String> {
        if !matches!(self.type_code, 0x31 | 0x33 | 0x35 | 0x39) {
            return None;
        }
        self.first_string()
    }
}

impl DwgDocument {
    fn streams(&self, handle: u64) -> Option<(Bits<'_>, Bits<'_>, Space, u64, CadColor, bool)> {
        let obj = self.objects.get(&handle)?;
        let mut d = obj.data(self.version)?;
        if d.bits(1)? != 0 {
            let n = d.bits(3)? as usize;
            let bytes = usize::try_from(d.little(n)?).ok()?;
            d.pos = d.pos.checked_add(bytes.checked_mul(8)?)?;
        }
        let mode = d.bits(2)?;
        let reactors = d.long()?;
        let dictionary = d.bits(1)? == 0;
        if matches!(self.version, CadVersion::R2013 | CadVersion::R2018) {
            d.bits(1)?;
        }
        let enc = d.short()?;
        let color = if enc & 0x8000 != 0 && enc & 0x4000 == 0 {
            let [_, r, g, b] = (d.long()? as u32).to_be_bytes();
            CadColor::Rgb([r, g, b])
        } else {
            match enc & 511 {
                0 => CadColor::ByBlock,
                256 => CadColor::ByLayer,
                i => CadColor::Index(i as i16),
            }
        };
        if enc & 0x2000 != 0 {
            d.long()?;
        }
        d.number()?;
        let mut style_refs = 0;
        for _ in 0..3 {
            style_refs += usize::from(d.bits(2)? == 3);
        }
        d.bits(8)?;
        if self.version != CadVersion::R2007 {
            style_refs += d.bits(3)?.count_ones() as usize;
        }
        let invisible = d.short()? & 1 != 0;
        d.bits(8)?;

        if d.pos > obj.handle_start {
            return None;
        }
        let mut h = Bits {
            data: &obj.body,
            pos: obj.handle_start,
        };
        let space = match mode {
            0 => Space::Block(h.reference(handle)?),
            1 => Space::Paper,
            2 => Space::Model,
            _ => return None,
        };
        for _ in 0..reactors {
            h.handle()?;
        }
        if dictionary {
            h.handle()?;
        }
        if enc & 0x4000 != 0 {
            h.handle()?;
        }
        let layer = h.reference(handle)?;
        for _ in 0..style_refs {
            h.handle()?;
        }
        if d.pos > obj.handle_start {
            return None;
        }
        Some((d, h, space, layer, color, invisible))
    }

    pub(in crate::formats) fn block_base(&self, handle: u64) -> Option<Point3> {
        let obj = self.objects.get(&handle)?;
        if obj.type_code != 0x31 {
            return None;
        }
        let mut d = obj.data(self.version)?;
        d.long()?;
        d.bits(1)?;
        if matches!(self.version, CadVersion::R2013 | CadVersion::R2018) {
            d.bits(1)?;
        }
        d.short()?;
        d.bits(2)?;
        if d.bits(2)? != 0 {
            return None;
        }
        d.bits(1)?;
        d.long()?;
        d.point()
    }

    /// Definition handles in the order used by decoded insert indices.
    pub fn block_handles(&self) -> impl Iterator<Item = u64> + '_ {
        self.objects.iter().filter_map(|(&key, o)| {
            if o.type_code != 0x31 {
                return None;
            }
            let name = o.symbol_name()?.to_ascii_lowercase();
            (name != "*model_space" && !name.starts_with("*paper_space")).then_some(key)
        })
    }

    fn child(&self, id: u64, parent: u64, ty: u16) -> Option<Bits<'_>> {
        let o = self.objects.get(&id)?;
        if o.type_code != ty {
            return None;
        }
        let (d, _, owner, ..) = self.streams(id)?;
        (owner == Space::Block(parent)).then_some(d)
    }

    /// Raster definitions in the order used by image indices.
    pub fn image_handles(&self) -> impl Iterator<Item = u64> + '_ {
        self.objects.iter().filter_map(|(&key, o)| {
            (self.class_names.get(&o.type_code)?.as_str() == "IMAGEDEF").then_some(key)
        })
    }

    /// Decode geometry, including block references, polyfaces and polylines
    /// with separately stored vertices. Unknown or unreadable records return `None`.
    #[must_use]
    pub fn entity(&self, handle: u64) -> Option<DwgEntity> {
        let obj = self.objects.get(&handle)?;
        let image = self
            .class_names
            .get(&obj.type_code)
            .is_some_and(|n| n == "IMAGE");
        if !image
            && !matches!(
                obj.type_code,
                1 | 7 | 0x10..=0x13 | 0x1b | 0x1d | 0x1f | 0x23 | 0x24 | 0x4d
            )
        {
            return None;
        }
        let (mut d, mut h, space, layer, color, invisible) = self.streams(handle)?;
        let kind = match obj.type_code {
            _ if image => {
                d.long()?;
                let origin = d.point()?;
                let u = d.vector()?;
                let v = d.vector()?;
                let target = h.reference(handle)?;
                let definition = self.image_handles().position(|k| k == target)?;
                CadKind::Image {
                    definition,
                    origin,
                    u,
                    v,
                }
            }
            7 => {
                let position = d.point()?;
                let scale = match d.bits(2)? {
                    0 => {
                        let x = d.raw()?;
                        [x, d.delta(x)?, d.delta(x)?]
                    }
                    1 => [1., d.delta(1.)?, d.delta(1.)?],
                    2 => [d.raw()?; 3],
                    _ => [1.; 3],
                };
                let rotation = d.number()?;
                let normal = d.vector()?;
                let target = h.reference(handle)?;
                let block = self.block_handles().position(|k| k == target)?;
                CadKind::Insert {
                    block,
                    position,
                    scale,
                    rotation,
                    normal,
                }
            }
            0x10 => {
                d.bits(8)?;
                let closed = d.bits(8)? & 1 != 0;
                let n = d.long()?;
                let mut points = Vec::new();
                for _ in 0..n {
                    let mut c = self.child(h.reference(handle)?, handle, 0x0b)?;
                    c.bits(8)?;
                    points.push(c.point()?);
                }
                CadKind::Polyline3d { points, closed }
            }
            0x1d => {
                let nv = usize::from(d.short()?);
                let nf = usize::from(d.short()?);
                if d.long()? != nv + nf {
                    return None;
                }
                let mut vertices = Vec::new();
                let mut faces = Vec::new();
                for _ in 0..nv {
                    let mut c = self.child(h.reference(handle)?, handle, 0x0d)?;
                    c.bits(8)?;
                    vertices.push(c.point()?);
                }
                for _ in 0..nf {
                    let mut c = self.child(h.reference(handle)?, handle, 0x0e)?;
                    let mut f = [0; 4];
                    for (i, v) in f.iter_mut().enumerate() {
                        let idx = (c.short()? as i16).unsigned_abs();
                        if usize::from(idx) > nv || idx == 0 && i < 3 {
                            return None;
                        }
                        *v = u32::from(idx);
                    }
                    faces.push(f);
                }
                CadKind::PolyfaceMesh { vertices, faces }
            }
            _ => d.geometry(obj, self.version)?,
        };
        if d.pos > obj.handle_start {
            return None;
        }
        Some(DwgEntity {
            space,
            layer,
            color,
            invisible,
            kind,
        })
    }
}

impl DwgObject {
    fn data(&self, version: CadVersion) -> Option<Bits<'_>> {
        let mut d = Bits {
            data: &self.body,
            pos: 0,
        };
        if version == CadVersion::R2007 {
            d.short()?;
            d.bits(32)?;
        } else {
            d.object_type()?;
        }
        d.handle()?;
        loop {
            let n = d.short()?;
            if n == 0 {
                break;
            }
            d.handle()?;
            d.pos = d.pos.checked_add(usize::from(n) * 8)?;
        }
        Some(d)
    }
}
/// A paper-space layout in tab order.
#[derive(Debug)]
pub struct DwgLayout {
    /// Displayed tab name.
    pub name: String,
    /// Tab position (one-based).
    pub tab: usize,
    /// Sheet width and height in millimetres.
    pub paper_mm: [f64; 2],
    /// The corresponding block table record.
    pub block: u64,
    /// Whether the owning block is the current paper space.
    pub active: bool,
    /// Drawing units per paper millimetre.
    pub scale: f64,
}

impl DwgDocument {
    /// Paper-space sheets, excluding the model tab.
    #[must_use]
    pub fn layouts(&self) -> Vec<DwgLayout> {
        let mut found: Vec<_> = self
            .objects
            .iter()
            .filter_map(|(&id, o)| {
                if o.type_code != 0x52 && self.class_names.get(&o.type_code)?.as_str() != "LAYOUT" {
                    return None;
                }
                let mut d = o.data(self.version)?;
                let reactors = d.long()?;
                let dictionary = d.bits(1)? == 0;
                if matches!(self.version, CadVersion::R2013 | CadVersion::R2018) {
                    d.bits(1)?;
                }
                let (mut names, end) = strings(&o.body, o.handle_start)?;
                for _ in 0..4 {
                    string(&mut names, end)?;
                }
                let name = string(&mut names, end)?;
                d.short()?;
                for _ in 0..4 {
                    d.number()?;
                }
                let mut paper_mm = [d.number()?, d.number()?];
                d.number()?;
                d.number()?;
                let units = d.short()?;
                if d.short()? % 2 == 1 {
                    paper_mm.swap(0, 1);
                }
                d.short()?;
                for _ in 0..6 {
                    d.number()?;
                }
                d.short()?;
                for _ in 0..3 {
                    d.number()?;
                }
                for _ in 0..3 {
                    d.short()?;
                }
                let tab = d.long()?;
                if tab == 0 {
                    return None;
                }
                d.short()?;
                d.point()?;
                let min = d.raw()?;
                let bottom = d.raw()?;
                let max = d.raw()?;
                let top = d.raw()?;
                // Plot dimensions are stored in millimetres even for an
                // inch plot. An unconfigured printer can leave both zero.
                if paper_mm == [0.; 2] {
                    let mm = if units == 0 { 25.4 } else { 1. };
                    paper_mm = [(max - min) * mm, (top - bottom) * mm];
                }
                if !paper_mm.iter().all(|&v| v.is_finite() && v > 0.) {
                    return None;
                }
                let scale = if units == 0 || ((max - min) * 25.4 - paper_mm[0]).abs() < 0.1 {
                    1. / 25.4
                } else {
                    1.
                };
                let mut refs = Bits {
                    data: &o.body,
                    pos: o.handle_start,
                };
                refs.handle()?;
                for _ in 0..reactors {
                    refs.handle()?;
                }
                if dictionary {
                    refs.handle()?;
                }
                refs.handle()?;
                refs.handle()?;
                let block = refs.reference(id)?;
                let active = self
                    .objects
                    .get(&block)?
                    .symbol_name()?
                    .eq_ignore_ascii_case("*Paper_Space");
                Some(DwgLayout {
                    name,
                    tab,
                    paper_mm,
                    block,
                    active,
                    scale,
                })
            })
            .collect();
        found.sort_by_key(|l| l.tab);
        found
    }
}
