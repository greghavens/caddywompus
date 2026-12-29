//! DXF text output of a drawing database ([`CadDatabase`]).
//!
//! The writer produces a complete drawing for the release asked (2007 and later share the
//! text layout): the header with the values the database carries, the symbol tables (one
//! viewport `*Active`, linetypes `ByBlock`, `ByLayer`, `Continuous` and any the layers
//! name, the layers, text style `Standard`, application `ACAD`, dimension style
//! `Standard`), the model and paper space blocks with their layouts, the block
//! definitions, the model-space entities and the object dictionaries a reader expects.
//! Every object gets a handle; owners are recorded both ways. Reals are written with up to
//! 16 decimal places, trailing zeros dropped.

use std::fmt::Write as _;

use cw_drawing::dxf::DEGREES_PER_RADIAN;
use cw_math::{Point3, Vector3};

use super::cad::{
    CadBlock, CadColor, CadDatabase, CadEntity, CadKind, CadVersion, DEFAULT_MATERIAL,
    DEFAULT_MATERIALS, DEFAULT_VARIABLE_COUNT, DEFAULT_VISUAL_STYLES, LwVertex,
    STANDARD_MLEADER_STYLE, SplineFit, StyleColor, StyleValue, VisualStyleDef, classes_of,
    default_scales, default_variables, standard_table_style,
};
use super::dxf_nurbs::Curve;
use super::dxf_spline::{FitData, SplineGroups, closure, read_spline, spline_out};
use super::view_styles::{ViewLine, ViewText, detail_view_style, section_view_style};
use super::visual_styles::{PROPERTIES_2010, RECORDED_PROPERTIES};

/// The precision the reference's 2D export writes its files at: `dxfOut` with 16 places.
const FILE_PRECISION: i32 = 16;

/// A real as the writer prints it: the reference's real formatter at the file precision
/// (see [`cw_drawing::dxf_real::format`]); non-finite values, which the database never
/// holds, print as 0.
#[must_use]
pub fn real(v: f64) -> String {
    if !v.is_finite() {
        return "0.0".into();
    }
    cw_drawing::dxf_real::format(v, FILE_PRECISION)
}

/// Text output with the pair layout and the handle counter.
struct Out {
    s: String,
    /// Entities being written are in paper space.
    paper: bool,
}

impl Out {
    fn pair(&mut self, code: i32, value: impl std::fmt::Display) {
        let value = value.to_string();
        let _ = write!(
            self.s,
            "{code:>3}\r\n{}\r\n",
            cw_drawing::dxf::escape_text(&value)
        );
    }

    fn real(&mut self, code: i32, v: f64) {
        self.pair(code, real(v));
    }

    fn point(&mut self, code: i32, p: Point3) {
        self.real(code, p.x);
        self.real(code + 10, p.y);
        self.real(code + 20, p.z);
    }

    fn vector(&mut self, code: i32, v: Vector3) {
        self.real(code, v.x);
        self.real(code + 10, v.y);
        self.real(code + 20, v.z);
    }

    fn handle(&mut self, code: i32, h: u64) {
        self.pair(code, format!("{h:X}"));
    }

    fn normal(&mut self, n: Vector3) {
        if (n.x, n.y, n.z) != (0.0, 0.0, 1.0) {
            self.vector(210, n);
        }
    }
}

/// The handles of the fixed objects.
struct Fixed {
    block_records: u64,
    layers: u64,
    styles: u64,
    linetypes: u64,
    views: u64,
    ucs: u64,
    vports: u64,
    appids: u64,
    dimstyles: u64,
    model_record: u64,
    paper_record: u64,
    model_block: u64,
    model_endblk: u64,
    paper_block: u64,
    paper_endblk: u64,
    vport_active: u64,
    lt_byblock: u64,
    lt_bylayer: u64,
    lt_continuous: u64,
    style_standard: u64,
    appid_acad: u64,
    dimstyle_standard: u64,
    /// The annotative copies of the dimension style and text style "Standard", and the
    /// application their annotative marks belong to.
    dimstyle_annotative: u64,
    style_annotative: u64,
    appid_annotative: u64,
    root_dict: u64,
    group_dict: u64,
    layout_dict: u64,
    plotstyle_dict: u64,
    plotstyle_normal: u64,
    model_layout: u64,
    paper_layout: u64,
    color_dict: u64,
    material_dict: u64,
    mleaderstyle_dict: u64,
    mlinestyle_dict: u64,
    detailviewstyle_dict: u64,
    sectionviewstyle_dict: u64,
    detailviewstyle: u64,
    sectionviewstyle: u64,
    plotsettings_dict: u64,
    scalelist_dict: u64,
    tablestyle_dict: u64,
    visualstyle_dict: u64,
    variable_dict: u64,
    mlinestyle: u64,
    tablestyle: u64,
    mleaderstyle: u64,
    /// The materials, in [`DEFAULT_MATERIALS`] order.
    materials: Vec<u64>,
    /// The visual styles, in [`DEFAULT_VISUAL_STYLES`] order.
    visual_styles: Vec<u64>,
    /// The annotation scales, in [`default_scales`] order.
    scales: Vec<u64>,
    /// The drawing variables, in [`default_variables`] order.
    variables: Vec<u64>,
}

struct Handles {
    next: u64,
}

/// The raster-image objects of a drawing with images: the image dictionary, the raster
/// variables, one definition per [`CadDatabase::images`] entry, and each placed image as
/// (definition index, entity handle, reactor handle).
/// The handles of a layout (in [`CadDatabase::layouts`] order): its block record, BLOCK
/// and ENDBLK, its layout object, and the name of its block (`*Paper_Space` for the active
/// layout, `*Paper_Space0`, `*Paper_Space1`... for the others in tab order).
struct LayoutH {
    record: u64,
    begin: u64,
    end: u64,
    layout: u64,
    block: String,
    active: bool,
}

struct ImageHandles {
    dict: u64,
    vars: u64,
    defs: Vec<u64>,
    placed: Vec<(usize, u64, u64)>,
}

impl Handles {
    fn take(&mut self) -> u64 {
        let h = self.next;
        self.next += 1;
        h
    }
}

/// Writes a database as DXF text.
#[must_use]
pub fn write_dxf(db: &CadDatabase, version: CadVersion) -> String {
    let mut h = Handles { next: 1 };
    let f = Fixed {
        block_records: h.take(),
        layers: h.take(),
        styles: h.take(),
        linetypes: h.take(),
        views: h.take(),
        ucs: h.take(),
        vports: h.take(),
        appids: h.take(),
        dimstyles: h.take(),
        model_record: h.take(),
        paper_record: h.take(),
        model_block: h.take(),
        model_endblk: h.take(),
        paper_block: h.take(),
        paper_endblk: h.take(),
        vport_active: h.take(),
        lt_byblock: h.take(),
        lt_bylayer: h.take(),
        lt_continuous: h.take(),
        style_standard: h.take(),
        appid_acad: h.take(),
        dimstyle_standard: h.take(),
        dimstyle_annotative: h.take(),
        style_annotative: h.take(),
        appid_annotative: h.take(),
        root_dict: h.take(),
        group_dict: h.take(),
        layout_dict: h.take(),
        plotstyle_dict: h.take(),
        plotstyle_normal: h.take(),
        model_layout: h.take(),
        paper_layout: h.take(),
        color_dict: h.take(),
        material_dict: h.take(),
        mleaderstyle_dict: h.take(),
        mlinestyle_dict: h.take(),
        plotsettings_dict: h.take(),
        scalelist_dict: h.take(),
        tablestyle_dict: h.take(),
        visualstyle_dict: h.take(),
        variable_dict: h.take(),
        mlinestyle: h.take(),
        tablestyle: h.take(),
        mleaderstyle: h.take(),
        detailviewstyle_dict: h.take(),
        sectionviewstyle_dict: h.take(),
        detailviewstyle: h.take(),
        sectionviewstyle: h.take(),
        materials: DEFAULT_MATERIALS.iter().map(|_| h.take()).collect(),
        visual_styles: DEFAULT_VISUAL_STYLES.iter().map(|_| h.take()).collect(),
        scales: default_scales(db.measurement != 0)
            .iter()
            .map(|_| h.take())
            .collect(),
        variables: (0..DEFAULT_VARIABLE_COUNT).map(|_| h.take()).collect(),
    };
    let extra_lt: Vec<(String, u64)> = db
        .extra_linetypes()
        .into_iter()
        .map(|n| (n, h.take()))
        .collect();
    let layer_handles: Vec<u64> = db.layers.iter().map(|_| h.take()).collect();
    // Per block: record, BLOCK, ENDBLK.
    let block_handles: Vec<(u64, u64, u64)> = db
        .blocks
        .iter()
        .map(|_| (h.take(), h.take(), h.take()))
        .collect();
    let mut numbered = 0;
    let layouts: Vec<LayoutH> = (0..db.layouts.len())
        .map(|i| {
            if i == db.active_layout {
                LayoutH {
                    record: f.paper_record,
                    begin: f.paper_block,
                    end: f.paper_endblk,
                    layout: f.paper_layout,
                    block: "*Paper_Space".into(),
                    active: true,
                }
            } else {
                numbered += 1;
                LayoutH {
                    record: h.take(),
                    begin: h.take(),
                    end: h.take(),
                    layout: h.take(),
                    block: format!("*Paper_Space{}", numbered - 1),
                    active: false,
                }
            }
        })
        .collect();
    let images = db.has_images().then(|| ImageHandles {
        dict: h.take(),
        vars: h.take(),
        defs: db.images.iter().map(|_| h.take()).collect(),
        placed: Vec::new(),
    });
    // Entities are numbered as they are written; reserve the range now so the handle
    // seed is known for the header.
    let mut ent = Handles { next: h.next };
    let block_entities: Vec<Vec<u64>> = db
        .blocks
        .iter()
        .map(|b| {
            b.entities
                .iter()
                .map(|e| take_entity(&mut ent, e))
                .collect()
        })
        .collect();
    let model_entities: Vec<u64> = db
        .entities
        .iter()
        .map(|e| take_entity(&mut ent, e))
        .collect();
    let layout_entities: Vec<Vec<u64>> = db
        .layouts
        .iter()
        .map(|l| {
            l.entities
                .iter()
                .map(|e| take_entity(&mut ent, e))
                .collect()
        })
        .collect();
    let seed = ent.next;
    let images = images.map(|mut im| {
        let all = db
            .blocks
            .iter()
            .zip(&block_entities)
            .flat_map(|(b, hs)| b.entities.iter().zip(hs))
            .chain(db.entities.iter().zip(&model_entities))
            .chain(
                db.layouts
                    .iter()
                    .zip(&layout_entities)
                    .flat_map(|(l, hs)| l.entities.iter().zip(hs)),
            );
        for (e, &eh) in all {
            if let CadKind::Image { definition, .. } = e.kind {
                im.placed.push((definition, eh, eh + 1));
            }
        }
        im
    });
    let defs: &[u64] = images.as_ref().map_or(&[], |im| &im.defs);

    let mut o = Out {
        s: String::new(),
        paper: false,
    };
    header(&mut o, db, version, seed, f.materials[1]);
    classes(&mut o, db);
    tables(
        &mut o,
        db,
        &f,
        &extra_lt,
        &layer_handles,
        &block_handles,
        &layouts,
    );
    o.pair(0, "SECTION");
    o.pair(2, "BLOCKS");
    block_frame(
        &mut o,
        f.model_block,
        f.model_endblk,
        f.model_record,
        "*Model_Space",
        true,
    );
    block_frame(
        &mut o,
        f.paper_block,
        f.paper_endblk,
        f.paper_record,
        "*Paper_Space",
        false,
    );
    // The layouts other than the active one: their entities are in their blocks.
    for ((l, lh), hs) in db.layouts.iter().zip(&layouts).zip(&layout_entities) {
        if lh.active {
            continue;
        }
        o.pair(0, "BLOCK");
        o.handle(5, lh.begin);
        o.handle(330, lh.record);
        o.pair(100, "AcDbEntity");
        o.pair(67, 1);
        o.pair(8, "0");
        o.pair(100, "AcDbBlockBegin");
        o.pair(2, &lh.block);
        o.pair(70, 0);
        o.point(10, Point3::new(0.0, 0.0, 0.0));
        o.pair(3, &lh.block);
        o.pair(1, "");
        o.paper = true;
        for (e, &eh) in l.entities.iter().zip(hs) {
            entity(&mut o, db, e, eh, lh.record, defs);
        }
        o.paper = false;
        o.pair(0, "ENDBLK");
        o.handle(5, lh.end);
        o.handle(330, lh.record);
        o.pair(100, "AcDbEntity");
        o.pair(67, 1);
        o.pair(8, "0");
        o.pair(100, "AcDbBlockEnd");
    }
    for (i, b) in db.blocks.iter().enumerate() {
        let (rec, begin, end) = block_handles[i];
        o.pair(0, "BLOCK");
        o.handle(5, begin);
        o.handle(330, rec);
        o.pair(100, "AcDbEntity");
        o.pair(8, "0");
        o.pair(100, "AcDbBlockBegin");
        o.pair(2, &b.name);
        o.pair(70, 0);
        o.point(10, b.base);
        o.pair(3, &b.name);
        o.pair(1, "");
        for (e, &eh) in b.entities.iter().zip(&block_entities[i]) {
            entity(&mut o, db, e, eh, rec, defs);
        }
        o.pair(0, "ENDBLK");
        o.handle(5, end);
        o.handle(330, rec);
        o.pair(100, "AcDbEntity");
        o.pair(8, "0");
        o.pair(100, "AcDbBlockEnd");
    }
    o.pair(0, "ENDSEC");
    o.pair(0, "SECTION");
    o.pair(2, "ENTITIES");
    for (e, &eh) in db.entities.iter().zip(&model_entities) {
        entity(&mut o, db, e, eh, f.model_record, defs);
    }
    // The active layout's entities are in paper space.
    if let Some((l, hs)) = db
        .layouts
        .get(db.active_layout)
        .zip(layout_entities.get(db.active_layout))
    {
        o.paper = true;
        for (e, &eh) in l.entities.iter().zip(hs) {
            entity(&mut o, db, e, eh, f.paper_record, defs);
        }
        o.paper = false;
    }
    o.pair(0, "ENDSEC");
    objects(&mut o, &f, db, version, images.as_ref(), &layouts);
    o.pair(0, "EOF");
    o.s
}

/// Reserves the handles an entity needs: one, plus its vertices and end marker for the
/// polyline kinds. Returns the first.
fn take_entity(h: &mut Handles, e: &CadEntity) -> u64 {
    let first = h.take();
    let extra = match &e.kind {
        CadKind::Polyline3d { points, .. } => points.len() + 1,
        CadKind::PolyfaceMesh { vertices, faces } => vertices.len() + faces.len() + 1,
        // The image's definition reactor.
        CadKind::Image { .. } => 1,
        _ => 0,
    };
    h.next += extra as u64;
    first
}

fn header(o: &mut Out, db: &CadDatabase, version: CadVersion, seed: u64, material: u64) {
    let (min, max) = extents(db);
    o.pair(0, "SECTION");
    o.pair(2, "HEADER");
    o.pair(9, "$ACADVER");
    o.pair(1, version.acadver());
    o.pair(9, "$ACADMAINTVER");
    // The release's maintenance number: a 32-bit value for 2018, 16-bit before.
    match version {
        CadVersion::R2018 => o.pair(90, 421),
        CadVersion::R2013 => o.pair(70, 125),
        CadVersion::R2010 => o.pair(70, 226),
        CadVersion::R2007 => o.pair(70, 50),
    }
    o.pair(9, "$DWGCODEPAGE");
    o.pair(3, "ANSI_1252");
    o.pair(9, "$INSBASE");
    o.point(10, Point3::new(0.0, 0.0, 0.0));
    o.pair(9, "$EXTMIN");
    o.point(10, min);
    o.pair(9, "$EXTMAX");
    o.point(10, max);
    o.pair(9, "$LIMMIN");
    o.real(10, 0.0);
    o.real(20, 0.0);
    o.pair(9, "$LIMMAX");
    o.real(10, 420.0);
    o.real(20, 297.0);
    // A drawing with sheets opens on its active sheet.
    if let Some(l) = db.layouts.get(db.active_layout) {
        o.pair(9, "$TILEMODE");
        o.pair(70, 0);
        o.pair(9, "$PLIMMIN");
        o.real(10, 0.0);
        o.real(20, 0.0);
        o.pair(9, "$PLIMMAX");
        o.real(10, l.paper[0]);
        o.real(20, l.paper[1]);
    }
    o.pair(9, "$LUNITS");
    o.pair(70, 2);
    o.pair(9, "$LUPREC");
    o.pair(70, 4);
    o.pair(9, "$CLAYER");
    o.pair(8, "0");
    o.pair(9, "$CELTYPE");
    o.pair(6, "ByLayer");
    if db.ltscale != 1.0 {
        o.pair(9, "$LTSCALE");
        o.real(40, db.ltscale);
    }
    o.pair(9, "$TEXTSTYLE");
    o.pair(7, "Standard");
    o.pair(9, "$DIMSTYLE");
    o.pair(2, "Standard");
    o.pair(9, "$CMATERIAL");
    o.handle(347, material);
    o.pair(9, "$SURFU");
    o.pair(70, db.surfu);
    o.pair(9, "$SURFV");
    o.pair(70, db.surfv);
    o.pair(9, "$MEASUREMENT");
    o.pair(70, db.measurement);
    o.pair(9, "$INSUNITS");
    o.pair(70, db.insunits);
    o.pair(9, "$HANDSEED");
    o.pair(5, format!("{seed:X}"));
    o.pair(0, "ENDSEC");
}

/// The extents of the model-space entities' defining points (control points and
/// vertices; circles and arcs by their bounding squares), or the origin when empty.
fn extents(db: &CadDatabase) -> (Point3, Point3) {
    let mut pts: Vec<Point3> = Vec::new();
    for e in &db.entities {
        match &e.kind {
            CadKind::Line { start, end } => pts.extend([*start, *end]),
            CadKind::Circle {
                center,
                radius,
                normal,
            }
            | CadKind::Arc {
                center,
                radius,
                normal,
                ..
            } => {
                let c = super::cad::from_ocs(*center, *normal);
                let (ax, ay, _) = super::cad::ocs_axes(*normal);
                for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                    let v = ax * (sx * radius) + ay * (sy * radius);
                    pts.push(Point3::new(c.x + v.x, c.y + v.y, c.z + v.z));
                }
            }
            CadKind::Ellipse {
                center,
                major_axis,
                normal,
                ratio,
                ..
            } => {
                let minor = normal.cross(*major_axis) * *ratio;
                for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                    let v = *major_axis * sx + minor * sy;
                    pts.push(Point3::new(center.x + v.x, center.y + v.y, center.z + v.z));
                }
            }
            CadKind::Spline { control_points, .. } => pts.extend(control_points.iter().copied()),
            CadKind::LwPolyline {
                vertices,
                elevation,
                normal,
                ..
            } => pts.extend(
                vertices
                    .iter()
                    .map(|v| super::cad::from_ocs(Point3::new(v.x, v.y, *elevation), *normal)),
            ),
            CadKind::Polyline3d { points, .. } => pts.extend(points.iter().copied()),
            CadKind::PolyfaceMesh { vertices, .. } => pts.extend(vertices.iter().copied()),
            CadKind::Point(p) => pts.push(*p),
            CadKind::Insert {
                position, normal, ..
            } => {
                pts.push(super::cad::from_ocs(*position, *normal));
            }
            CadKind::Text { position, .. } => pts.push(*position),
            CadKind::Solid { corners } => pts.extend(corners.iter().copied()),
            CadKind::Image {
                definition,
                origin,
                u,
                v,
            } => {
                let [w, h] = db.images.get(*definition).map_or([0.0, 0.0], |d| d.size);
                let (u, v) = (*u * w, *v * h);
                pts.extend([*origin, *origin + u, *origin + v, *origin + u + v]);
            }
        }
    }
    let Some(first) = pts.first().copied() else {
        return (Point3::new(0.0, 0.0, 0.0), Point3::new(0.0, 0.0, 0.0));
    };
    pts.iter().fold((first, first), |(lo, hi), p| {
        (
            Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
            Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
        )
    })
}

fn table_start(o: &mut Out, name: &str, handle: u64, count: usize) {
    o.pair(0, "TABLE");
    o.pair(2, name);
    o.handle(5, handle);
    o.pair(330, 0);
    o.pair(100, "AcDbSymbolTable");
    o.pair(70, count);
}

/// The extended data that marks a style annotative: the item "AnnotativeData" and, in
/// braces, two 16-bit integers 1 (the data version and the annotative flag).
fn annotative_xdata(o: &mut Out) {
    o.pair(1001, "AcadAnnotative");
    o.pair(1000, "AnnotativeData");
    o.pair(1002, "{");
    o.pair(1070, 1);
    o.pair(1070, 1);
    o.pair(1002, "}");
}

fn record_start(o: &mut Out, kind: &str, handle: u64, owner: u64, subclass: &str) {
    o.pair(0, kind);
    o.handle(if kind == "DIMSTYLE" { 105 } else { 5 }, handle);
    o.handle(330, owner);
    o.pair(100, "AcDbSymbolTableRecord");
    o.pair(100, subclass);
}

fn tables(
    o: &mut Out,
    db: &CadDatabase,
    f: &Fixed,
    extra_lt: &[(String, u64)],
    layer_handles: &[u64],
    block_handles: &[(u64, u64, u64)],
    layouts: &[LayoutH],
) {
    o.pair(0, "SECTION");
    o.pair(2, "TABLES");

    table_start(o, "VPORT", f.vports, 1);
    record_start(
        o,
        "VPORT",
        f.vport_active,
        f.vports,
        "AcDbViewportTableRecord",
    );
    o.pair(2, "*Active");
    o.pair(70, 0);
    o.real(10, 0.0);
    o.real(20, 0.0);
    o.real(11, 1.0);
    o.real(21, 1.0);
    o.real(12, 0.0);
    o.real(22, 0.0);
    o.real(13, 0.0);
    o.real(23, 0.0);
    o.real(14, 0.5);
    o.real(24, 0.5);
    o.real(15, 0.5);
    o.real(25, 0.5);
    o.vector(16, Vector3::new(0.0, 0.0, 1.0));
    o.point(17, Point3::new(0.0, 0.0, 0.0));
    o.real(40, 10.0);
    o.real(41, 1.0);
    o.real(42, 50.0);
    o.real(43, 0.0);
    o.real(44, 0.0);
    o.real(50, 0.0);
    o.real(51, 0.0);
    o.pair(71, 0);
    o.pair(72, 1000);
    o.pair(73, 1);
    o.pair(74, 3);
    o.pair(75, 0);
    o.pair(76, 0);
    o.pair(77, 0);
    o.pair(78, 0);
    o.pair(0, "ENDTAB");

    table_start(o, "LTYPE", f.linetypes, 3 + extra_lt.len());
    let lt = |o: &mut Out, h: u64, name: &str, desc: &str| {
        record_start(o, "LTYPE", h, f.linetypes, "AcDbLinetypeTableRecord");
        o.pair(2, name);
        o.pair(70, 0);
        o.pair(3, desc);
        o.pair(72, 65);
        o.pair(73, 0);
        o.real(40, 0.0);
    };
    lt(o, f.lt_byblock, "ByBlock", "");
    lt(o, f.lt_bylayer, "ByLayer", "");
    lt(o, f.lt_continuous, "Continuous", "Solid line");
    for (name, h) in extra_lt {
        match db.linetype_def(name) {
            Some(def) => {
                record_start(o, "LTYPE", *h, f.linetypes, "AcDbLinetypeTableRecord");
                o.pair(2, name);
                o.pair(70, 0);
                o.pair(3, &def.description);
                o.pair(72, 65);
                o.pair(73, def.pattern.len());
                o.real(40, def.pattern.iter().map(|d| d.abs()).sum());
                for d in &def.pattern {
                    o.real(49, *d);
                    o.pair(74, 0);
                }
            }
            None => lt(o, *h, name, ""),
        }
    }
    o.pair(0, "ENDTAB");

    table_start(o, "LAYER", f.layers, db.layers.len());
    for (l, &lh) in db.layers.iter().zip(layer_handles) {
        record_start(o, "LAYER", lh, f.layers, "AcDbLayerTableRecord");
        o.pair(2, &l.name);
        o.pair(70, i32::from(l.frozen));
        let c = l.color.clamp(1, 255);
        o.pair(62, if l.on { c } else { -c });
        if let Some([r, g, b]) = l.true_color {
            o.pair(
                420,
                (u32::from(r) << 16) | (u32::from(g) << 8) | u32::from(b),
            );
        }
        o.pair(6, &l.linetype);
        if !l.plot {
            o.pair(290, 0);
        }
        o.pair(370, l.line_weight);
        o.handle(390, f.plotstyle_normal);
    }
    o.pair(0, "ENDTAB");

    let text_height = if db.measurement != 0 { 2.5 } else { 0.2 };
    table_start(o, "STYLE", f.styles, 2);
    for (h, name) in [
        (f.style_standard, "Standard"),
        (f.style_annotative, "Annotative"),
    ] {
        record_start(o, "STYLE", h, f.styles, "AcDbTextStyleTableRecord");
        o.pair(2, name);
        o.pair(70, 0);
        o.real(40, 0.0);
        o.real(41, 1.0);
        o.real(50, 0.0);
        o.pair(71, 0);
        o.real(42, text_height);
        o.pair(3, &db.text_font);
        o.pair(4, "");
        if h == f.style_annotative {
            annotative_xdata(o);
        }
    }
    o.pair(0, "ENDTAB");

    table_start(o, "VIEW", f.views, 0);
    o.pair(0, "ENDTAB");
    table_start(o, "UCS", f.ucs, 0);
    o.pair(0, "ENDTAB");

    table_start(o, "APPID", f.appids, 2);
    for (h, name) in [
        (f.appid_acad, "ACAD"),
        (f.appid_annotative, "AcadAnnotative"),
    ] {
        record_start(o, "APPID", h, f.appids, "AcDbRegAppTableRecord");
        o.pair(2, name);
        o.pair(70, 0);
    }
    o.pair(0, "ENDTAB");

    table_start(o, "DIMSTYLE", f.dimstyles, 2);
    o.pair(100, "AcDbDimStyleTable");
    o.pair(71, 2);
    o.handle(340, f.dimstyle_standard);
    o.handle(340, f.dimstyle_annotative);
    for (h, name) in [
        (f.dimstyle_standard, "Standard"),
        (f.dimstyle_annotative, "Annotative"),
    ] {
        record_start(o, "DIMSTYLE", h, f.dimstyles, "AcDbDimStyleTableRecord");
        o.pair(2, name);
        o.pair(70, 0);
        o.handle(340, f.style_standard);
        if h == f.dimstyle_annotative {
            annotative_xdata(o);
        }
    }
    o.pair(0, "ENDTAB");

    let extra_paper: Vec<&LayoutH> = layouts.iter().filter(|l| !l.active).collect();
    table_start(
        o,
        "BLOCK_RECORD",
        f.block_records,
        2 + extra_paper.len() + db.blocks.len(),
    );
    let rec = |o: &mut Out, h: u64, name: &str, layout: u64| {
        record_start(
            o,
            "BLOCK_RECORD",
            h,
            f.block_records,
            "AcDbBlockTableRecord",
        );
        o.pair(2, name);
        if layout != 0 {
            o.handle(340, layout);
        }
        o.pair(70, 0);
        o.pair(280, 1);
        o.pair(281, 0);
    };
    rec(o, f.model_record, "*Model_Space", f.model_layout);
    rec(o, f.paper_record, "*Paper_Space", f.paper_layout);
    for l in &extra_paper {
        rec(o, l.record, &l.block, l.layout);
    }
    for (b, &(rh, _, _)) in db.blocks.iter().zip(block_handles) {
        rec(o, rh, &b.name, 0);
    }
    o.pair(0, "ENDTAB");
    o.pair(0, "ENDSEC");
}

fn block_frame(o: &mut Out, begin: u64, end: u64, rec: u64, name: &str, model: bool) {
    o.pair(0, "BLOCK");
    o.handle(5, begin);
    o.handle(330, rec);
    o.pair(100, "AcDbEntity");
    if !model {
        o.pair(67, 1);
    }
    o.pair(8, "0");
    o.pair(100, "AcDbBlockBegin");
    o.pair(2, name);
    o.pair(70, 0);
    o.point(10, Point3::new(0.0, 0.0, 0.0));
    o.pair(3, name);
    o.pair(1, "");
    o.pair(0, "ENDBLK");
    o.handle(5, end);
    o.handle(330, rec);
    o.pair(100, "AcDbEntity");
    if !model {
        o.pair(67, 1);
    }
    o.pair(8, "0");
    o.pair(100, "AcDbBlockEnd");
}

fn entity_head(o: &mut Out, db: &CadDatabase, kind: &str, h: u64, owner: u64, e: &CadEntity) {
    o.pair(0, kind);
    o.handle(5, h);
    o.handle(330, owner);
    o.pair(100, "AcDbEntity");
    if o.paper {
        o.pair(67, 1);
    }
    let layer = db.layers.get(e.layer).map_or("0", |l| l.name.as_str());
    o.pair(8, layer);
    if let Some(lt) = &e.linetype {
        o.pair(6, lt);
    }
    match e.color {
        CadColor::ByLayer => {}
        CadColor::ByBlock => o.pair(62, 0),
        CadColor::Index(i) => o.pair(62, i),
        CadColor::Rgb([r, g, b]) => {
            o.pair(
                420,
                (u32::from(r) << 16) | (u32::from(g) << 8) | u32::from(b),
            );
        }
    }
    if let Some(w) = e.line_weight {
        o.pair(370, w);
    }
    if e.linetype_scale != 1.0 {
        o.real(48, e.linetype_scale);
    }
    if e.invisible {
        o.pair(60, 1);
    }
}

/// Writes one entity with handle `h` (and the handles after it its parts take); `defs`
/// are the handles of the image definitions.
fn entity(o: &mut Out, db: &CadDatabase, e: &CadEntity, h: u64, owner: u64, defs: &[u64]) {
    match &e.kind {
        CadKind::Text {
            position,
            height,
            rotation,
            text,
            halign,
            align,
        } => {
            entity_head(o, db, "TEXT", h, owner, e);
            o.pair(100, "AcDbText");
            o.point(10, *position);
            o.real(40, *height);
            o.pair(1, text);
            if *rotation != 0.0 {
                o.real(50, rotation * DEGREES_PER_RADIAN);
            }
            o.pair(7, "Standard");
            if *halign != 0 {
                o.pair(72, halign);
                o.point(11, *align);
            }
            o.pair(100, "AcDbText");
        }
        CadKind::Solid { corners } => {
            entity_head(o, db, "SOLID", h, owner, e);
            o.pair(100, "AcDbTrace");
            for (k, c) in corners.iter().enumerate() {
                o.point(10 + k as i32, *c);
            }
        }
        CadKind::Image {
            definition,
            origin,
            u,
            v,
        } => {
            let size = db.images.get(*definition).map_or([1.0, 1.0], |d| d.size);
            entity_head(o, db, "IMAGE", h, owner, e);
            o.pair(100, "AcDbRasterImage");
            o.pair(90, 0);
            o.point(10, *origin);
            o.vector(11, *u);
            o.vector(12, *v);
            o.real(13, size[0]);
            o.real(23, size[1]);
            o.handle(340, defs.get(*definition).copied().unwrap_or(0));
            o.pair(70, 7);
            o.pair(280, 0);
            o.pair(281, 50);
            o.pair(282, 50);
            o.pair(283, 0);
            o.handle(360, h + 1);
            o.pair(71, 1);
            o.pair(91, 2);
            o.real(14, -0.5);
            o.real(24, -0.5);
            o.real(14, size[0] - 0.5);
            o.real(24, size[1] - 0.5);
        }
        CadKind::Line { start, end } => {
            entity_head(o, db, "LINE", h, owner, e);
            o.pair(100, "AcDbLine");
            o.point(10, *start);
            o.point(11, *end);
        }
        CadKind::Circle {
            center,
            radius,
            normal,
        } => {
            entity_head(o, db, "CIRCLE", h, owner, e);
            o.pair(100, "AcDbCircle");
            o.point(10, *center);
            o.real(40, *radius);
            o.normal(*normal);
        }
        CadKind::Arc {
            center,
            radius,
            start_angle,
            end_angle,
            normal,
        } => {
            entity_head(o, db, "ARC", h, owner, e);
            o.pair(100, "AcDbCircle");
            o.point(10, *center);
            o.real(40, *radius);
            o.normal(*normal);
            o.pair(100, "AcDbArc");
            o.real(50, start_angle * DEGREES_PER_RADIAN);
            o.real(51, end_angle * DEGREES_PER_RADIAN);
        }
        CadKind::Ellipse {
            center,
            major_axis,
            normal,
            ratio,
            start,
            end,
        } => {
            entity_head(o, db, "ELLIPSE", h, owner, e);
            o.pair(100, "AcDbEllipse");
            o.point(10, *center);
            o.vector(11, *major_axis);
            o.vector(210, *normal);
            o.real(40, *ratio);
            o.real(41, *start);
            o.real(42, *end);
        }
        CadKind::Spline {
            degree,
            knots,
            control_points,
            weighted_points,
            weights,
            rational,
            knot_tolerance,
            periodic,
            fit,
            control_hull,
            ..
        } => {
            entity_head(o, db, "SPLINE", h, owner, e);
            o.pair(100, "AcDbSpline");
            let curve = spline_curve(
                *degree,
                knots,
                control_points,
                weighted_points,
                weights,
                *rational,
                *knot_tolerance,
                *periodic,
            );
            let fit = fit.as_ref().map(|f| FitData {
                points: f.points.iter().map(|q| [q.x, q.y, q.z]).collect(),
                start_tangent: [f.start_tangent.x, f.start_tangent.y, f.start_tangent.z],
                end_tangent: [f.end_tangent.x, f.end_tangent.y, f.end_tangent.z],
                tolerance: f.tolerance,
                parameterization: f.parameterization,
            });
            let out = spline_out(&curve, fit.as_ref(), *control_hull);
            let v = |q: [f64; 3]| Vector3::new(q[0], q[1], q[2]);
            let pt = |q: [f64; 3]| Point3::new(q[0], q[1], q[2]);
            if let Some(n) = out.normal {
                o.vector(210, v(n));
            }
            o.pair(70, out.flags);
            o.pair(71, out.degree);
            o.pair(72, out.knots.len());
            o.pair(73, out.control_points.len());
            o.pair(74, out.fit.as_ref().map_or(0, |f| f.points.len()));
            o.real(42, out.knot_tolerance);
            o.real(43, out.control_point_tolerance);
            if let Some(f) = &out.fit {
                o.real(44, f.tolerance);
                if let Some(t) = f.start_tangent {
                    o.vector(12, v(t));
                }
                if let Some(t) = f.end_tangent {
                    o.vector(13, v(t));
                }
            }
            for k in &out.knots {
                o.real(40, *k);
            }
            for (i, q) in out.control_points.iter().enumerate() {
                o.point(10, pt(*q));
                if let Some(w) = out.weights.get(i) {
                    o.real(41, *w);
                }
            }
            if let Some(f) = &out.fit {
                for q in &f.points {
                    o.point(11, pt(*q));
                }
            }
        }
        CadKind::LwPolyline {
            vertices,
            elevation,
            normal,
            closed,
        } => {
            entity_head(o, db, "LWPOLYLINE", h, owner, e);
            o.pair(100, "AcDbPolyline");
            o.pair(90, vertices.len());
            o.pair(70, i32::from(*closed));
            if *elevation != 0.0 {
                o.real(38, *elevation);
            }
            for v in vertices {
                o.real(10, v.x);
                o.real(20, v.y);
                if v.bulge != 0.0 {
                    o.real(42, v.bulge);
                }
            }
            o.normal(*normal);
        }
        CadKind::Polyline3d { points, closed } => {
            entity_head(o, db, "POLYLINE", h, owner, e);
            o.pair(66, 1);
            o.pair(100, "AcDb3dPolyline");
            o.point(10, Point3::new(0.0, 0.0, 0.0));
            o.pair(70, 8 | i32::from(*closed));
            let mut vh = h + 1;
            for p in points {
                entity_head(o, db, "VERTEX", vh, h, e);
                o.pair(100, "AcDbVertex");
                o.pair(100, "AcDb3dPolylineVertex");
                o.point(10, *p);
                o.pair(70, 32);
                vh += 1;
            }
            entity_head(o, db, "SEQEND", vh, h, e);
        }
        CadKind::PolyfaceMesh { vertices, faces } => {
            entity_head(o, db, "POLYLINE", h, owner, e);
            o.pair(66, 1);
            o.pair(100, "AcDbPolyFaceMesh");
            o.point(10, Point3::new(0.0, 0.0, 0.0));
            o.pair(70, 64);
            o.pair(71, vertices.len());
            o.pair(72, faces.len());
            let mut vh = h + 1;
            for p in vertices {
                entity_head(o, db, "VERTEX", vh, h, e);
                o.pair(100, "AcDbVertex");
                o.pair(100, "AcDbPolyFaceMeshVertex");
                o.point(10, *p);
                o.pair(70, 192);
                vh += 1;
            }
            for face in faces {
                entity_head(o, db, "VERTEX", vh, h, e);
                o.pair(100, "AcDbVertex");
                o.pair(100, "AcDbFaceRecord");
                o.point(10, Point3::new(0.0, 0.0, 0.0));
                o.pair(70, 128);
                for (k, &i) in face.iter().enumerate() {
                    if i != 0 {
                        o.pair(71 + k as i32, i);
                    }
                }
                vh += 1;
            }
            entity_head(o, db, "SEQEND", vh, h, e);
        }
        CadKind::Point(p) => {
            entity_head(o, db, "POINT", h, owner, e);
            o.pair(100, "AcDbPoint");
            o.point(10, *p);
        }
        CadKind::Insert {
            block,
            position,
            scale,
            rotation,
            normal,
        } => {
            entity_head(o, db, "INSERT", h, owner, e);
            o.pair(100, "AcDbBlockReference");
            let name = db.blocks.get(*block).map_or("", |b| b.name.as_str());
            o.pair(2, name);
            o.point(10, *position);
            o.real(41, scale[0]);
            o.real(42, scale[1]);
            o.real(43, scale[2]);
            o.real(50, rotation * DEGREES_PER_RADIAN);
            o.normal(*normal);
        }
    }
}

fn dictionary(o: &mut Out, h: u64, owner: u64, entries: &[(&str, u64)]) {
    o.pair(0, "DICTIONARY");
    o.handle(5, h);
    o.handle(330, owner);
    o.pair(100, "AcDbDictionary");
    o.pair(281, 1);
    // the CAD engine writes a dictionary's entries in its key order
    let names: Vec<&str> = entries.iter().map(|e| e.0).collect();
    for i in cw_drawing::image::dictionary_order(&names) {
        let (name, eh) = entries[i];
        o.pair(3, name);
        o.handle(350, eh);
    }
}

/// The paper of a paper-space layout: its limits in drawing units and, for a sheet, its
/// size in millimetres.
struct LayoutPaper {
    limits: [f64; 2],
    paper_mm: Option<[f64; 2]>,
}

impl LayoutPaper {
    /// The empty `Layout1` of a drawing without sheets.
    const DEFAULT: Self = Self {
        limits: [420.0, 297.0],
        paper_mm: None,
    };
}

/// A layout object; `paper` is `None` for the model layout.
fn layout(
    o: &mut Out,
    h: u64,
    owner: u64,
    name: &str,
    order: i32,
    record: u64,
    paper: Option<LayoutPaper>,
) {
    let limits = paper.as_ref().map_or([420.0, 297.0], |p| p.limits);
    let sheet = paper.as_ref().and_then(|p| p.paper_mm);
    let paper = paper.is_some();
    o.pair(0, "LAYOUT");
    o.handle(5, h);
    o.handle(330, owner);
    o.pair(100, "AcDbPlotSettings");
    o.pair(1, "");
    o.pair(2, "none_device");
    o.pair(
        4,
        sheet.map_or(String::new(), |[w, h]| super::dwg::media_name(w, h)),
    );
    o.pair(6, "");
    for code in [40, 41, 42, 43, 44, 45, 46, 47, 48, 49] {
        let v = match (code, sheet) {
            (44, Some([w, _])) => w,
            (45, Some([_, h])) => h,
            _ => 0.0,
        };
        o.real(code, v);
    }
    o.real(140, 0.0);
    o.real(141, 0.0);
    o.real(142, 1.0);
    o.real(143, 1.0);
    o.pair(70, if paper { 688 } else { 1712 });
    o.pair(72, 0);
    o.pair(73, 0);
    o.pair(74, 5);
    o.pair(7, "");
    o.pair(75, 16);
    o.pair(76, 0);
    o.pair(77, 2);
    o.pair(78, 300);
    o.real(147, 1.0);
    o.real(148, 0.0);
    o.real(149, 0.0);
    o.pair(100, "AcDbLayout");
    o.pair(1, name);
    o.pair(70, 1);
    o.pair(71, order);
    o.real(10, 0.0);
    o.real(20, 0.0);
    o.real(11, limits[0]);
    o.real(21, limits[1]);
    o.point(12, Point3::new(0.0, 0.0, 0.0));
    o.point(14, Point3::new(0.0, 0.0, 0.0));
    o.point(15, Point3::new(0.0, 0.0, 0.0));
    o.real(146, 0.0);
    o.point(13, Point3::new(0.0, 0.0, 0.0));
    o.vector(16, Vector3::new(1.0, 0.0, 0.0));
    o.vector(17, Vector3::new(0.0, 1.0, 0.0));
    o.pair(76, 0);
    o.handle(330, record);
}

/// The classes section: every class the objects use, with its instance count.
fn classes(o: &mut Out, db: &CadDatabase) {
    o.pair(0, "SECTION");
    o.pair(2, "CLASSES");
    let placed = db.image_entities().count();
    for c in &classes_of(db) {
        let count = match c.dxf {
            "LAYOUT" => 1 + db.layouts.len().max(1),
            "MATERIAL" => DEFAULT_MATERIALS.len(),
            "VISUALSTYLE" => DEFAULT_VISUAL_STYLES.len(),
            "SCALE" => default_scales(db.measurement != 0).len(),
            "DICTIONARYVAR" => DEFAULT_VARIABLE_COUNT,
            "IMAGE" | "IMAGEDEF_REACTOR" => placed,
            "IMAGEDEF" => db.images.len(),
            _ => 1,
        };
        o.pair(0, "CLASS");
        o.pair(1, c.dxf);
        o.pair(2, c.cpp);
        o.pair(3, c.app);
        o.pair(90, c.proxy_flags);
        o.pair(91, count);
        o.pair(280, 0);
        o.pair(281, i32::from(c.entity));
    }
    o.pair(0, "ENDSEC");
}

/// The start of an object owned by a dictionary, with the dictionary as its reactor.
fn owned_start(o: &mut Out, kind: &str, h: u64, owner: u64, subclass: &str) {
    o.pair(0, kind);
    o.handle(5, h);
    o.pair(102, "{ACAD_REACTORS");
    o.handle(330, owner);
    o.pair(102, "}");
    o.handle(330, owner);
    o.pair(100, subclass);
}

/// A material: ambient and specular colours from the object, the diffuse colour given,
/// and every map a file map without a file (planar, tiled, automatic identity transform).
fn material(o: &mut Out, h: u64, owner: u64, name: &str) {
    let m = DEFAULT_MATERIAL;
    // A map: blend, source, file, projection, tiling, automatic transform, the matrix.
    let map = |o: &mut Out, codes: [i32; 7]| {
        o.real(codes[0], m.map_blend);
        o.pair(codes[1], 1);
        o.pair(codes[2], "");
        o.pair(codes[3], 1);
        o.pair(codes[4], 1);
        o.pair(codes[5], 1);
        for i in 0..16 {
            o.real(codes[6], if i % 5 == 0 { 1.0 } else { 0.0 });
        }
    };
    owned_start(o, "MATERIAL", h, owner, "AcDbMaterial");
    o.pair(1, name);
    o.pair(2, "");
    o.pair(70, 0);
    o.real(40, m.ambient_factor);
    o.pair(71, 1);
    o.real(41, m.diffuse_factor);
    o.pair(91, m.diffuse_color as i32);
    map(o, [42, 72, 3, 73, 74, 75, 43]);
    o.real(44, m.gloss);
    o.pair(76, 0);
    o.real(45, m.specular_factor);
    map(o, [46, 77, 4, 78, 79, 170, 47]);
    map(o, [48, 171, 6, 172, 173, 174, 49]);
    o.real(140, m.opacity);
    map(o, [141, 175, 7, 176, 177, 178, 142]);
    map(o, [143, 179, 8, 270, 271, 272, 144]);
    o.real(145, m.refraction_index);
    map(o, [146, 273, 9, 274, 275, 276, 147]);
    o.pair(94, m.channel_flags);
}

/// A colour of a visual style: its index under `code` and, for a true colour, the colour
/// value under the matching code from 420.
fn style_color(o: &mut Out, code: i32, c: StyleColor) {
    o.pair(code, c.index());
    if let Some(rgb) = c.true_color() {
        o.pair(code - 62 + 420, rgb);
    }
}

/// A visual style in the layout of the release: the plain property list (2007), the first
/// 28 properties under their own codes each followed by its operation (2010), or the
/// numbered list of 58 properties under codes by kind (2013 and later).
fn visual_style(o: &mut Out, h: u64, owner: u64, v: &VisualStyleDef, version: CadVersion) {
    owned_start(o, "VISUALSTYLE", h, owner, "AcDbVisualStyle");
    o.pair(2, v.name);
    o.pair(70, v.style_type);
    let pr = &v.props;
    let internal = i32::from(v.internal_use);
    match version {
        CadVersion::R2007 => {
            let modifiers = pr[3].int();
            let sign = |bit: i32| if modifiers & bit == 0 { -1.0 } else { 1.0 };
            o.pair(71, pr[0].int());
            o.pair(72, pr[1].int());
            o.pair(73, pr[2].int());
            o.pair(90, modifiers);
            o.real(40, sign(1) * pr[4].real());
            o.real(41, sign(2) * pr[5].real());
            style_color(o, 62, StyleColor::ByLayer);
            style_color(o, 63, pr[6].color());
            o.pair(74, pr[7].int());
            o.pair(91, pr[8].int());
            style_color(o, 64, pr[9].color());
            style_color(o, 65, pr[10].color());
            o.pair(75, pr[11].int());
            o.pair(175, pr[12].int());
            o.real(42, pr[13].real());
            o.pair(92, pr[14].int() & 0xff);
            style_color(o, 66, pr[15].color());
            o.real(43, pr[16].real());
            o.pair(76, pr[17].int());
            o.pair(77, pr[18].int());
            o.pair(78, pr[19].int());
            style_color(o, 67, pr[20].color());
            o.pair(79, pr[21].int());
            o.pair(170, pr[22].int());
            o.pair(171, pr[23].int());
            o.pair(290, i32::from(pr[24].flag()));
            o.pair(174, 0);
            o.pair(93, pr[25].int());
            o.real(44, pr[26].real());
            o.pair(173, pr[27].int());
            o.pair(291, internal);
            o.real(45, 0.0);
        }
        CadVersion::R2010 => {
            const CODES: [i32; PROPERTIES_2010] = [
                71, 72, 73, 90, 40, 41, 63, 74, 91, 64, 65, 75, 175, 42, 92, 66, 43, 76, 77, 78,
                67, 79, 170, 171, 290, 93, 44, 173,
            ];
            o.pair(177, 2);
            o.pair(291, internal);
            for (i, &code) in CODES.iter().enumerate() {
                match pr[i] {
                    StyleValue::Bool(b) => o.pair(code, i32::from(b)),
                    StyleValue::Int(n) => o.pair(code, if i == 14 { n & 0xff } else { n }),
                    StyleValue::Real(x) => o.real(code, x),
                    StyleValue::Color(c) => style_color(o, code, c),
                    StyleValue::Text(t) => o.pair(code, t),
                }
                o.pair(176, v.ops[i]);
            }
        }
        CadVersion::R2013 | CadVersion::R2018 => {
            o.pair(177, 3);
            o.pair(291, internal);
            o.pair(70, RECORDED_PROPERTIES);
            for (i, value) in pr.iter().enumerate() {
                match *value {
                    StyleValue::Bool(b) => o.pair(290, i32::from(b)),
                    StyleValue::Int(n) => o.pair(90, n),
                    StyleValue::Real(x) => o.real(40, x),
                    StyleValue::Color(c) => style_color(o, 62, c),
                    StyleValue::Text(t) => o.pair(1, t),
                }
                o.pair(176, v.ops[i]);
            }
        }
    }
}

/// The table style "Standard": margins and the data, title and header row styles.
fn table_style(o: &mut Out, f: &Fixed, metric: bool) {
    let t = standard_table_style(metric);
    owned_start(
        o,
        "TABLESTYLE",
        f.tablestyle,
        f.tablestyle_dict,
        "AcDbTableStyle",
    );
    o.pair(3, t.name);
    o.pair(70, 0);
    o.pair(71, 0);
    o.real(40, t.horizontal_margin);
    o.real(41, t.vertical_margin);
    o.pair(280, 0);
    o.pair(281, 0);
    for (height, align) in [
        (t.data_height, t.data_alignment),
        (t.title_height, t.label_alignment),
        (t.data_height, t.label_alignment),
    ] {
        o.pair(7, "Standard");
        o.real(140, height);
        o.pair(170, align);
        o.pair(62, 0);
        o.pair(63, 7);
        o.pair(283, 0);
        for i in 0..6 {
            o.pair(274 + i, -2);
            o.pair(284 + i, 1);
            o.pair(64 + i, 0);
        }
        o.pair(90, 512);
        o.pair(91, 0);
        o.pair(1, "");
    }
}

/// The multileader style "Standard".
fn mleader_style(o: &mut Out, f: &Fixed, version: CadVersion) {
    let m = STANDARD_MLEADER_STYLE;
    let by_block = 0xc100_0000u32 as i32;
    owned_start(
        o,
        "MLEADERSTYLE",
        f.mleaderstyle,
        f.mleaderstyle_dict,
        "AcDbMLeaderStyle",
    );
    o.pair(179, 2);
    o.pair(170, m.content_type);
    o.pair(171, m.mleader_order);
    o.pair(172, m.leader_order);
    o.pair(90, m.max_points);
    o.real(40, 0.0);
    o.real(41, 0.0);
    o.pair(173, m.leader_type);
    o.pair(91, by_block);
    o.handle(340, f.lt_byblock);
    o.pair(92, m.line_weight);
    o.pair(290, i32::from(m.landing));
    o.real(42, m.landing_gap);
    o.pair(291, i32::from(m.dogleg));
    o.real(43, m.landing_distance);
    o.pair(3, m.name);
    o.real(44, m.arrow_size);
    o.pair(300, "");
    o.handle(342, f.style_standard);
    o.pair(174, m.attachment);
    o.pair(178, m.attachment);
    o.pair(175, m.text_angle_type);
    o.pair(176, 0);
    o.pair(93, by_block);
    o.real(45, m.text_height);
    o.pair(292, 0);
    o.pair(297, 0);
    o.real(46, m.align_space);
    o.pair(94, by_block);
    o.real(47, 1.0);
    o.real(49, 1.0);
    o.real(140, 1.0);
    o.pair(293, 0);
    o.real(141, 0.0);
    o.pair(294, 1);
    o.pair(177, 0);
    o.real(142, m.scale);
    o.pair(295, 0);
    o.pair(296, 0);
    o.real(143, m.break_size);
    o.pair(271, 0);
    o.pair(272, m.vertical_attachment);
    o.pair(273, m.vertical_attachment);
    if matches!(version, CadVersion::R2013 | CadVersion::R2018) {
        o.pair(298, 0);
    }
}

fn objects(
    o: &mut Out,
    f: &Fixed,
    db: &CadDatabase,
    version: CadVersion,
    images: Option<&ImageHandles>,
    layouts: &[LayoutH],
) {
    o.pair(0, "SECTION");
    o.pair(2, "OBJECTS");
    let mut named = vec![
        ("ACAD_COLOR", f.color_dict),
        ("ACAD_DETAILVIEWSTYLE", f.detailviewstyle_dict),
        ("ACAD_GROUP", f.group_dict),
        ("ACAD_LAYOUT", f.layout_dict),
        ("ACAD_MATERIAL", f.material_dict),
        ("ACAD_MLEADERSTYLE", f.mleaderstyle_dict),
        ("ACAD_MLINESTYLE", f.mlinestyle_dict),
        ("ACAD_PLOTSETTINGS", f.plotsettings_dict),
        ("ACAD_PLOTSTYLENAME", f.plotstyle_dict),
        ("ACAD_SCALELIST", f.scalelist_dict),
        ("ACAD_SECTIONVIEWSTYLE", f.sectionviewstyle_dict),
        ("ACAD_TABLESTYLE", f.tablestyle_dict),
        ("ACAD_VISUALSTYLE", f.visualstyle_dict),
        ("AcDbVariableDictionary", f.variable_dict),
    ];
    if let Some(im) = images {
        named.push(("ACAD_IMAGE_DICT", im.dict));
        named.push(("ACAD_IMAGE_VARS", im.vars));
    }
    named.sort_by_key(|(n, _)| *n);
    dictionary(o, f.root_dict, 0, &named);
    if let Some(im) = images {
        image_objects(o, f, db, im);
    }
    for h in [f.color_dict, f.group_dict, f.plotsettings_dict] {
        dictionary(o, h, f.root_dict, &[]);
    }
    let mut layout_entries: Vec<(&str, u64)> = vec![("Model", f.model_layout)];
    if db.layouts.is_empty() {
        layout_entries.push(("Layout1", f.paper_layout));
    } else {
        for (l, lh) in db.layouts.iter().zip(layouts) {
            layout_entries.push((l.name.as_str(), lh.layout));
        }
    }
    dictionary(o, f.layout_dict, f.root_dict, &layout_entries);
    let materials: Vec<(&str, u64)> = DEFAULT_MATERIALS
        .iter()
        .copied()
        .zip(f.materials.iter().copied())
        .collect();
    dictionary(o, f.material_dict, f.root_dict, &materials);
    dictionary(
        o,
        f.mleaderstyle_dict,
        f.root_dict,
        &[(STANDARD_MLEADER_STYLE.name, f.mleaderstyle)],
    );
    dictionary(
        o,
        f.mlinestyle_dict,
        f.root_dict,
        &[("Standard", f.mlinestyle)],
    );
    let scale_keys: Vec<String> = (0..default_scales(db.measurement != 0).len())
        .map(|i| format!("A{i}"))
        .collect();
    let scales: Vec<(&str, u64)> = scale_keys
        .iter()
        .map(String::as_str)
        .zip(f.scales.iter().copied())
        .collect();
    dictionary(o, f.scalelist_dict, f.root_dict, &scales);
    dictionary(
        o,
        f.tablestyle_dict,
        f.root_dict,
        &[("Standard", f.tablestyle)],
    );
    let mut styles: Vec<(&str, u64)> = DEFAULT_VISUAL_STYLES
        .iter()
        .map(|v| v.name)
        .zip(f.visual_styles.iter().copied())
        .collect();
    styles.sort_by_key(|(n, _)| *n);
    dictionary(o, f.visualstyle_dict, f.root_dict, &styles);
    let variable_values = default_variables(db.measurement != 0);
    let variables: Vec<(&str, u64)> = variable_values
        .iter()
        .map(|v| v.0)
        .zip(f.variables.iter().copied())
        .collect();
    dictionary(o, f.variable_dict, f.root_dict, &variables);
    o.pair(0, "ACDBDICTIONARYWDFLT");
    o.handle(5, f.plotstyle_dict);
    o.handle(330, f.root_dict);
    o.pair(100, "AcDbDictionary");
    o.pair(281, 1);
    o.pair(3, "Normal");
    o.handle(350, f.plotstyle_normal);
    o.pair(100, "AcDbDictionaryWithDefault");
    o.handle(340, f.plotstyle_normal);
    o.pair(0, "ACDBPLACEHOLDER");
    o.handle(5, f.plotstyle_normal);
    o.handle(330, f.plotstyle_dict);
    layout(
        o,
        f.model_layout,
        f.layout_dict,
        "Model",
        0,
        f.model_record,
        None,
    );
    if db.layouts.is_empty() {
        layout(
            o,
            f.paper_layout,
            f.layout_dict,
            "Layout1",
            1,
            f.paper_record,
            Some(LayoutPaper::DEFAULT),
        );
    }
    let metric = db.measurement != 0;
    for (i, (l, lh)) in db.layouts.iter().zip(layouts).enumerate() {
        let mm = if metric { 1.0 } else { 25.4 };
        layout(
            o,
            lh.layout,
            f.layout_dict,
            &l.name,
            i32::try_from(i + 1).unwrap_or(i32::MAX),
            lh.record,
            Some(LayoutPaper {
                limits: l.paper,
                paper_mm: Some([l.paper[0] * mm, l.paper[1] * mm]),
            }),
        );
    }

    // Multiline style "Standard": two ByLayer lines half a unit either side.
    owned_start(
        o,
        "MLINESTYLE",
        f.mlinestyle,
        f.mlinestyle_dict,
        "AcDbMlineStyle",
    );
    o.pair(2, "Standard");
    o.pair(70, 0);
    o.pair(3, "");
    o.pair(62, 256);
    o.real(51, 90.0);
    o.real(52, 90.0);
    o.pair(71, 2);
    for offset in [0.5, -0.5] {
        o.real(49, offset);
        o.pair(62, 256);
        o.pair(6, "BYLAYER");
    }

    for (&name, &h) in DEFAULT_MATERIALS.iter().zip(&f.materials) {
        material(o, h, f.material_dict, name);
    }
    for (v, &h) in DEFAULT_VISUAL_STYLES.iter().zip(&f.visual_styles) {
        visual_style(o, h, f.visualstyle_dict, v, version);
    }
    for (sc, &h) in default_scales(db.measurement != 0).iter().zip(&f.scales) {
        owned_start(o, "SCALE", h, f.scalelist_dict, "AcDbScale");
        o.pair(70, 0);
        o.pair(300, sc.name);
        o.real(140, sc.paper_units);
        o.real(141, sc.drawing_units);
        o.pair(290, i32::from(sc.unit_scale));
    }
    for (&(_, value), &h) in variable_values.iter().zip(&f.variables) {
        owned_start(
            o,
            "DICTIONARYVAR",
            h,
            f.variable_dict,
            "DictionaryVariables",
        );
        o.pair(280, 0);
        o.pair(1, value);
    }
    table_style(o, f, db.measurement != 0);
    mleader_style(o, f, version);
    let metric = db.measurement != 0;
    let view_name = section_view_style(metric).name;
    dictionary(
        o,
        f.detailviewstyle_dict,
        f.root_dict,
        &[(view_name, f.detailviewstyle)],
    );
    detail_view_style_object(o, f, metric, version);
    dictionary(
        o,
        f.sectionviewstyle_dict,
        f.root_dict,
        &[(view_name, f.sectionviewstyle)],
    );
    section_view_style_object(o, f, metric, version);
    o.pair(0, "ENDSEC");
}

/// The raster-image objects: the image dictionary (one entry per definition), the
/// definitions with their reactors, one reactor per placed image and the raster variables.
fn image_objects(o: &mut Out, f: &Fixed, db: &CadDatabase, im: &ImageHandles) {
    let names = db.image_names();
    let entries: Vec<(&str, u64)> = cw_drawing::image::dictionary_order(&names)
        .into_iter()
        .map(|i| (names[i].as_str(), im.defs[i]))
        .collect();
    dictionary(o, im.dict, f.root_dict, &entries);
    for (i, (def, &h)) in db.images.iter().zip(&im.defs).enumerate() {
        o.pair(0, "IMAGEDEF");
        o.handle(5, h);
        o.pair(102, "{ACAD_REACTORS");
        o.handle(330, im.dict);
        for &(_, _, reactor) in im.placed.iter().filter(|p| p.0 == i) {
            o.handle(330, reactor);
        }
        o.pair(102, "}");
        o.handle(330, im.dict);
        o.pair(100, "AcDbRasterImageDef");
        o.pair(90, 0);
        o.pair(1, &def.file_name);
        o.real(10, def.size[0]);
        o.real(20, def.size[1]);
        o.real(11, 1.0);
        o.real(21, 1.0);
        o.pair(280, 1);
        o.pair(281, 0);
    }
    for &(_, entity, reactor) in &im.placed {
        o.pair(0, "IMAGEDEF_REACTOR");
        o.handle(5, reactor);
        o.handle(330, entity);
        o.pair(100, "AcDbRasterImageDefReactor");
        o.pair(90, 2);
        o.handle(330, entity);
    }
    o.pair(0, "RASTERVARIABLES");
    o.handle(5, im.vars);
    o.handle(330, f.root_dict);
    o.pair(100, "AcDbRasterVariables");
    o.pair(90, 0);
    o.pair(70, 1);
    o.pair(71, 1);
    o.pair(72, 0);
}

/// The fields every view style starts with, after its shared subclass marker: its class
/// version, description and the flag that it changed since its views were last updated;
/// from 2018 its display name and flags.
fn view_style_start(o: &mut Out, name: &str, version: CadVersion) {
    o.pair(70, 0);
    o.pair(3, name);
    o.pair(290, 1);
    if version == CadVersion::R2018 {
        o.pair(300, name);
        o.pair(90, 0);
    }
}

/// A text of a view style: text style "Standard", its colour and height.
fn view_text(o: &mut Out, f: &Fixed, t: ViewText) {
    o.handle(340, f.style_standard);
    o.pair(62, t.color.index());
    o.real(40, t.height);
}

/// A line of a view style: linetype "Continuous", its weight and colour.
fn view_line(o: &mut Out, f: &Fixed, l: ViewLine) {
    o.handle(340, f.lt_continuous);
    o.pair(90, l.weight);
    o.pair(62, l.color.index());
}

fn section_view_style_object(o: &mut Out, f: &Fixed, metric: bool, version: CadVersion) {
    let v = section_view_style(metric);
    owned_start(
        o,
        "ACDBSECTIONVIEWSTYLE",
        f.sectionviewstyle,
        f.sectionviewstyle_dict,
        "AcDbModelDocViewStyle",
    );
    view_style_start(o, v.name, version);
    o.pair(100, "AcDbSectionViewStyle");
    o.pair(70, 0);
    o.pair(71, 0);
    o.pair(90, v.flags);
    o.pair(71, 1);
    view_text(o, f, v.identifier);
    o.handle(340, 0);
    o.handle(340, 0);
    o.pair(62, v.arrow_color.index());
    o.real(40, v.arrow_size);
    o.pair(300, v.excluded_letters);
    o.real(40, v.arrow_extension);
    o.pair(90, v.identifier_position);
    o.real(40, v.identifier_offset);
    o.pair(90, v.arrow_position);
    o.pair(71, 2);
    view_line(o, f, v.plane_line);
    view_line(o, f, v.bend_line);
    o.real(40, v.end_line_overshoot);
    o.real(40, v.end_line_length);
    o.real(40, v.bend_line_length);
    o.pair(71, 3);
    view_text(o, f, v.label);
    o.pair(90, v.label_attachment);
    o.real(40, v.label_offset);
    o.pair(90, v.label_alignment);
    o.pair(300, v.label_pattern);
    o.pair(71, 4);
    o.pair(62, v.hatch_color.index());
    o.pair(62, v.hatch_background.index());
    o.pair(300, v.hatch_pattern);
    o.real(40, v.hatch_scale);
    o.pair(90, v.hatch_transparency);
    o.pair(290, i32::from(v.switches[0]));
    o.pair(290, i32::from(v.switches[1]));
    o.pair(90, v.hatch_angles.len());
    for a in v.hatch_angles {
        o.real(40, a);
    }
}

fn detail_view_style_object(o: &mut Out, f: &Fixed, metric: bool, version: CadVersion) {
    let v = detail_view_style(metric);
    owned_start(
        o,
        "ACDBDETAILVIEWSTYLE",
        f.detailviewstyle,
        f.detailviewstyle_dict,
        "AcDbModelDocViewStyle",
    );
    view_style_start(o, v.name, version);
    o.pair(100, "AcDbDetailViewStyle");
    o.pair(70, 0);
    o.pair(71, 0);
    o.pair(90, v.flags);
    o.pair(71, 1);
    view_text(o, f, v.identifier);
    o.handle(340, 0);
    o.pair(62, v.arrow_color.index());
    o.real(40, v.arrow_size);
    o.pair(300, v.identifier_suffix);
    o.real(40, v.identifier_offset);
    o.pair(280, v.identifier_placement);
    o.pair(71, 2);
    view_line(o, f, v.boundary_line);
    o.pair(71, 3);
    view_text(o, f, v.label);
    o.pair(90, v.label_attachment);
    o.real(40, v.label_offset);
    o.pair(90, v.label_alignment);
    o.pair(300, v.label_pattern);
    o.pair(71, 4);
    view_line(o, f, v.connection_line);
    view_line(o, f, v.border_line);
    o.pair(280, v.model_edge);
}

/// One group of a DXF file: the group code and its value text (trimmed).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DxfPair {
    /// The group code.
    pub code: i32,
    /// The value.
    pub value: String,
}

/// The sentinel a binary DXF file starts with.
pub const BINARY_SENTINEL: &[u8; 22] = b"AutoCAD Binary DXF\r\n\x1a\0";

/// Splits a DXF file, text or binary, into its groups as the reference reader reads them,
/// up to its `EOF` group (see the `dxf_groups` module): the encoding comes from the header
/// (the system code page when it names none), and numbers are given back in their shortest
/// exact text, angles (codes 50–59) in degrees.
///
/// # Errors
/// Whatever the reader fails on: an unknown release, an unreadable group or value, a group
/// code it has no type for, or a file that ends before its `EOF` group.
pub fn parse_pairs(bytes: &[u8]) -> crate::error::Result<Vec<DxfPair>> {
    super::dxf_groups::read_groups(bytes, cw_drawing::image::system_code_page())
        .map(|(_, pairs)| pairs)
        .map_err(crate::error::TranslatorError::parse)
}

/// What a DXF read gives besides the database: entity kinds that were met but not taken,
/// with counts, in order of first meeting.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DxfReadReport {
    /// Kinds skipped and how often.
    pub skipped: Vec<(String, usize)>,
}

impl DxfReadReport {
    fn skip(&mut self, kind: &str) {
        if let Some(e) = self.skipped.iter_mut().find(|(k, _)| k == kind) {
            e.1 += 1;
        } else {
            self.skipped.push((kind.to_owned(), 1));
        }
    }
}

/// Reads a text DXF into a database: the header's `$INSUNITS`, `$MEASUREMENT`, `$SURFU`
/// and `$SURFV`, the layer table, block definitions (model and paper space blocks are
/// not definitions) and the model-space entities of the kinds the database holds. Entities
/// in paper space and kinds the database cannot hold are skipped and reported. A 2D
/// polyline is read as a lightweight polyline; curve-fitted and mesh polylines other than
/// polyface meshes are skipped.
///
/// # Errors
/// A file that is not DXF (no sections) or a malformed group.
pub fn read_dxf(bytes: &[u8]) -> crate::error::Result<(CadDatabase, DxfReadReport)> {
    let pairs = parse_pairs(bytes)?;
    if !pairs.iter().any(|p| p.code == 0 && p.value == "SECTION") {
        return Err(crate::error::TranslatorError::parse(
            "not a DXF file: no sections",
        ));
    }
    let mut db = CadDatabase::new();
    let mut report = DxfReadReport::default();
    let sections = sections(&pairs);
    // Block definitions in file order, so references resolve to indices wherever they
    // stand.
    let block_names: Vec<String> = sections
        .iter()
        .filter(|(n, _)| *n == "BLOCKS")
        .flat_map(|(_, body)| {
            body.iter()
                .enumerate()
                .filter(|(_, p)| p.code == 0 && p.value == "BLOCK")
                .map(|(k, _)| group(body, k + 1, 2).unwrap_or_default())
        })
        .filter(|n| !is_layout_block(n))
        .collect();
    let mut cx = ReadCx {
        block_names: &block_names,
        report: &mut report,
    };
    for (name, body) in &sections {
        match *name {
            "HEADER" => read_header(body, &mut db),
            "TABLES" => read_layers(body, &mut db),
            _ => {}
        }
    }
    for (name, body) in &sections {
        match *name {
            "BLOCKS" => read_blocks(body, &mut db, &mut cx),
            "ENTITIES" => {
                let ents = read_entities(body, &mut db, &mut cx);
                db.entities = ents;
            }
            _ => {}
        }
    }
    Ok((db, report))
}

/// The sections of a file: name and body, in order.
pub(crate) fn sections(pairs: &[DxfPair]) -> Vec<(&str, &[DxfPair])> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < pairs.len() {
        if pairs[i].code == 0 && pairs[i].value == "SECTION" {
            let name = pairs
                .get(i + 1)
                .filter(|p| p.code == 2)
                .map_or("", |p| p.value.as_str());
            let end = (i..pairs.len())
                .find(|&k| pairs[k].code == 0 && pairs[k].value == "ENDSEC")
                .unwrap_or(pairs.len());
            out.push((name, &pairs[(i + 2).min(end)..end]));
            i = end + 1;
        } else {
            i += 1;
        }
    }
    out
}

/// Whether a block is a layout's own (model or paper space) rather than a definition.
pub(crate) fn is_layout_block(name: &str) -> bool {
    // Release 12 files mark them with `$` instead of `*`.
    let n = name.to_ascii_lowercase();
    n.strip_prefix(['*', '$'])
        .is_some_and(|n| n.starts_with("model_space") || n.starts_with("paper_space"))
}

/// The value of the first group with a code in the object starting at `from` (up to the
/// next group 0).
pub(crate) fn group(body: &[DxfPair], from: usize, code: i32) -> Option<String> {
    body[from.min(body.len())..]
        .iter()
        .take_while(|p| p.code != 0)
        .find(|p| p.code == code)
        .map(|p| p.value.clone())
}

struct ReadCx<'a> {
    block_names: &'a [String],
    report: &'a mut DxfReadReport,
}

/// The objects of a section body: each object's kind and its groups after the 0 group.
pub(crate) fn objects_of(body: &[DxfPair]) -> Vec<(&str, &[DxfPair])> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < body.len() {
        if body[i].code == 0 {
            let end = (i + 1..body.len())
                .find(|&k| body[k].code == 0)
                .unwrap_or(body.len());
            out.push((body[i].value.as_str(), &body[i + 1..end]));
            i = end;
        } else {
            i += 1;
        }
    }
    out
}

/// An angle group (codes 50–59) in radians: the reader turns the degrees it reads into
/// radians by dividing by 57.29577951308232 as it reads them.
pub(crate) fn angle(groups: &[DxfPair], code: i32) -> Option<f64> {
    num(groups, code).map(|d| d / DEGREES_PER_RADIAN)
}

pub(crate) fn num(groups: &[DxfPair], code: i32) -> Option<f64> {
    groups
        .iter()
        .find(|p| p.code == code)
        .and_then(|p| p.value.parse().ok())
}

pub(crate) fn int(groups: &[DxfPair], code: i32) -> Option<i64> {
    groups.iter().find(|p| p.code == code).and_then(|p| {
        p.value
            .parse::<i64>()
            .ok()
            .or_else(|| p.value.parse::<f64>().ok().map(|f| f as i64))
    })
}

pub(crate) fn text(groups: &[DxfPair], code: i32) -> Option<&str> {
    groups
        .iter()
        .find(|p| p.code == code)
        .map(|p| p.value.as_str())
}

pub(crate) fn point(groups: &[DxfPair], code: i32) -> Point3 {
    Point3::new(
        num(groups, code).unwrap_or(0.0),
        num(groups, code + 10).unwrap_or(0.0),
        num(groups, code + 20).unwrap_or(0.0),
    )
}

pub(crate) fn extrusion(groups: &[DxfPair]) -> Vector3 {
    let n = Vector3::new(
        num(groups, 210).unwrap_or(0.0),
        num(groups, 220).unwrap_or(0.0),
        num(groups, 230).unwrap_or(1.0),
    );
    if n.length() > 1e-12 {
        n.normalized()
    } else {
        Vector3::new(0.0, 0.0, 1.0)
    }
}

fn read_header(body: &[DxfPair], db: &mut CadDatabase) {
    let mut i = 0;
    while i < body.len() {
        if body[i].code == 9 {
            let name = body[i].value.as_str();
            let v = body
                .get(i + 1)
                .and_then(|p| p.value.parse::<i64>().ok())
                .and_then(|v| i16::try_from(v).ok());
            match (name, v) {
                ("$INSUNITS", Some(v)) => db.insunits = v,
                ("$MEASUREMENT", Some(v)) => db.measurement = v,
                ("$SURFU", Some(v)) => db.surfu = v,
                ("$SURFV", Some(v)) => db.surfv = v,
                _ => {}
            }
        }
        i += 1;
    }
}

fn read_layers(body: &[DxfPair], db: &mut CadDatabase) {
    for (kind, g) in objects_of(body) {
        if kind != "LAYER" {
            continue;
        }
        let Some(name) = text(g, 2) else { continue };
        let color = int(g, 62).unwrap_or(7);
        let idx = db.layer(name);
        let l = &mut db.layers[idx];
        l.on = color >= 0;
        l.color = i16::try_from(color.unsigned_abs().clamp(1, 255)).unwrap_or(7);
        l.true_color = int(g, 420).map(|c| {
            let c = c as u32;
            [(c >> 16) as u8, (c >> 8) as u8, c as u8]
        });
        if let Some(lt) = text(g, 6) {
            l.linetype = lt.to_owned();
        }
        l.frozen = int(g, 70).unwrap_or(0) & 1 != 0;
        l.plot = int(g, 290).unwrap_or(1) != 0;
        l.line_weight = int(g, 370)
            .and_then(|v| i16::try_from(v).ok())
            .unwrap_or(-3);
    }
}

fn read_blocks(body: &[DxfPair], db: &mut CadDatabase, cx: &mut ReadCx) {
    let objs = objects_of(body);
    let mut k = 0;
    while k < objs.len() {
        let (kind, g) = objs[k];
        if kind != "BLOCK" {
            k += 1;
            continue;
        }
        let name = text(g, 2).unwrap_or("").to_owned();
        let base = point(g, 10);
        let end = (k + 1..objs.len())
            .find(|&j| objs[j].0 == "ENDBLK")
            .unwrap_or(objs.len());
        if !is_layout_block(&name) {
            let entities = read_objects(&objs[k + 1..end], db, cx);
            db.blocks.push(CadBlock {
                name,
                base,
                entities,
            });
        }
        k = end + 1;
    }
}

fn read_entities(body: &[DxfPair], db: &mut CadDatabase, cx: &mut ReadCx) -> Vec<CadEntity> {
    let objs = objects_of(body);
    read_objects(&objs, db, cx)
}

/// Reads entity objects (with their vertex runs) into database entities.
fn read_objects(
    objs: &[(&str, &[DxfPair])],
    db: &mut CadDatabase,
    cx: &mut ReadCx,
) -> Vec<CadEntity> {
    let mut out = Vec::new();
    let mut k = 0;
    while k < objs.len() {
        let (kind, g) = objs[k];
        k += 1;
        // The vertices of an old-style polyline follow it up to its end marker.
        let mut vertices: Vec<&[DxfPair]> = Vec::new();
        if kind == "POLYLINE" {
            while k < objs.len() && objs[k].0 == "VERTEX" {
                vertices.push(objs[k].1);
                k += 1;
            }
            if k < objs.len() && objs[k].0 == "SEQEND" {
                k += 1;
            }
        }
        if int(g, 67).unwrap_or(0) == 1 {
            cx.report.skip(kind);
            continue;
        }
        let layer = db.layer(text(g, 8).unwrap_or("0"));
        let color = match (int(g, 420), int(g, 62)) {
            (Some(c), _) => {
                let c = c as u32;
                CadColor::Rgb([(c >> 16) as u8, (c >> 8) as u8, c as u8])
            }
            (None, Some(0)) => CadColor::ByBlock,
            (None, Some(i)) if (1..=255).contains(&i) => CadColor::Index(i as i16),
            _ => CadColor::ByLayer,
        };
        let Some(kind_value) = read_kind(kind, g, &vertices, cx) else {
            cx.report.skip(kind);
            continue;
        };
        out.push(CadEntity {
            layer,
            color,
            invisible: int(g, 60).unwrap_or(0) == 1,
            linetype: text(g, 6)
                .filter(|n| !n.eq_ignore_ascii_case("ByLayer"))
                .map(str::to_string),
            line_weight: int(g, 370)
                .filter(|w| *w != -1)
                .and_then(|w| i16::try_from(w).ok()),
            linetype_scale: num(g, 48).unwrap_or(1.0),
            kind: kind_value,
        });
    }
    out
}

fn read_kind(kind: &str, g: &[DxfPair], vertices: &[&[DxfPair]], cx: &ReadCx) -> Option<CadKind> {
    Some(match kind {
        "LINE" => CadKind::Line {
            start: point(g, 10),
            end: point(g, 11),
        },
        "CIRCLE" => CadKind::Circle {
            center: point(g, 10),
            radius: num(g, 40)?,
            normal: extrusion(g),
        },
        "ARC" => CadKind::Arc {
            center: point(g, 10),
            radius: num(g, 40)?,
            start_angle: angle(g, 50)?,
            end_angle: angle(g, 51)?,
            normal: extrusion(g),
        },
        "ELLIPSE" => CadKind::Ellipse {
            center: point(g, 10),
            major_axis: {
                let p = point(g, 11);
                Vector3::new(p.x, p.y, p.z)
            },
            normal: extrusion(g),
            ratio: num(g, 40)?,
            start: num(g, 41).unwrap_or(0.0),
            end: num(g, 42).unwrap_or(std::f64::consts::TAU),
        },
        "SPLINE" => spline_kind(g)?,
        "LWPOLYLINE" => {
            let mut vs = Vec::new();
            for p in g {
                match p.code {
                    10 => vs.push(LwVertex {
                        x: p.value.parse().unwrap_or(0.0),
                        y: 0.0,
                        bulge: 0.0,
                    }),
                    20 => {
                        if let Some(v) = vs.last_mut() {
                            v.y = p.value.parse().unwrap_or(0.0);
                        }
                    }
                    42 => {
                        if let Some(v) = vs.last_mut() {
                            v.bulge = p.value.parse().unwrap_or(0.0);
                        }
                    }
                    _ => {}
                }
            }
            CadKind::LwPolyline {
                vertices: vs,
                elevation: num(g, 38).unwrap_or(0.0),
                normal: extrusion(g),
                closed: int(g, 70).unwrap_or(0) & 1 != 0,
            }
        }
        "POLYLINE" => {
            let flags = int(g, 70).unwrap_or(0);
            if flags & 64 != 0 {
                let mut vs = Vec::new();
                let mut faces = Vec::new();
                for v in vertices {
                    let vf = int(v, 70).unwrap_or(0);
                    if vf & 64 != 0 {
                        vs.push(point(v, 10));
                    } else if vf & 128 != 0 {
                        let mut f = [0u32; 4];
                        for (n, code) in (71..=74).enumerate() {
                            f[n] = int(v, code).map_or(0, |i| i.unsigned_abs() as u32);
                        }
                        faces.push(f);
                    }
                }
                CadKind::PolyfaceMesh {
                    vertices: vs,
                    faces,
                }
            } else if flags & 8 != 0 {
                CadKind::Polyline3d {
                    points: vertices.iter().map(|v| point(v, 10)).collect(),
                    closed: flags & 1 != 0,
                }
            } else if flags & (2 | 4 | 16) == 0 {
                CadKind::LwPolyline {
                    vertices: vertices
                        .iter()
                        .map(|v| LwVertex {
                            x: num(v, 10).unwrap_or(0.0),
                            y: num(v, 20).unwrap_or(0.0),
                            bulge: num(v, 42).unwrap_or(0.0),
                        })
                        .collect(),
                    elevation: num(g, 30).unwrap_or(0.0),
                    normal: extrusion(g),
                    closed: flags & 1 != 0,
                }
            } else {
                return None;
            }
        }
        "POINT" => CadKind::Point(point(g, 10)),
        "INSERT" => {
            let name = text(g, 2)?;
            let block = cx
                .block_names
                .iter()
                .position(|b| b.eq_ignore_ascii_case(name))?;
            CadKind::Insert {
                block,
                position: point(g, 10),
                scale: [
                    num(g, 41).unwrap_or(1.0),
                    num(g, 42).unwrap_or(1.0),
                    num(g, 43).unwrap_or(1.0),
                ],
                rotation: angle(g, 50).unwrap_or(0.0),
                normal: extrusion(g),
            }
        }
        _ => return None,
    })
}

/// The group codes a `SPLINE`'s own data may hold; the reader stops taking them at the
/// first other code.
const SPLINE_CODES: [i32; 25] = [
    10, 20, 30, 11, 21, 31, 12, 22, 32, 13, 23, 33, 40, 41, 42, 43, 44, 70, 71, 72, 73, 74, 210,
    220, 230,
];

/// A `SPLINE` as the reader makes it: its own groups follow its `AcDbSpline` subclass
/// marker (without which it is refused) up to the first code they may not hold.
fn spline_kind(g: &[DxfPair]) -> Option<CadKind> {
    let at = g
        .iter()
        .position(|p| p.code == 100 && p.value == "AcDbSpline")?;
    let rest = &g[at + 1..];
    let own = &rest[..rest
        .iter()
        .position(|p| !SPLINE_CODES.contains(&p.code))
        .unwrap_or(rest.len())];
    let mut groups = SplineGroups::default();
    let real = |p: &DxfPair| p.value.parse::<f64>().unwrap_or(0.0);
    for p in own {
        match p.code {
            40 => groups.knots.push(real(p)),
            41 => groups.weights.push(real(p)),
            42 => groups.set_knot_tolerance(real(p)),
            44 => groups.fit_tolerance = real(p),
            70 => groups.flags = int(std::slice::from_ref(p), 70)?,
            71 => {
                groups.degree = int(std::slice::from_ref(p), 71)?;
                if groups.degree < 1 {
                    return None;
                }
            }
            _ => {}
        }
    }
    let xyz = |q: Point3| [q.x, q.y, q.z];
    groups.control_points = coords(own, 10).into_iter().map(xyz).collect();
    groups.fit_points = coords(own, 11).into_iter().map(xyz).collect();
    if let Some(&t) = coords(own, 12).last() {
        groups.start_tangent = xyz(t);
    }
    if let Some(&t) = coords(own, 13).last() {
        groups.end_tangent = xyz(t);
    }
    let read = read_spline(&groups)?;
    Some(spline_entity(&read.curve, read.fit.as_ref(), read.hull))
}

/// The database entity of a spline's curve, the fit data it keeps and whether its control
/// hull is shown.
pub(crate) fn spline_entity(curve: &Curve, fit: Option<&FitData>, hull: bool) -> CadKind {
    let point = |q: [f64; 3]| Point3::new(q[0], q[1], q[2]);
    let (closed, smooth) = closure(curve);
    CadKind::Spline {
        degree: u32::try_from(curve.degree).unwrap_or(u32::MAX),
        knots: curve.knots.clone(),
        control_points: (0..curve.stored.len())
            .map(|i| point(curve.control_point(i)))
            .collect(),
        weighted_points: if curve.rational() {
            curve.stored.iter().map(|&q| point(q)).collect()
        } else {
            Vec::new()
        },
        weights: curve.weights.clone(),
        rational: curve.rational(),
        knot_tolerance: curve.knot_tolerance,
        closed,
        periodic: curve.periodic,
        ends_match: smooth,
        fit: fit.map(|f| SplineFit {
            points: f.points.iter().map(|&q| point(q)).collect(),
            start_tangent: Vector3::new(f.start_tangent[0], f.start_tangent[1], f.start_tangent[2]),
            end_tangent: Vector3::new(f.end_tangent[0], f.end_tangent[1], f.end_tangent[2]),
            tolerance: f.tolerance,
            parameterization: f.parameterization,
        }),
        control_hull: hull,
    }
}

/// The curve a database spline stands for, as the reader would keep it.
#[allow(clippy::too_many_arguments)]
pub(crate) fn spline_curve(
    degree: u32,
    knots: &[f64],
    control_points: &[Point3],
    weighted_points: &[Point3],
    weights: &[f64],
    rational: bool,
    knot_tolerance: f64,
    periodic: bool,
) -> Curve {
    let stored = if weights.is_empty() {
        control_points.iter().map(|q| [q.x, q.y, q.z]).collect()
    } else if weighted_points.len() == control_points.len() {
        weighted_points.iter().map(|q| [q.x, q.y, q.z]).collect()
    } else {
        control_points
            .iter()
            .zip(weights)
            .map(|(q, &w)| [q.x * w, q.y * w, q.z * w])
            .collect()
    };
    Curve {
        degree: degree as usize,
        knots: knots.to_vec(),
        knot_tolerance,
        stored,
        weights: weights.to_vec(),
        rational,
        periodic,
    }
}

/// All points of a coordinate group in order (X codes start a point).
pub(crate) fn coords(g: &[DxfPair], code: i32) -> Vec<Point3> {
    let mut out: Vec<Point3> = Vec::new();
    for p in g {
        let v: f64 = p.value.parse().unwrap_or(0.0);
        if p.code == code {
            out.push(Point3::new(v, 0.0, 0.0));
        } else if p.code == code + 10 {
            if let Some(q) = out.last_mut() {
                q.y = v;
            }
        } else if p.code == code + 20
            && let Some(q) = out.last_mut()
        {
            q.z = v;
        }
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::formats::cad::{CadLayer, DRAWING_CLASSES, LwVertex, drawing_sample};

    /// A database with every entity kind, a block and its reference, an off layer, a
    /// frozen layer, a true-colour entity and an extra linetype.
    pub(crate) fn sample() -> CadDatabase {
        let mut db = CadDatabase::new();
        db.insunits = 4;
        db.surfu = 2;
        db.surfv = 2;
        let outer = db.layer("OUTER_PROFILES");
        let bend = db.layer("BEND");
        db.layers[bend].linetype = "CENTER".into();
        db.layers[bend].color = 1;
        let off = db.layer("Hidden stuff");
        db.layers[off].on = false;
        let frozen = db.layer("Frozen");
        db.layers[frozen].frozen = true;
        db.layers[frozen].plot = false;
        db.layers[frozen].true_color = Some([10, 20, 30]);
        db.layers[frozen].line_weight = 50;
        let z = Vector3::new(0.0, 0.0, 1.0);
        let p = Point3::new;
        let kinds = vec![
            CadKind::Line {
                start: p(0.0, 0.0, 0.0),
                end: p(10.0, 0.1, 0.0),
            },
            CadKind::Circle {
                center: p(5.0, 5.0, 0.0),
                radius: 2.5,
                normal: z,
            },
            CadKind::Arc {
                center: p(-1.0, 2.0, 0.5),
                radius: 1.25,
                start_angle: 0.25,
                end_angle: 2.0,
                normal: Vector3::new(0.0, 0.6, 0.8),
            },
            CadKind::Ellipse {
                center: p(1.0, 1.0, 0.0),
                major_axis: Vector3::new(3.0, 0.0, 0.0),
                normal: z,
                ratio: 0.5,
                start: 0.0,
                end: std::f64::consts::PI,
            },
            CadKind::Spline {
                degree: 2,
                knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                control_points: vec![p(0.0, 0.0, 0.0), p(1.0, 1.0, 0.0), p(2.0, 0.0, 0.0)],
                // As a read keeps them: each control point times its weight.
                weighted_points: vec![
                    p(0.0, 0.0, 0.0),
                    p(
                        std::f64::consts::FRAC_1_SQRT_2,
                        std::f64::consts::FRAC_1_SQRT_2,
                        0.0,
                    ),
                    p(2.0, 0.0, 0.0),
                ],
                weights: vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
                rational: true,
                knot_tolerance: 1e-9,
                closed: false,
                periodic: false,
                ends_match: false,
                fit: None,
                control_hull: false,
            },
            CadKind::LwPolyline {
                vertices: vec![
                    LwVertex {
                        x: 0.0,
                        y: 0.0,
                        bulge: 0.0,
                    },
                    LwVertex {
                        x: 4.0,
                        y: 0.0,
                        bulge: 0.41421356237309503,
                    },
                    LwVertex {
                        x: 6.0,
                        y: 2.0,
                        bulge: 0.0,
                    },
                ],
                elevation: 0.75,
                normal: z,
                closed: true,
            },
            CadKind::Polyline3d {
                points: vec![p(0.0, 0.0, 0.0), p(1.0, 0.0, 1.0), p(1.0, 1.0, 2.0)],
                closed: false,
            },
            CadKind::PolyfaceMesh {
                vertices: vec![
                    p(0.0, 0.0, 0.0),
                    p(1.0, 0.0, 0.0),
                    p(1.0, 1.0, 0.0),
                    p(0.0, 1.0, 0.0),
                ],
                faces: vec![[1, 2, 3, 0], [1, 3, 4, 0]],
            },
            CadKind::Point(p(3.0, 4.0, 5.0)),
        ];
        for (n, kind) in kinds.into_iter().enumerate() {
            let mut e = CadEntity::new(if n % 2 == 0 { outer } else { bend }, kind);
            if n == 1 {
                e.color = CadColor::Rgb([200, 100, 50]);
            }
            if n == 2 {
                e.color = CadColor::Index(3);
            }
            if n == 3 {
                e.color = CadColor::ByBlock;
                e.invisible = true;
            }
            db.entities.push(e);
        }
        db.blocks.push(CadBlock {
            name: "Part 1".into(),
            base: p(0.0, 0.0, 0.0),
            entities: vec![CadEntity::new(
                0,
                CadKind::Line {
                    start: p(0.0, 0.0, 0.0),
                    end: p(1.0, 2.0, 3.0),
                },
            )],
        });
        db.entities.push(CadEntity::new(
            outer,
            CadKind::Insert {
                block: 0,
                position: p(10.0, 20.0, 0.0),
                scale: [1.0, 1.0, 1.0],
                rotation: 0.5,
                normal: z,
            },
        ));
        let _ = CadLayer::new("unused");
        db
    }

    /// Reals at the reference's 2D export precision of 16 places, through its formatter:
    /// the last four are values whose text the reference's own formatter was recorded
    /// giving (fixed, then trailing zeros dropped; exponent form as it is).
    #[test]
    fn reals_print_with_sixteen_places() {
        for (v, want) in [
            (0.0, "0.0"),
            (-0.0, "0.0"),
            (1.0, "1.0"),
            (0.1, "0.1"),
            (-2.5, "-2.5"),
            (1.0 / 3.0, "0.3333333333333333"),
            (1e-17, "0.0"),
            (123456.789, "123456.789"),
            (f64::from_bits(0x4152_719b_76db_6db7), "4834925.857142857"),
            (f64::from_bits(0xc0d1_e0ad_e353_f7cf), "-18306.717"),
            (f64::from_bits(0x3ea9_52ac_5e39_0e9f), "0.0000007546825"),
            (
                f64::from_bits(0x4457_2a69_93c6_e9a5),
                "1.709325000000000E+21",
            ),
        ] {
            assert_eq!(real(v), want, "{:016x}", v.to_bits());
        }
        assert_eq!(real(f64::NAN), "0.0");
    }

    #[test]
    fn a_comment_before_a_section_name_is_skipped() {
        let text = "  0\r\nSECTION\r\n999\r\nnote\r\n  2\r\nENTITIES\r\n  0\r\nLINE\r\n  8\r\n0\r\n 10\r\n0\r\n 20\r\n0\r\n 30\r\n0\r\n 11\r\n5\r\n 21\r\n0\r\n 31\r\n0\r\n  0\r\nENDSEC\r\n  0\r\nEOF\r\n";
        let pairs = parse_pairs(text.as_bytes()).unwrap();
        assert!(pairs.iter().all(|p| p.code != 999));
        assert_eq!(pairs[1].code, 2);
        assert_eq!(pairs[1].value, "ENTITIES");
        let (db, _) = read_dxf(text.as_bytes()).unwrap();
        assert_eq!(db.entities.len(), 1);
    }

    #[test]
    fn pairs_tolerate_crlf_and_a_declared_code_page() {
        let p = parse_pairs(
            b"  0\r\nSECTION\r\n  2\r\nHEADER\r\n  9\r\n$DWGCODEPAGE\r\n  3\r\nANSI_1252\r\n\
              1\r\ncaf\xe9\r\n  0\r\nENDSEC\r\n  0\r\nEOF\r\n",
        )
        .unwrap();
        assert_eq!(p.len(), 7);
        assert_eq!(p[0].code, 0);
        assert_eq!(p[1].value, "HEADER");
        assert_eq!(p[4].value, "caf\u{e9}");
        // Without its end of file group, or its header's end, the reader fails.
        assert!(parse_pairs(b"  0\r\nSECTION\r\n  2\r\nHEADER\r\n  1\r\ncaf\xe9\r\n").is_err());
        assert!(parse_pairs(b"x\ny\n").is_err());
        assert!(read_dxf(b"  0\nEOF\n").is_err());
        // A binary file with no sections is not a drawing; one cut short is malformed.
        assert!(read_dxf(b"AutoCAD Binary DXF\r\n\x1a\0").is_err());
        assert!(parse_pairs(b"AutoCAD Binary DXF\r\n\x1a\0\x0a\x00\x01").is_err());
        assert!(is_layout_block("$MODEL_SPACE") && is_layout_block("*Paper_Space0"));
        assert!(!is_layout_block("Model_Space part"));
    }

    /// The groups of a text DXF as a binary DXF (two-byte codes).
    fn to_binary(pairs: &[DxfPair]) -> Vec<u8> {
        let mut out = BINARY_SENTINEL.to_vec();
        for p in pairs {
            out.extend_from_slice(&(p.code as u16).to_le_bytes());
            let c = p.code;
            let in_ = |a: i32, b: i32| (a..=b).contains(&c);
            if in_(60, 79) || in_(170, 179) || in_(270, 289) || in_(370, 389) {
                out.extend_from_slice(&p.value.parse::<i16>().unwrap().to_le_bytes());
            } else if in_(90, 99) || in_(420, 429) || in_(440, 459) {
                out.extend_from_slice(&p.value.parse::<i32>().unwrap().to_le_bytes());
            } else if in_(10, 59) || in_(110, 149) || in_(210, 239) {
                out.extend_from_slice(&p.value.parse::<f64>().unwrap().to_le_bytes());
            } else if in_(290, 299) {
                out.push(p.value.parse::<u8>().unwrap());
            } else {
                out.extend_from_slice(p.value.as_bytes());
                out.push(0);
            }
        }
        out
    }

    #[test]
    fn a_comment_group_in_a_binary_dxf_fails_the_read() {
        let text = write_dxf(&sample(), CadVersion::R2018);
        let mut pairs = parse_pairs(text.as_bytes()).unwrap();
        let at = pairs
            .iter()
            .position(|p| p.code == 0 && p.value == "LINE")
            .unwrap()
            + 1;
        pairs.insert(
            at,
            DxfPair {
                code: 999,
                value: "note".into(),
            },
        );
        assert!(parse_pairs(&to_binary(&pairs)).is_err());
        assert!(read_dxf(&to_binary(&pairs)).is_err());
    }

    /// The groups of a release-2018 DXF: a header naming the release, then `list`.
    fn pairs_of(list: &[(i32, &str)]) -> Vec<DxfPair> {
        let header = [
            (0, "SECTION"),
            (2, "HEADER"),
            (9, "$ACADVER"),
            (1, "AC1032"),
            (0, "ENDSEC"),
        ];
        header
            .iter()
            .chain(list)
            .map(|&(code, value)| DxfPair {
                code,
                value: value.into(),
            })
            .collect()
    }

    /// Group 430, a colour-book name, is a string in a binary DXF, so the line's
    /// coordinates after it keep their places.
    #[test]
    fn a_colour_name_in_a_binary_dxf_is_read_as_a_string() {
        let pairs = pairs_of(&[
            (0, "SECTION"),
            (2, "ENTITIES"),
            (0, "LINE"),
            (8, "0"),
            (100, "AcDbEntity"),
            (430, "A$BC"),
            (100, "AcDbLine"),
            (10, "1"),
            (20, "2"),
            (30, "0"),
            (11, "5"),
            (21, "6"),
            (31, "0"),
            (0, "ENDSEC"),
            (0, "EOF"),
        ]);
        let bytes = to_binary(&pairs);
        assert!(bytes.windows(5).any(|w| w == b"A$BC\0"));
        let (db, _) = read_dxf(&bytes).unwrap();
        assert_eq!(db.entities.len(), 1);
        let CadKind::Line { start, end } = &db.entities[0].kind else {
            panic!("{:?}", db.entities[0].kind);
        };
        assert_eq!((start.x, start.y, start.z), (1.0, 2.0, 0.0));
        assert_eq!((end.x, end.y, end.z), (5.0, 6.0, 0.0));
    }

    /// A group code the reader has no type for fails the read, text or binary.
    #[test]
    fn a_group_code_the_reader_has_no_type_for_fails_the_read() {
        let pairs = pairs_of(&[
            (0, "SECTION"),
            (2, "ENTITIES"),
            (0, "POINT"),
            (8, "0"),
            (1065, "7"),
            (10, "1"),
            (20, "2"),
            (30, "3"),
            (0, "ENDSEC"),
            (0, "EOF"),
        ]);
        let text: String = pairs
            .iter()
            .map(|p| format!("{:>3}\n{}\n", p.code, p.value))
            .collect();
        assert!(parse_pairs(text.as_bytes()).is_err());
        assert!(read_dxf(&to_binary(&pairs)).is_err());
        // Neither form reads 1050-1059 or 1060-1069, even with a value of the right size:
        // the binary file carries an eight-byte real in the group's place, which reads as
        // a 1040 group.
        let mut string_group = 1065u16.to_le_bytes().to_vec();
        string_group.extend_from_slice(b"7\0");
        let binary = to_binary(&pairs);
        let at = binary.windows(4).position(|w| w == string_group).unwrap();
        let with_code = |code: u16| {
            let mut out = binary[..at].to_vec();
            out.extend_from_slice(&code.to_le_bytes());
            out.extend_from_slice(&7.0f64.to_le_bytes());
            out.extend_from_slice(&binary[at + 4..]);
            out
        };
        assert_eq!(read_dxf(&with_code(1040)).unwrap().0.entities.len(), 1);
        for code in [1050u16, 1059, 1065] {
            let as_text = text.replace("1065\n", &format!("{code}\n"));
            assert!(parse_pairs(as_text.as_bytes()).is_err(), "{code}");
            assert!(read_dxf(&with_code(code)).is_err(), "{code}");
        }
        // The same file without the unread group reads, text or binary.
        let fine: Vec<DxfPair> = pairs.into_iter().filter(|p| p.code != 1065).collect();
        let fine_text: String = fine
            .iter()
            .map(|p| format!("{:>3}\n{}\n", p.code, p.value))
            .collect();
        assert_eq!(read_dxf(fine_text.as_bytes()).unwrap().0.entities.len(), 1);
        assert_eq!(read_dxf(&to_binary(&fine)).unwrap().0.entities.len(), 1);
    }

    /// A layer named with a `\U+` escape is read under the character it stands for, and
    /// the entities naming it the same way land on it.
    #[test]
    fn an_escaped_layer_name_reads_as_its_character() {
        let text = "  0\nSECTION\n  2\nTABLES\n  0\nTABLE\n  2\nLAYER\n  0\nLAYER\n\
                      2\nCaf\\U+00E9\n 70\n0\n 62\n7\n  6\nCONTINUOUS\n  0\nENDTAB\n\
                      0\nENDSEC\n  0\nSECTION\n  2\nENTITIES\n  0\nPOINT\n\
                      8\nCaf\\U+00E9\n 10\n1\n 20\n2\n 30\n3\n  0\nENDSEC\n  0\nEOF\n";
        let (db, _) = read_dxf(text.as_bytes()).unwrap();
        let at = db
            .layers
            .iter()
            .position(|l| l.name == "Café")
            .expect("the layer is named Café");
        assert!(db.layers.iter().all(|l| !l.name.contains('\\')));
        assert_eq!(db.entities.len(), 1);
        assert_eq!(db.entities[0].layer, at);
        // A binary file reads its strings the same way.
        let pairs = pairs_of(&[
            (0, "SECTION"),
            (2, "TABLES"),
            (0, "TABLE"),
            (2, "LAYER"),
            (0, "LAYER"),
            (2, "Caf\\U+00E9"),
            (70, "0"),
            (62, "7"),
            (6, "CONTINUOUS"),
            (0, "ENDTAB"),
            (0, "ENDSEC"),
            (0, "SECTION"),
            (2, "ENTITIES"),
            (0, "POINT"),
            (8, "Caf\\U+00E9"),
            (10, "1"),
            (20, "2"),
            (30, "3"),
            (0, "ENDSEC"),
            (0, "EOF"),
        ]);
        let (db, _) = read_dxf(&to_binary(&pairs)).unwrap();
        let at = db
            .layers
            .iter()
            .position(|l| l.name == "Café")
            .expect("the binary layer is named Café");
        assert!(db.layers.iter().all(|l| !l.name.contains('\\')));
        assert_eq!(db.entities.len(), 1);
        assert_eq!(db.entities[0].layer, at);
    }

    /// A DXF holding one `SPLINE` with the given groups after its subclass marker.
    fn one_spline(groups: &str) -> Vec<CadKind> {
        let text = format!(
            "  0\nSECTION\n  2\nENTITIES\n  0\nSPLINE\n  8\n0\n100\nAcDbEntity\n\
             100\nAcDbSpline\n{groups}  0\nENDSEC\n  0\nEOF\n"
        );
        let (db, _) = read_dxf(text.as_bytes()).unwrap();
        db.entities.into_iter().map(|e| e.kind).collect()
    }

    const FOUR_FIT_POINTS: &str = " 11\n0\n 21\n0\n 31\n0\n 11\n1\n 21\n2\n 31\n0\n\
                                    11\n3\n 21\n1\n 31\n0\n 11\n4\n 21\n3\n 31\n0\n";

    /// The cubic the reader builds through four fit points with free ends, its knots and
    /// control points as its geometry library computes them.
    fn expected_through_four() -> (Vec<u64>, Vec<[u64; 3]>) {
        (
            vec![
                0,
                0,
                0,
                0,
                0x4001_e377_9b97_f4a8,
                0x4011_e377_9b97_f4a8,
                0x401a_d533_6963_eefc,
                0x401a_d533_6963_eefc,
                0x401a_d533_6963_eefc,
                0x401a_d533_6963_eefc,
            ],
            vec![
                [0, 0, 0],
                [0x3fcc_71c7_1c71_c719, 0x3fef_ffff_ffff_fffe, 0],
                [0x3fe5_5555_5555_5553, 0x4007_ffff_ffff_ffff, 0],
                [0x400a_aaaa_aaaa_aaac, 0, 0],
                [0x400e_38e3_8e38_e38f, 0x4000_0000_0000_0000, 0],
                [0x4010_0000_0000_0000, 0x4008_0000_0000_0000, 0],
            ],
        )
    }

    fn bits(kind: &CadKind) -> (Vec<u64>, Vec<[u64; 3]>) {
        let CadKind::Spline {
            degree,
            knots,
            control_points,
            weights,
            ..
        } = kind
        else {
            panic!("not a spline: {kind:?}");
        };
        assert_eq!(*degree, 3);
        assert!(weights.is_empty());
        (
            knots.iter().map(|k| k.to_bits()).collect(),
            control_points
                .iter()
                .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
                .collect(),
        )
    }

    #[test]
    fn a_spline_given_by_fit_points_is_built_through_them() {
        let kinds = one_spline(&format!(
            " 70\n8\n 71\n3\n 72\n0\n 73\n0\n 74\n4\n{FOUR_FIT_POINTS}"
        ));
        assert_eq!(kinds.len(), 1);
        assert_eq!(bits(&kinds[0]), expected_through_four());
    }

    /// The start tangent (12), end tangent (13) and fit tolerance (44) reach the
    /// construction as themselves.
    #[test]
    fn end_tangents_and_fit_tolerance_reach_the_construction() {
        let kinds = one_spline(&format!(
            " 71\n3\n 44\n0.25\n 12\n1\n 22\n0\n 32\n0\n 13\n0\n 23\n1\n 33\n0\n\
             {FOUR_FIT_POINTS}"
        ));
        assert_eq!(kinds.len(), 1);
        let points = [
            [0.0, 0.0, 0.0],
            [1.0, 2.0, 0.0],
            [3.0, 1.0, 0.0],
            [4.0, 3.0, 0.0],
        ];
        let (x, y) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        let as_bits = |(knots, poles): (Vec<f64>, Vec<[f64; 3]>)| {
            (
                knots.iter().map(|k| k.to_bits()).collect::<Vec<_>>(),
                poles
                    .iter()
                    .map(|p| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()])
                    .collect::<Vec<_>>(),
            )
        };
        let built =
            |s, e, t| as_bits(super::super::dxf_fit::spline_through(&points, s, e, t, 0).unwrap());
        let want = built(x, y, 0.25);
        assert_eq!(bits(&kinds[0]), want);
        // each input matters to the result
        assert_ne!(want, built(x, x, 0.25));
        assert_ne!(want, built(y, y, 0.25));
        assert_ne!(want, built(x, y, 0.0));
    }

    /// Fit points win over control points, and the degree group only has to be positive.
    #[test]
    fn fit_points_replace_control_points_and_degree() {
        let kinds = one_spline(&format!(
            " 70\n8\n 71\n2\n 72\n6\n 73\n3\n 74\n4\n\
              40\n0\n 40\n0\n 40\n0\n 40\n1\n 40\n1\n 40\n1\n\
              10\n9\n 20\n9\n 30\n9\n 10\n8\n 20\n8\n 30\n8\n 10\n7\n 20\n7\n 30\n7\n\
             {FOUR_FIT_POINTS}"
        ));
        assert_eq!(kinds.len(), 1);
        assert_eq!(bits(&kinds[0]), expected_through_four());
    }

    /// A spline without a positive degree is not read, whatever else it holds.
    #[test]
    fn a_spline_without_a_degree_is_not_read() {
        assert!(one_spline(FOUR_FIT_POINTS).is_empty());
        assert!(one_spline(&format!(" 71\n0\n{FOUR_FIT_POINTS}")).is_empty());
        assert!(one_spline(&format!(" 71\n-1\n 71\n3\n{FOUR_FIT_POINTS}")).is_empty());
    }

    /// Two fit points the reader takes for one point give no curve.
    #[test]
    fn two_equal_fit_points_give_no_spline() {
        let kinds = one_spline(" 71\n3\n 11\n1\n 21\n1\n 31\n0\n 11\n1\n 21\n1\n 31\n0\n");
        assert!(kinds.is_empty());
    }

    /// A cubic by control points on an open knot vector, as `SPLINE` groups: flag 8
    /// (planar) and 1024 (keep fit data).
    const CONTROL_CUBIC: &str = " 70\n1032\n 71\n3\n 72\n8\n 73\n4\n 74\n0\n 42\n1e-10\n\
                                  40\n0\n 40\n0\n 40\n0\n 40\n0\n\
                                  40\n4\n 40\n4\n 40\n4\n 40\n4\n\
                                  10\n0\n 20\n0\n 30\n0\n 10\n1\n 20\n2\n 30\n0\n\
                                  10\n3\n 20\n2\n 30\n0\n 10\n4\n 20\n0\n 30\n0\n";

    fn control_cubic_groups() -> SplineGroups {
        let mut g = SplineGroups {
            degree: 3,
            flags: 1032,
            knots: vec![0.0, 0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 4.0],
            control_points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 2.0, 0.0],
                [3.0, 2.0, 0.0],
                [4.0, 0.0, 0.0],
            ],
            ..SplineGroups::default()
        };
        g.set_knot_tolerance(1e-10);
        g
    }

    /// A spline by control points is the curve, fit data and closure the reader makes of
    /// its groups.
    #[test]
    fn a_spline_by_control_points_is_what_the_reader_makes_of_it() {
        let kinds = one_spline(CONTROL_CUBIC);
        assert_eq!(kinds.len(), 1);
        let read = read_spline(&control_cubic_groups()).unwrap();
        assert_eq!(
            kinds[0],
            spline_entity(&read.curve, read.fit.as_ref(), read.hull)
        );
        let CadKind::Spline {
            fit,
            knot_tolerance,
            ..
        } = &kinds[0]
        else {
            unreachable!()
        };
        // Below the global knot tolerance, group 42 gives way to it.
        assert_eq!(*knot_tolerance, 1e-9);
        let fit = fit.as_ref().expect("flag 1024 keeps fit data");
        assert_eq!(fit.points.len(), 2);
    }

    /// The spline's own groups end at the first code they may not hold; a subclass
    /// marker is needed before them.
    #[test]
    fn spline_groups_end_at_the_first_other_code() {
        let tail = " 62\n1\n 10\n9\n 20\n9\n 30\n9\n 40\n5\n 71\n2\n";
        assert_eq!(
            one_spline(&format!("{CONTROL_CUBIC}{tail}")),
            one_spline(CONTROL_CUBIC)
        );
        for head in ["  8\n0\n100\nAcDbEntity\n", ""] {
            let text = format!(
                "  0\nSECTION\n  2\nENTITIES\n  0\nSPLINE\n{head}{CONTROL_CUBIC}  0\nENDSEC\n  0\nEOF\n"
            );
            let (db, _) = read_dxf(text.as_bytes()).unwrap();
            assert!(db.entities.is_empty(), "{head:?}");
        }
    }

    /// A cubic whose interior knot is doubled keeps the fit points at its distinct knots,
    /// chord parameterized, but they are not written: its flags say chord with a kink
    /// (4096 and 256) and group 74 is zero.
    #[test]
    fn a_kinked_spline_keeps_its_fit_points_unwritten() {
        let kinds = one_spline(
            " 70\n1024\n 71\n3\n\
              40\n0\n 40\n0\n 40\n0\n 40\n0\n 40\n2\n 40\n2\n\
              40\n4\n 40\n4\n 40\n4\n 40\n4\n\
              10\n0\n 20\n0\n 30\n0\n 10\n1\n 20\n2\n 30\n0\n 10\n3\n 20\n3\n 30\n0\n\
              10\n5\n 20\n3\n 30\n0\n 10\n7\n 20\n2\n 30\n0\n 10\n8\n 20\n0\n 30\n0\n",
        );
        let CadKind::Spline { fit, .. } = &kinds[0] else {
            panic!("{kinds:?}")
        };
        let fit = fit.as_ref().expect("flag 1024 keeps fit data");
        assert_eq!((fit.points.len(), fit.parameterization), (3, 0));
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, kinds[0].clone()));
        let pairs = parse_pairs(write_dxf(&db, CadVersion::R2018).as_bytes()).unwrap();
        let at = pairs
            .iter()
            .position(|p| p.code == 100 && p.value == "AcDbSpline")
            .unwrap();
        let own: Vec<&DxfPair> = pairs[at + 1..].iter().take_while(|p| p.code != 0).collect();
        let value = |code: i32| {
            own.iter()
                .find(|p| p.code == code)
                .map(|p| p.value.as_str())
        };
        let flags: i32 = value(70).unwrap().parse().unwrap();
        assert_eq!(flags & (1024 | 4096 | 256 | 32), 1024 | 4096 | 256);
        assert_eq!(value(74), Some("0"));
        assert!(!own.iter().any(|p| p.code == 11 || p.code == 44));
    }

    /// A rational spline needs a weight for each control point.
    #[test]
    fn a_rational_spline_needs_a_weight_per_control_point() {
        let rational = CONTROL_CUBIC.replacen(" 70\n1032\n", " 70\n1036\n", 1);
        let weights = " 41\n1\n 41\n0.5\n 41\n0.5\n 41\n1\n";
        assert!(one_spline(&rational).is_empty());
        assert!(one_spline(&format!("{rational} 41\n1\n")).is_empty());
        let kinds = one_spline(&format!("{rational}{weights}"));
        let CadKind::Spline {
            weights,
            weighted_points,
            control_points,
            ..
        } = &kinds[0]
        else {
            panic!("{kinds:?}")
        };
        assert_eq!(weights, &[1.0, 0.5, 0.5, 1.0]);
        assert_eq!(control_points[1], Point3::new(1.0, 2.0, 0.0));
        assert_eq!(weighted_points[1], Point3::new(0.5, 1.0, 0.0));
    }

    /// The writer puts the plane's normal before the flags, the flags the curve earns, a
    /// weight after each control point and chord fit data after them.
    #[test]
    fn a_spline_is_written_as_the_writer_derives_it() {
        let kinds = one_spline(&format!(
            "{}{}",
            CONTROL_CUBIC.replacen(" 70\n1032\n", " 70\n1036\n", 1),
            " 41\n1\n 41\n0.5\n 41\n0.5\n 41\n1\n"
        ));
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, kinds[0].clone()));
        let text = write_dxf(&db, CadVersion::R2018);
        let pairs = parse_pairs(text.as_bytes()).unwrap();
        let at = pairs
            .iter()
            .position(|p| p.code == 100 && p.value == "AcDbSpline")
            .unwrap();
        let own: Vec<(i32, &str)> = pairs[at + 1..]
            .iter()
            .take_while(|p| p.code != 0)
            .map(|p| (p.code, p.value.as_str()))
            .collect();
        // Planar (8), rational (4), fit data (1024) by chord (32).
        let head = [
            (210, "0.0"),
            (220, "0.0"),
            (230, "1.0"),
            (70, "1068"),
            (71, "3"),
            (72, "8"),
            (73, "4"),
            (74, "2"),
            (42, "1e-9"),
            (43, "1e-10"),
            (44, "1e-10"),
        ];
        assert_eq!(own[..head.len()], head);
        let codes: Vec<i32> = own[head.len()..].iter().map(|p| p.0).collect();
        let mut want = vec![12, 22, 32, 13, 23, 33];
        want.extend([40; 8]);
        want.extend([10, 20, 30, 41].repeat(4));
        want.extend([11, 21, 31].repeat(2));
        assert_eq!(codes, want);
        // Fit points at the distinct knots: the curve's ends.
        let fit: Vec<(i32, &str)> = own[own.len() - 6..].to_vec();
        assert_eq!(
            fit,
            [
                (11, "0.0"),
                (21, "0.0"),
                (31, "0.0"),
                (11, "4.0"),
                (21, "0.0"),
                (31, "0.0")
            ]
        );
        // Read back, its fit points win: it is the cubic through them, no longer rational.
        let (back, _) = read_dxf(text.as_bytes()).unwrap();
        let CadKind::Spline { weights, fit, .. } = &back.entities[0].kind else {
            panic!("{:?}", back.entities)
        };
        assert!(weights.is_empty());
        assert_eq!(fit.as_ref().map(|f| f.points.len()), Some(2));
    }

    /// A fit-only cubic closing on itself keeps its fit data and its closure: written back,
    /// it is flagged closed and carries its four fit points.
    #[test]
    fn a_fitted_spline_keeps_its_fit_points_and_closure() {
        let kinds = one_spline(
            " 71\n3\n 11\n0\n 21\n0\n 31\n0\n 11\n2\n 21\n1\n 31\n0\n\
              11\n2\n 21\n3\n 31\n0\n 11\n0\n 21\n0\n 31\n0\n",
        );
        let CadKind::Spline { closed, fit, .. } = &kinds[0] else {
            panic!("{kinds:?}")
        };
        assert!(*closed);
        assert_eq!(fit.as_ref().map(|f| f.points.len()), Some(4));
        let mut db = CadDatabase::new();
        db.entities.push(CadEntity::new(0, kinds[0].clone()));
        let pairs = parse_pairs(write_dxf(&db, CadVersion::R2018).as_bytes()).unwrap();
        let at = pairs
            .iter()
            .position(|p| p.code == 100 && p.value == "AcDbSpline")
            .unwrap();
        let value = |code: i32| {
            pairs[at..]
                .iter()
                .find(|p| p.code == code)
                .map(|p| p.value.clone())
        };
        let flags: i32 = value(70).unwrap().parse().unwrap();
        assert_eq!(flags & 1, 1, "closed");
        assert_eq!(flags & (1024 | 32), 1024 | 32, "chord fit points kept");
        assert_eq!(value(74).as_deref(), Some("4"));
        let fit_x: Vec<&str> = pairs[at..]
            .iter()
            .take_while(|p| p.code != 0)
            .filter(|p| p.code == 11)
            .map(|p| p.value.as_str())
            .collect();
        assert_eq!(fit_x, ["0.0", "2.0", "2.0", "0.0"]);
    }

    #[test]
    fn binary_dxf_reads_like_text() {
        let text = write_dxf(&sample(), CadVersion::R2018);
        let pairs = parse_pairs(text.as_bytes()).unwrap();
        let bin = to_binary(&pairs);
        let back = parse_pairs(&bin).unwrap();
        assert_eq!(back.len(), pairs.len());
        let (a, _) = read_dxf(text.as_bytes()).unwrap();
        let (b, report) = read_dxf(&bin).unwrap();
        assert!(report.skipped.is_empty());
        assert_eq!(a, b);
    }

    #[test]
    fn writes_and_reads_back_every_kind() {
        let db = sample();
        let text = write_dxf(&db, CadVersion::R2018);
        std::fs::write(
            std::env::temp_dir().join("cw_translators_dxf_sample.dxf"),
            &text,
        )
        .unwrap();
        assert!(text.contains("$ACADVER\r\n  1\r\nAC1032\r\n"));
        assert!(text.ends_with("  0\r\nEOF\r\n"));
        let (back, report) = read_dxf(text.as_bytes()).unwrap();
        assert!(report.skipped.is_empty(), "{:?}", report.skipped);
        assert_eq!(back.insunits, 4);
        assert_eq!((back.surfu, back.surfv), (2, 2));
        assert_eq!(back.layers, db.layers);
        assert_eq!(back.blocks, db.blocks);
        assert_eq!(back.entities.len(), db.entities.len());
        for (a, b) in back.entities.iter().zip(&db.entities) {
            assert_eq!(a.layer, b.layer);
            assert_eq!(a.color, b.color);
            assert_eq!(a.invisible, b.invisible);
            assert_close(&format!("{:?}", a.kind), &format!("{:?}", b.kind));
        }
        // Written again, the read database gives the same text but in the last digits of
        // its angles, which go through degrees and back.
        assert_close(&write_dxf(&back, CadVersion::R2018), &text);
    }

    /// Two debug forms that agree in everything but the last digits of their numbers
    /// (16 decimal places, angles through degrees).
    fn assert_close(a: &str, b: &str) {
        let split = |s: &str| -> Vec<String> {
            s.split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == 'e'))
                .filter(|t| !t.is_empty())
                .map(str::to_owned)
                .collect()
        };
        let words = |s: &str| -> String { s.chars().filter(|c| c.is_alphabetic()).collect() };
        assert_eq!(words(a), words(b), "{a} / {b}");
        let (na, nb) = (split(a), split(b));
        assert_eq!(na.len(), nb.len(), "{a} / {b}");
        for (x, y) in na.iter().zip(&nb) {
            match (x.parse::<f64>(), y.parse::<f64>()) {
                (Ok(x), Ok(y)) => assert!((x - y).abs() <= 1e-13 * x.abs().max(1.0), "{a} / {b}"),
                _ => assert_eq!(x, y),
            }
        }
    }

    #[test]
    fn handles_are_unique_and_owners_resolve() {
        for db in [sample(), drawing_sample()] {
            handles_resolve(&write_dxf(&db, CadVersion::R2018));
        }
    }

    #[test]
    fn texts_solids_and_images_are_written() {
        let text = write_dxf(&drawing_sample(), CadVersion::R2018);
        let pairs = parse_pairs(text.as_bytes()).unwrap();
        let count = |kind: &str| {
            pairs
                .iter()
                .filter(|p| p.code == 0 && p.value == kind)
                .count()
        };
        assert_eq!(count("TEXT"), 3);
        assert_eq!(count("SOLID"), 2);
        assert_eq!(count("IMAGE"), 3);
        assert_eq!(count("IMAGEDEF"), 2);
        assert_eq!(count("IMAGEDEF_REACTOR"), 3);
        assert_eq!(count("RASTERVARIABLES"), 1);
        for needle in [
            "ACAD_IMAGE_DICT",
            "ACAD_IMAGE_VARS",
            "logo_1",
            "photos/logo.jpg",
        ] {
            assert!(text.contains(needle), "{needle}");
        }
        // The patterned linetype and the entity's own style.
        assert!(text.contains(
            "HIDDEN2\r\n 70\r\n0\r\n  3\r\nHidden (.5x) __ __ __\r\n 72\r\n65\r\n 73\r\n2\r\n"
        ));
        assert!(text.contains("370\r\n35\r\n 48\r\n0.5\r\n"));
        assert!(text.contains("$LTSCALE\r\n 40\r\n2.0\r\n"));
        let (back, _) = read_dxf(text.as_bytes()).unwrap();
        let line = &back.entities[0];
        assert_eq!(line.linetype.as_deref(), Some("HIDDEN2"));
        assert_eq!(line.line_weight, Some(35));
        assert_eq!(line.linetype_scale, 0.5);
    }

    #[test]
    fn layouts_are_written_as_paper_space_blocks() {
        use crate::formats::cad::CadLayout;
        let mut db = drawing_sample();
        let mut ents = std::mem::take(&mut db.entities);
        let images = ents.split_off(7);
        db.layouts = vec![
            CadLayout {
                name: "Sheet1".into(),
                paper: [420.0, 297.0],
                entities: ents,
            },
            CadLayout {
                name: "Sheet2".into(),
                paper: [297.0, 210.0],
                entities: images,
            },
        ];
        let text = write_dxf(&db, CadVersion::R2018);
        handles_resolve(&text);
        for needle in [
            "$TILEMODE\r\n 70\r\n0\r\n",
            "  2\r\n*Paper_Space0\r\n",
            "  1\r\nSheet1\r\n",
            "  1\r\nSheet2\r\n",
        ] {
            assert!(text.contains(needle), "{needle}");
        }
        assert!(!text.contains("Layout1"));
        let pairs = parse_pairs(text.as_bytes()).unwrap();
        let paper = pairs
            .windows(2)
            .filter(|w| w[0].code == 67 && w[1].code == 8)
            .count();
        // Seven entities on the active sheet, three images on the other, and the two
        // paper-space block frames.
        assert_eq!(paper, 7 + 3 + 2 + 2);
    }

    fn handles_resolve(text: &str) {
        let pairs = parse_pairs(text.as_bytes()).unwrap();
        let seed = pairs
            .windows(2)
            .find(|w| w[0].code == 9 && w[0].value == "$HANDSEED")
            .map(|w| u64::from_str_radix(&w[1].value, 16).unwrap())
            .unwrap();
        let mut seen = std::collections::BTreeSet::new();
        for (i, p) in pairs.iter().enumerate() {
            if i < 2 || !(p.code == 5 || p.code == 105) {
                continue;
            }
            let object_start = pairs[i - 1].code == 0
                || (pairs[i - 1].code == 2
                    && pairs[i - 2].code == 0
                    && pairs[i - 2].value == "TABLE");
            if (p.code == 5 || p.code == 105) && object_start {
                let h = u64::from_str_radix(&p.value, 16).unwrap();
                assert!(h > 0 && h < seed, "handle {h:X} against seed {seed:X}");
                assert!(seen.insert(h), "handle {h:X} twice");
            }
        }
        for p in &pairs {
            if matches!(p.code, 330 | 340 | 350 | 390) && p.value != "0" {
                let h = u64::from_str_radix(&p.value, 16).unwrap();
                assert!(seen.contains(&h), "reference {} {h:X} unresolved", p.code);
            }
        }
    }

    const ALL: [CadVersion; 4] = [
        CadVersion::R2007,
        CadVersion::R2010,
        CadVersion::R2013,
        CadVersion::R2018,
    ];

    /// The objects of the OBJECTS section by handle: kind and groups.
    fn objects_by_handle(pairs: &[DxfPair]) -> BTreeMap<u64, (&str, &[DxfPair])> {
        let body = sections(pairs)
            .into_iter()
            .find(|(n, _)| *n == "OBJECTS")
            .unwrap()
            .1;
        objects_of(body)
            .into_iter()
            .map(|(kind, g)| {
                let h = u64::from_str_radix(text(g, 5).unwrap(), 16).unwrap();
                (h, (kind, g))
            })
            .collect()
    }

    /// A dictionary's entries: each name (3) and the handle it names (350).
    fn entries(g: &[DxfPair]) -> Vec<(String, u64)> {
        g.windows(2)
            .filter(|w| w[0].code == 3 && w[1].code == 350)
            .map(|w| {
                (
                    w[0].value.clone(),
                    u64::from_str_radix(&w[1].value, 16).unwrap(),
                )
            })
            .collect()
    }

    use std::collections::BTreeMap;

    /// Every default dictionary of a new drawing, in every release: its entries name
    /// objects of the right kind that it owns.
    #[test]
    fn objects_section_holds_the_default_dictionaries() {
        for v in ALL {
            let text_out = write_dxf(&sample(), v);
            let pairs = parse_pairs(text_out.as_bytes()).unwrap();
            let objs = objects_by_handle(&pairs);
            let (_, root) = objs
                .values()
                .find(|(k, g)| *k == "DICTIONARY" && text(g, 330) == Some("0"))
                .unwrap();
            let named = entries(root);
            let keys: Vec<&str> = named.iter().map(|(n, _)| n.as_str()).collect();
            assert_eq!(
                keys,
                [
                    "ACAD_COLOR",
                    "ACAD_DETAILVIEWSTYLE",
                    "ACAD_GROUP",
                    "ACAD_LAYOUT",
                    "ACAD_MATERIAL",
                    "ACAD_MLEADERSTYLE",
                    "ACAD_MLINESTYLE",
                    "ACAD_PLOTSETTINGS",
                    "ACAD_PLOTSTYLENAME",
                    "ACAD_SCALELIST",
                    "ACAD_SECTIONVIEWSTYLE",
                    "ACAD_TABLESTYLE",
                    "ACAD_VISUALSTYLE",
                    "AcDbVariableDictionary",
                ]
            );
            let view = [crate::formats::view_styles::view_style_name(
                sample().measurement != 0,
            )];
            let want: [(&str, &str, &[&str], &str); 14] = [
                ("ACAD_COLOR", "DICTIONARY", &[], ""),
                (
                    "ACAD_DETAILVIEWSTYLE",
                    "DICTIONARY",
                    &view,
                    "ACDBDETAILVIEWSTYLE",
                ),
                ("ACAD_GROUP", "DICTIONARY", &[], ""),
                ("ACAD_LAYOUT", "DICTIONARY", &["Layout1", "Model"], "LAYOUT"),
                (
                    "ACAD_MATERIAL",
                    "DICTIONARY",
                    &DEFAULT_MATERIALS,
                    "MATERIAL",
                ),
                (
                    "ACAD_MLEADERSTYLE",
                    "DICTIONARY",
                    &["Standard"],
                    "MLEADERSTYLE",
                ),
                ("ACAD_MLINESTYLE", "DICTIONARY", &["Standard"], "MLINESTYLE"),
                ("ACAD_PLOTSETTINGS", "DICTIONARY", &[], ""),
                (
                    "ACAD_PLOTSTYLENAME",
                    "ACDBDICTIONARYWDFLT",
                    &["Normal"],
                    "ACDBPLACEHOLDER",
                ),
                (
                    "ACAD_SCALELIST",
                    "DICTIONARY",
                    &[
                        // in the dictionary's key order
                        "A0", "A1", "A10", "A11", "A12", "A13", "A14", "A15", "A16", "A2", "A3",
                        "A4", "A5", "A6", "A7", "A8", "A9",
                    ],
                    "SCALE",
                ),
                (
                    "ACAD_SECTIONVIEWSTYLE",
                    "DICTIONARY",
                    &view,
                    "ACDBSECTIONVIEWSTYLE",
                ),
                ("ACAD_TABLESTYLE", "DICTIONARY", &["Standard"], "TABLESTYLE"),
                (
                    "ACAD_VISUALSTYLE",
                    "DICTIONARY",
                    &crate::formats::visual_styles::SORTED_KEYS,
                    "VISUALSTYLE",
                ),
                (
                    "AcDbVariableDictionary",
                    "DICTIONARY",
                    &[
                        "CANNOSCALE",
                        "CMLEADERSTYLE",
                        "CTABLESTYLE",
                        "CVIEWDETAILSTYLE",
                        "CVIEWSECTIONSTYLE",
                    ],
                    "DICTIONARYVAR",
                ),
            ];
            for ((name, dh), (wname, wkind, wentries, wtarget)) in named.iter().zip(want) {
                assert_eq!(name, wname);
                let (kind, g) = objs[dh];
                assert_eq!(kind, wkind, "{v:?} {name}");
                let e = entries(g);
                let names: Vec<&str> = e.iter().map(|(n, _)| n.as_str()).collect();
                assert_eq!(names, wentries, "{v:?} {name}");
                for (n, h) in &e {
                    let (k, tg) = objs[h];
                    assert_eq!(k, wtarget, "{v:?} {name}/{n}");
                    let owner = u64::from_str_radix(text(tg, 330).unwrap(), 16).unwrap();
                    assert_eq!(owner, *dh, "owner of {name}/{n}");
                }
            }
        }
    }

    /// The classes, the current material and the style objects' values, in every
    /// release.
    #[test]
    fn style_objects_and_classes_are_written() {
        for v in ALL {
            let text_out = write_dxf(&sample(), v);
            let pairs = parse_pairs(text_out.as_bytes()).unwrap();
            let classes = sections(&pairs)
                .into_iter()
                .find(|(n, _)| *n == "CLASSES")
                .unwrap()
                .1;
            let listed: Vec<(&str, &str, i64)> = objects_of(classes)
                .into_iter()
                .map(|(k, g)| {
                    assert_eq!(k, "CLASS");
                    (
                        text(g, 1).unwrap(),
                        text(g, 3).unwrap(),
                        int(g, 91).unwrap(),
                    )
                })
                .collect();
            assert_eq!(listed.len(), DRAWING_CLASSES.len());
            let objs = objects_by_handle(&pairs);
            for (c, (dxf, app, count)) in DRAWING_CLASSES.iter().zip(&listed) {
                assert_eq!((c.dxf, c.app), (*dxf, *app));
                let n = objs.values().filter(|(k, _)| *k == c.dxf).count();
                assert_eq!(n as i64, *count, "{v:?} count of {dxf}");
            }

            let material = pairs
                .windows(2)
                .find(|w| w[0].code == 9 && w[0].value == "$CMATERIAL")
                .map(|w| u64::from_str_radix(&w[1].value, 16).unwrap())
                .unwrap();
            assert_eq!(objs[&material].0, "MATERIAL");
            assert_eq!(text(objs[&material].1, 1), Some("ByLayer"));

            let of = |kind: &str| -> Vec<&[DxfPair]> {
                objs.values()
                    .filter(|(k, _)| *k == kind)
                    .map(|(_, g)| *g)
                    .collect()
            };
            for g in of("MATERIAL") {
                assert_eq!(int(g, 91), Some(i64::from(0xc2ff_ffffu32 as i32)));
                assert_eq!(int(g, 94), Some(63));
                assert_eq!(g.iter().filter(|p| p.code == 43).count(), 16);
            }
            let scales = of("SCALE");
            for (g, sc) in scales.iter().zip(default_scales(sample().measurement != 0)) {
                assert_eq!(text(g, 300), Some(sc.name));
                assert_eq!(num(g, 140), Some(sc.paper_units));
                assert_eq!(num(g, 141), Some(sc.drawing_units));
            }
            let vars: Vec<&str> = of("DICTIONARYVAR")
                .iter()
                .map(|g| text(g, 1).unwrap())
                .collect();
            let want: Vec<&str> = default_variables(sample().measurement != 0)
                .iter()
                .map(|v| v.1)
                .collect();
            assert_eq!(vars, want);
            let metric = sample().measurement != 0;
            let sv = section_view_style(metric);
            let g = of("ACDBSECTIONVIEWSTYLE")[0];
            assert_eq!(text(g, 3), Some(sv.name));
            assert_eq!(int(g, 290), Some(1));
            let own = g
                .iter()
                .position(|p| p.value == "AcDbSectionViewStyle")
                .unwrap();
            assert_eq!(text(&g[..own], 300).is_some(), v == CadVersion::R2018);
            let markers: Vec<&str> = g
                .iter()
                .filter(|p| p.code == 100)
                .map(|p| p.value.as_str())
                .collect();
            assert_eq!(markers, ["AcDbModelDocViewStyle", "AcDbSectionViewStyle"]);
            let sub = g
                .iter()
                .position(|p| p.value == "AcDbSectionViewStyle")
                .unwrap();
            let body = &g[sub + 1..];
            let codes: Vec<i32> = body.iter().map(|p| p.code).collect();
            assert_eq!(&codes[..5], [70, 71, 90, 71, 340]);
            assert_eq!(int(body, 90), Some(i64::from(sv.flags)));
            let strings: Vec<&str> = body
                .iter()
                .filter(|p| p.code == 300)
                .map(|p| p.value.as_str())
                .collect();
            assert_eq!(strings, [sv.excluded_letters, sv.label_pattern, "ANSI31"]);
            let colors: Vec<&str> = body
                .iter()
                .filter(|p| p.code == 62)
                .map(|p| p.value.as_str())
                .collect();
            assert_eq!(colors, ["256", "256", "256", "256", "256", "256", "257"]);
            assert_eq!(body.iter().filter(|p| p.code == 40).count(), 10 + 6);
            let dv = detail_view_style(metric);
            let g = of("ACDBDETAILVIEWSTYLE")[0];
            assert_eq!(text(g, 3), Some(dv.name));
            let sub = g
                .iter()
                .position(|p| p.value == "AcDbDetailViewStyle")
                .unwrap();
            let body = &g[sub + 1..];
            assert_eq!(
                body.iter().filter(|p| p.code == 340).count(),
                6,
                "two texts, the arrow and three lines"
            );
            assert_eq!(int(body, 280), Some(i64::from(dv.identifier_placement)));
            assert_eq!(
                body.iter()
                    .filter(|p| p.code == 300)
                    .map(|p| p.value.as_str())
                    .next_back(),
                Some(dv.label_pattern)
            );
            let ml = of("MLEADERSTYLE")[0];
            assert_eq!(int(ml, 179), Some(2));
            assert_eq!(num(ml, 45), Some(STANDARD_MLEADER_STYLE.text_height));
            assert_eq!(num(ml, 143), Some(STANDARD_MLEADER_STYLE.break_size));
            let ts = of("TABLESTYLE")[0];
            assert_eq!(text(ts, 3), Some("Standard"));
            assert_eq!(ts.iter().filter(|p| p.code == 7).count(), 3, "three rows");
            let vs = of("VISUALSTYLE")[0];
            assert_eq!(text(vs, 2), Some("Flat"));
            let props = vs.iter().filter(|p| p.code == 176).count();
            let want_props = match v {
                CadVersion::R2007 => 0,
                CadVersion::R2010 => 28,
                _ => 58,
            };
            assert_eq!(props, want_props, "{v:?} property operations");
        }
    }

    /// Writes the sample drawing of every release into the directory named by
    /// `CW_DXF_SAMPLE_DIR`, for checking with other readers; nothing otherwise.
    #[test]
    fn dxf_dump_samples_when_asked() {
        let Some(dir) = std::env::var_os("CW_DXF_SAMPLE_DIR") else {
            return;
        };
        for v in ALL {
            let path = std::path::Path::new(&dir).join(format!("sample_{}.dxf", v.acadver()));
            std::fs::write(path, write_dxf(&sample(), v)).unwrap();
        }
    }
}
