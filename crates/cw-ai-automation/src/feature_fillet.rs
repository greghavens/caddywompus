//! The fillet feature of the validation library (§11.3): which faces can be fillet
//! faces, the radius a fillet face has, the edges a fillet rounds and the fillet's
//! own checks.

use std::collections::HashMap;
use std::f64::consts::PI;

use crate::fr_feature::FrFeature;
use crate::recognition::flags;
use crate::recognition_geometry::Kernel;
use crate::recognition_geometry::{
    EQUAL_POINT, EQUAL_VECTOR, Line, Plane, biparallel, circular_edge_definition, curve_type,
    cylinder_radius, distance, dot, elliptical_arc_radius, equivalent_double_values,
    is_exterior_cylinder_face, is_exterior_sphere_face, is_exterior_torus_face,
    is_perpendicular_to, line_of_edge, next_face, normalize, plane_of, points_equal, sub,
    surface_type, two_arcs_co_circle, two_edges_co_line, two_fr_line_intersection,
    two_fr_plane_intersection, two_line_intersection, two_plane_intersection,
};

/// The role of a fillet face on a cylinder, cone or spline.
const FILLET_FACE: i32 = 301;

/// A constant-radius edge of a fillet: the two faces it joins, the fillet face that
/// rounds it, and the radius.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ConstantRadiusEdge {
    /// The first face the fillet joins.
    pub face1: Option<usize>,
    /// The second face the fillet joins.
    pub face2: Option<usize>,
    /// The fillet face.
    pub fillet_face: Option<usize>,
    /// The radius.
    pub radius: f64,
}

impl ConstantRadiusEdge {
    /// `getASMEdge`: the edge of the body with faces `body_faces` this fillet
    /// rounded off.
    #[must_use]
    pub fn get_asm_edge(&self, k: &dyn Kernel, body_faces: &[usize]) -> Option<usize> {
        get_fillet_edge(k, body_faces, self.face1, self.face2, self.fillet_face)
    }
}

/// `getFilletEdge`: the edge of the body with faces `body_faces` where the faces
/// matching `face1` and `face2` meet, which a fillet face rounds off. The two body
/// faces are found at the middles of the fillet face's edges with `face1` and
/// `face2`, or failing that at the faces' own points. Without a fillet face the
/// first edge joining the two is taken; with one, the first touching it, else the
/// nearest to it.
#[must_use]
pub fn get_fillet_edge(
    k: &dyn Kernel,
    body_faces: &[usize],
    face1: Option<usize>,
    face2: Option<usize>,
    fillet_face: Option<usize>,
) -> Option<usize> {
    use crate::recognition_geometry::{
        edge_middle_position, equivalent_double_values, face_face_intersection, locate_face_by_pos,
    };
    let (face1, face2) = (face1?, face2?);
    let mut located = None;
    if let Some(ff) = fillet_face
        && let (Some(e1), Some(e2)) = (
            face_face_intersection(k, ff, face1),
            face_face_intersection(k, ff, face2),
        )
    {
        let g1 = locate_face_by_pos(k, edge_middle_position(k, e1), body_faces);
        let g2 = locate_face_by_pos(k, edge_middle_position(k, e2), body_faces);
        if let (Some(g1), Some(g2)) = (g1, g2) {
            located = Some((g1, g2));
        }
    }
    let (g1, g2) = match located {
        Some(g) => g,
        None => {
            let g1 = locate_face_by_pos(k, k.face_point(face1), body_faces)?;
            let g2 = locate_face_by_pos(k, k.face_point(face2), body_faces)?;
            (g1, g2)
        }
    };
    let mut best: Option<(usize, f64)> = None;
    for e in k.face_edges(g1) {
        let faces = k.edge_faces(e);
        if faces.len() != 2
            || !((faces[0] == g1 && faces[1] == g2) || (faces[0] == g2 && faces[1] == g1))
        {
            continue;
        }
        let Some(ff) = fillet_face else {
            return Some(e);
        };
        let d = k.edge_face_distance(e, ff);
        if equivalent_double_values(d, 0.0) {
            return Some(e);
        }
        if best.is_some_and(|(_, bd)| d - bd >= -1e-6) {
            continue;
        }
        best = Some((e, d));
    }
    best.map(|(e, _)| e)
}

/// A point of a variable-radius edge: two entity references and two values.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VariableRadiusPoint {
    /// The first reference.
    pub first: Option<usize>,
    /// The second reference.
    pub second: Option<usize>,
    /// The first value.
    pub value1: f64,
    /// The second value.
    pub value2: f64,
}

/// A variable-radius edge of a fillet: the two faces it joins, the radii at its
/// ends and the points between.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VariableRadiusEdge {
    /// The first face the fillet joins.
    pub face1: Option<usize>,
    /// The second face the fillet joins.
    pub face2: Option<usize>,
    /// The radius at the start.
    pub start_radius: f64,
    /// The radius at the end.
    pub end_radius: f64,
    /// The points between.
    pub points: Vec<VariableRadiusPoint>,
}

/// A recognised fillet.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureFillet {
    /// The base feature.
    pub base: FrFeature,
    /// The constant-radius edges, in insertion order.
    pub constant_radius_edges: Vec<ConstantRadiusEdge>,
    /// The variable-radius edges, in insertion order.
    pub variable_radius_edges: Vec<VariableRadiusEdge>,
    /// The faces under each radius, by ascending radius; radii within 1e-6 of each
    /// other share an entry.
    pub faces_by_radius: Vec<(f64, Vec<usize>)>,
    /// The five fillet options, in `setFilletOptions` order.
    pub options: [bool; 5],
}

impl Default for FeatureFillet {
    fn default() -> Self {
        Self::new()
    }
}

/// Whether radius `a` orders before radius `b`: smaller by more than 1e-6.
fn radius_less(a: f64, b: f64) -> bool {
    a < b && (a - b).abs() > 1e-6
}

impl FeatureFillet {
    /// An empty fillet: no edges, options off, off, off, on, on.
    #[must_use]
    pub fn new() -> Self {
        Self {
            base: FrFeature::new(flags::FILLET as i32),
            constant_radius_edges: Vec::new(),
            variable_radius_edges: Vec::new(),
            faces_by_radius: Vec::new(),
            options: [false, false, false, true, true],
        }
    }

    /// `GetFilletType`: 1 when the fillet has no constant-radius edge, else 0.
    #[must_use]
    pub fn get_fillet_type(&self) -> i32 {
        i32::from(self.constant_radius_edges.is_empty())
    }

    /// `GetRadiusVec`: the first constant radius; without one, the end radii of the
    /// first variable-radius edge followed by the two values of each of its points.
    #[must_use]
    pub fn get_radius_vec(&self) -> Vec<f64> {
        if let Some(c) = self.constant_radius_edges.first() {
            return vec![c.radius];
        }
        let Some(v) = self.variable_radius_edges.first() else {
            return Vec::new();
        };
        let mut out = vec![v.start_radius, v.end_radius];
        for p in &v.points {
            out.push(p.value1);
            out.push(p.value2);
        }
        out
    }

    /// `getFilletOptions`.
    #[must_use]
    pub fn get_fillet_options(&self) -> [bool; 5] {
        self.options
    }

    /// `setFilletOptions`.
    pub fn set_fillet_options(&mut self, a: bool, b: bool, c: bool, d: bool, e: bool) {
        self.options = [a, b, c, d, e];
    }

    /// `clearFilletEdgeRadiusList`: drops every constant- and variable-radius edge.
    pub fn clear_fillet_edge_radius_list(&mut self) {
        self.constant_radius_edges.clear();
        self.variable_radius_edges.clear();
    }

    /// `insertConstantRadiusEdge` of a record.
    pub fn insert_constant_radius_edge(&mut self, edge: ConstantRadiusEdge) {
        self.constant_radius_edges.push(edge);
    }

    /// `insertConstantRadiusEdge` of a kernel edge: needs exactly two faces at it.
    pub fn insert_constant_radius_edge_from_edge(
        &mut self,
        k: &dyn Kernel,
        edge: usize,
        radius: f64,
    ) -> bool {
        let faces = k.edge_faces(edge);
        if faces.len() != 2 {
            return false;
        }
        self.constant_radius_edges.push(ConstantRadiusEdge {
            face1: Some(faces[0]),
            face2: Some(faces[1]),
            fillet_face: None,
            radius,
        });
        true
    }

    /// `insertConstantRadiusEdge` of two faces, a radius and a fillet face: needs
    /// both faces.
    pub fn insert_constant_radius_edge_from_faces(
        &mut self,
        face1: Option<usize>,
        face2: Option<usize>,
        radius: f64,
        fillet_face: Option<usize>,
    ) -> bool {
        if face1.is_none() || face2.is_none() {
            return false;
        }
        self.constant_radius_edges.push(ConstantRadiusEdge {
            face1,
            face2,
            fillet_face,
            radius,
        });
        true
    }

    /// `insertVariableRadiusEdge` of a record.
    pub fn insert_variable_radius_edge(&mut self, edge: VariableRadiusEdge) {
        self.variable_radius_edges.push(edge);
    }

    /// `insertVariableRadiusEdge` of a kernel edge: needs exactly two faces at it.
    pub fn insert_variable_radius_edge_from_edge(
        &mut self,
        k: &dyn Kernel,
        edge: usize,
        start_radius: f64,
        end_radius: f64,
    ) -> bool {
        let faces = k.edge_faces(edge);
        if faces.len() != 2 {
            return false;
        }
        self.variable_radius_edges.push(VariableRadiusEdge {
            face1: Some(faces[0]),
            face2: Some(faces[1]),
            start_radius,
            end_radius,
            points: Vec::new(),
        });
        true
    }

    /// `insertVariableRadiusEdge` of two faces and two radii: needs both faces.
    pub fn insert_variable_radius_edge_from_faces(
        &mut self,
        face1: Option<usize>,
        face2: Option<usize>,
        start_radius: f64,
        end_radius: f64,
    ) -> bool {
        if face1.is_none() || face2.is_none() {
            return false;
        }
        self.variable_radius_edges.push(VariableRadiusEdge {
            face1,
            face2,
            start_radius,
            end_radius,
            points: Vec::new(),
        });
        true
    }

    /// `getConstantRadiusEdge`: the record of a fillet face whose two side faces are
    /// found, with radius 0.
    #[must_use]
    pub fn get_constant_radius_edge(
        &self,
        k: &dyn Kernel,
        face: usize,
    ) -> Option<ConstantRadiusEdge> {
        let (a, b) = self.get_fillet_side_faces(k, face);
        if a.is_none() || b.is_none() {
            return None;
        }
        Some(ConstantRadiusEdge {
            face1: a,
            face2: b,
            fillet_face: Some(face),
            radius: 0.0,
        })
    }

    /// `GetVariableRadiusEdge`: the record of a fillet face whose two side faces are
    /// found, with radii 0.
    #[must_use]
    pub fn get_variable_radius_edge(
        &self,
        k: &dyn Kernel,
        face: usize,
    ) -> Option<VariableRadiusEdge> {
        let (a, b) = self.get_fillet_side_faces(k, face);
        if a.is_none() || b.is_none() {
            return None;
        }
        Some(VariableRadiusEdge {
            face1: a,
            face2: b,
            ..VariableRadiusEdge::default()
        })
    }

    /// `getFilletSideFaces`: the faces across the two side edges of a fillet face.
    #[must_use]
    pub fn get_fillet_side_faces(
        &self,
        k: &dyn Kernel,
        face: usize,
    ) -> (Option<usize>, Option<usize>) {
        let (mut a, mut b) = (None, None);
        match surface_type(k, face) {
            1 => {
                for e in k.face_edges(face) {
                    match curve_type(k, e) {
                        3 => {
                            if k.ellipse_arc_sweep_angle(e) - PI >= -1e-6 {
                                return (None, None);
                            }
                        }
                        1 if k.is_edge_tangent(e) => match a {
                            None => a = Some(e),
                            Some(first) => {
                                if !two_edges_co_line(k, first, e) {
                                    b = Some(e);
                                    break;
                                }
                            }
                        },
                        _ => {}
                    }
                }
            }
            3 => self.get_side_edges_for_cone(k, face, &mut a, &mut b),
            5 => self.get_side_edges_for_torus(k, face, &mut a, &mut b),
            7 => self.get_side_edges_bspline(k, face, &mut a, &mut b),
            _ => return (None, None),
        }
        let (Some(a), Some(b)) = (a, b) else {
            return (None, None);
        };
        let across = |e: usize| k.edge_faces(e).into_iter().rfind(|f| *f != face);
        (across(a), across(b))
    }

    /// `getSideEdgesForCylinder`: the first tangent straight edge, then the first
    /// one not on its line; an arc of at least a half turn clears both.
    pub fn get_side_edges_for_cylinder(
        &self,
        k: &dyn Kernel,
        face: usize,
        a: &mut Option<usize>,
        b: &mut Option<usize>,
    ) {
        for e in k.face_edges(face) {
            match curve_type(k, e) {
                3 => {
                    if k.ellipse_arc_sweep_angle(e) - PI >= -1e-6 {
                        *a = None;
                        *b = None;
                    }
                }
                1 if k.is_edge_tangent(e) => match *a {
                    None => *a = Some(e),
                    Some(first) => {
                        if b.is_none() && !two_edges_co_line(k, first, e) {
                            *b = Some(e);
                        }
                    }
                },
                _ => {}
            }
        }
    }

    /// `getSideEdgesForCone`: the same as on a cylinder.
    pub fn get_side_edges_for_cone(
        &self,
        k: &dyn Kernel,
        face: usize,
        a: &mut Option<usize>,
        b: &mut Option<usize>,
    ) {
        self.get_side_edges_for_cylinder(k, face, a, b);
    }

    /// `getSideEdgesForTorus`: the first tangent circle about the torus axis, then
    /// the first such circle not on the same circle.
    pub fn get_side_edges_for_torus(
        &self,
        k: &dyn Kernel,
        face: usize,
        a: &mut Option<usize>,
        b: &mut Option<usize>,
    ) {
        let Some(torus) = k.torus_info(face) else {
            return;
        };
        for e in k.face_edges(face) {
            if !k.is_edge_tangent(e) || !k.is_edge_circular(e) {
                continue;
            }
            let normal = circular_edge_definition(k, e).map_or([0.0; 3], |c| c.1);
            if !biparallel(torus.axis, normal, 1e-6) {
                continue;
            }
            match *a {
                None => *a = Some(e),
                Some(first) => {
                    if b.is_none() && !two_arcs_co_circle(k, e, first) {
                        *b = Some(e);
                    }
                }
            }
        }
    }

    /// `getSideEdgesBSpline`: on a face of more than three edges whose circular arcs
    /// differ in radius, none; else the first two tangent edges whose faces are not
    /// both the fillet's.
    pub fn get_side_edges_bspline(
        &self,
        k: &dyn Kernel,
        face: usize,
        a: &mut Option<usize>,
        b: &mut Option<usize>,
    ) {
        let edges = k.face_edges(face);
        let n = edges.len();
        let mut best_edge: Option<usize> = None;
        let mut best = 0.0;
        for e in &edges {
            let c = curve_type(k, *e);
            if k.edge_faces(*e).len() == 1 || (c != 3 && c != 5) {
                continue;
            }
            if n == 3 {
                let r = elliptical_arc_radius(k, *e).unwrap_or(0.0);
                if best < r {
                    best_edge = Some(*e);
                    best = r;
                }
            } else if c == 3 && n > 3 {
                let r = elliptical_arc_radius(k, *e).unwrap_or(0.0);
                if best_edge.is_none() {
                    best = r;
                    best_edge = Some(*e);
                }
                if !equivalent_double_values(best, r) {
                    return;
                }
            }
        }
        for e in edges {
            if !k.is_edge_tangent(e) {
                continue;
            }
            let faces = k.edge_faces(e);
            if faces.len() != 2 || (self.base.contains(faces[0]) && self.base.contains(faces[1])) {
                continue;
            }
            if a.is_some() {
                *b = Some(e);
                return;
            }
            *a = Some(e);
        }
    }

    /// `getFilletFaceRadius`: the radius of a fillet face, or on a spline the radius
    /// of a neighbouring fillet face of this fillet.
    pub fn get_fillet_face_radius(
        &self,
        k: &dyn Kernel,
        face: usize,
        r1: &mut f64,
        r2: &mut f64,
    ) -> bool {
        *r1 = 0.0;
        *r2 = 0.0;
        if get_non_spline_face_radius(k, face, r1, r2) {
            return true;
        }
        if !k.is_face_conical(face) && !k.is_face_spline(face) {
            return false;
        }
        if get_cone_bspline_face_radius(k, face, r1, r2) {
            return true;
        }
        if !k.is_face_spline(face) {
            return false;
        }
        for e in k.face_edges(face) {
            let nf = next_face(k, e, face).unwrap_or(face);
            if self.base.contains(nf) && !k.is_face_spline(nf) {
                let d = get_face_single_radius(k, nf);
                if !equivalent_double_values(d, 0.0) {
                    *r1 = d;
                    return true;
                }
            }
        }
        false
    }

    /// `SplitFeature`: with more than one radius, moves the faces of the first radius
    /// other than `radius` into a new constant-radius fillet and returns it.
    pub fn split_feature(&mut self, radius: f64) -> Option<FeatureFillet> {
        if self.faces_by_radius.len() == 1 {
            return None;
        }
        let (key, faces) = self
            .faces_by_radius
            .iter()
            .find(|(key, _)| !equivalent_double_values(radius.abs(), key.abs()))?
            .clone();
        let mut split = FeatureFillet::new();
        split.insert_constant_radius_edge(ConstantRadiusEdge {
            radius: key,
            ..ConstantRadiusEdge::default()
        });
        for f in faces {
            self.base.remove_face(f);
            split.base.add_face(f, FILLET_FACE);
        }
        Some(split)
    }

    /// `validateFeature`: turns away the faces that cannot be fillet faces, and a
    /// lone sphere; valid while a face is left.
    pub fn validate_feature(&mut self, k: &dyn Kernel) -> bool {
        for f in self.base.faces.clone() {
            if !is_valid_face(k, f) {
                self.base.remove_face(f);
                self.base.invalid_faces.push(f);
            }
        }
        if self.base.faces.len() == 1 && k.is_face_spherical(self.base.faces[0]) {
            self.base.invalid_faces.push(self.base.faces[0]);
            self.base.faces.clear();
        }
        !self.base.faces.is_empty()
    }

    /// Files `face` under radius `r` in the radius map.
    fn file_under_radius(&mut self, r: f64, face: usize) {
        let pos = self
            .faces_by_radius
            .iter()
            .position(|(key, _)| !radius_less(*key, r))
            .unwrap_or(self.faces_by_radius.len());
        match self.faces_by_radius.get_mut(pos) {
            Some((key, faces)) if !radius_less(r, *key) => faces.push(face),
            _ => self.faces_by_radius.insert(pos, (r, vec![face])),
        }
    }

    /// `parameterize`: the constant- and variable-radius edges of the fillet's faces,
    /// and the radius map.
    pub fn parameterize(&mut self, k: &dyn Kernel) -> bool {
        self.clear_fillet_edge_radius_list();
        let mut rep: HashMap<usize, usize> = HashMap::new();
        let mut merged: Vec<usize> = Vec::new();
        let faces = self.base.faces.clone();
        for f in &faces {
            if is_setback_face(k, *f) {
                continue;
            }
            let mut list = faces.clone();
            let r = representative_face(k, *f, &mut list).unwrap_or(*f);
            rep.insert(*f, r);
            if !merged.contains(&r) {
                merged.push(r);
            }
        }
        let radii = k.fillet_radius(&merged);
        for f in &faces {
            if is_setback_face(k, *f) {
                continue;
            }
            let (mut r1, mut r2) = (0.0, 0.0);
            let r = rep.get(f).copied().unwrap_or(*f);
            if let Some(v) = radii.get(&r) {
                r1 = *v;
            }
            if equivalent_double_values(r1, 0.0) {
                self.get_fillet_face_radius(k, r, &mut r1, &mut r2);
            }
            if !equivalent_double_values(r1, 0.0) {
                if equivalent_double_values(r2, 0.0) {
                    if let Some(mut c) = self.get_constant_radius_edge(k, *f) {
                        c.radius = r1;
                        self.insert_constant_radius_edge(c);
                    }
                } else if let Some(mut v) = self.get_variable_radius_edge(k, *f) {
                    v.start_radius = r1;
                    v.end_radius = r1;
                    self.insert_variable_radius_edge(v);
                }
            }
            self.file_under_radius(r1, *f);
        }
        true
    }
}

/// The face a fillet face merges into: the face itself unless all its edges are
/// tangent; then, struck from `list`, the first merge of a listed neighbour.
fn representative_face(k: &dyn Kernel, face: usize, list: &mut Vec<usize>) -> Option<usize> {
    let edges = k.face_edges(face);
    if edges.iter().any(|e| !k.is_edge_tangent(*e)) {
        return Some(face);
    }
    list.retain(|f| *f != face);
    if list.is_empty() {
        return None;
    }
    for e in edges {
        for g in k.edge_faces(e) {
            if g != face
                && list.contains(&g)
                && let Some(r) = representative_face(k, g, list)
            {
                return Some(r);
            }
        }
    }
    None
}

/// `getNonSplineFaceRadius`: the signed radius of a cylinder, sphere or torus face,
/// negative when the face is not exterior.
pub fn get_non_spline_face_radius(
    k: &dyn Kernel,
    face: usize,
    r1: &mut f64,
    _r2: &mut f64,
) -> bool {
    let (radius, exterior) = if k.is_face_cylindrical(face) {
        (
            cylinder_radius(k, face).unwrap_or(0.0),
            is_exterior_cylinder_face(k, face),
        )
    } else if k.is_face_spherical(face) {
        (k.sphere_info(face).1, is_exterior_sphere_face(k, face))
    } else if k.is_face_toroidal(face) {
        (
            k.torus_info(face).map_or(0.0, |t| t.minor),
            is_exterior_torus_face(k, face),
        )
    } else {
        return false;
    };
    *r1 = if exterior { radius } else { -radius };
    true
}

/// `getFaceRadius`: the radii of a face, by its exact surface or, on a cone or
/// spline, from its edges.
pub fn get_face_radius(k: &dyn Kernel, face: usize, r1: &mut f64, r2: &mut f64) -> bool {
    *r1 = 0.0;
    *r2 = 0.0;
    if get_non_spline_face_radius(k, face, r1, r2) {
        return true;
    }
    if !k.is_face_conical(face) && !k.is_face_spline(face) {
        return false;
    }
    if !get_cone_bspline_face_radius(k, face, r1, r2) {
        get_spline_face_radius(k, face, r1, r2);
    }
    true
}

/// `getFaceSingleRadius`: one radius of a face; 0 when it has none.
#[must_use]
pub fn get_face_single_radius(k: &dyn Kernel, face: usize) -> f64 {
    let (mut r1, mut r2) = (0.0, 0.0);
    if get_non_spline_face_radius(k, face, &mut r1, &mut r2) {
        return r1;
    }
    if !k.is_face_spline(face) {
        return 0.0;
    }
    let edges = k.face_edges(face);
    let mut acc = 0.0;
    for e in &edges {
        let tangent = k.is_edge_tangent(*e);
        let nf = next_face(k, *e, face).unwrap_or(face);
        let valid = is_valid_face(k, nf);
        if tangent && !valid {
            continue;
        }
        if valid {
            if !k.is_face_spline(nf) {
                let d = get_face_single_radius(k, nf);
                if !equivalent_double_values(d, 0.0) {
                    return d;
                }
            }
            if tangent && k.is_edge_circular(*e) {
                return elliptical_arc_radius(k, *e).unwrap_or(0.0);
            }
        }
        let Some(r) = elliptical_arc_radius(k, *e) else {
            continue;
        };
        if edges.len() > 3 {
            return r;
        }
        if r > acc {
            acc = r;
        }
    }
    acc
}

/// `getSplineFaceRadius`: the radius of a spline face from its neighbours and arcs;
/// without one from them, the radii of its sharp arcs.
pub fn get_spline_face_radius(k: &dyn Kernel, face: usize, r1: &mut f64, r2: &mut f64) -> bool {
    if !k.is_face_spline(face) {
        return false;
    }
    let edges = k.face_edges(face);
    for e in &edges {
        let tangent = k.is_edge_tangent(*e);
        let nf = next_face(k, *e, face).unwrap_or(face);
        let valid = is_valid_face(k, nf);
        if tangent && !valid {
            continue;
        }
        if valid && !k.is_face_spline(nf) {
            let d = get_face_single_radius(k, nf);
            if !equivalent_double_values(d, 0.0) {
                *r1 = d;
                return true;
            }
        }
        if let Some(r) = elliptical_arc_radius(k, *e) {
            if (k.is_edge_tangent(*e) && k.is_edge_circular(*e)) || edges.len() > 3 {
                *r1 = r;
                return true;
            }
            if *r1 < r {
                *r1 = r;
            }
        }
    }
    if *r1 <= 0.0 {
        for e in &edges {
            if !k.is_edge_tangent(*e) && curve_type(k, *e) == 3 {
                let r = elliptical_arc_radius(k, *e).unwrap_or(0.0);
                if equivalent_double_values(0.0, *r1) {
                    *r1 = r;
                } else {
                    *r2 = r;
                }
            }
        }
    }
    true
}

/// `getConeBSplineFaceRadius`: the radii of a cone or spline face: the first full
/// circle of its outer loop, else the variable radius.
pub fn get_cone_bspline_face_radius(
    k: &dyn Kernel,
    face: usize,
    r1: &mut f64,
    r2: &mut f64,
) -> bool {
    *r1 = 0.0;
    *r2 = 0.0;
    let edges = k
        .face_loops(face)
        .into_iter()
        .find(|l| k.loop_is_external(*l))
        .map(|l| k.loop_edges(l))
        .unwrap_or_default();
    for e in edges {
        match curve_type(k, e) {
            7 => return false,
            2 => {
                let r = circular_edge_definition(k, e).map_or(0.0, |c| c.2);
                if equivalent_double_values(0.0, *r1) {
                    *r1 = r;
                } else if equivalent_double_values(0.0, *r2) {
                    *r2 = r;
                }
                return true;
            }
            _ => {}
        }
    }
    compute_variable_radius(k, face, r1, r2)
}

/// One side of the variable radius: the distance from the side edge to where the
/// two cross lines through the side's straight edges meet.
fn variable_radius_side(
    k: &dyn Kernel,
    ea: usize,
    eb: usize,
    pa: Plane,
    pb: Plane,
    line: Line,
) -> Option<f64> {
    let ea2 = k.edge_partner_next_edge(ea)?;
    let eb2 = k.edge_partner_previous_edge(eb)?;
    if !k.is_edge_linear(ea2) || !k.is_edge_linear(eb2) {
        return None;
    }
    let la = line_of_edge(k, ea2);
    let lb = line_of_edge(k, eb2);
    let qa = two_fr_line_intersection(Some(la), Some(line))?;
    let qb = two_fr_line_intersection(Some(lb), Some(line))?;
    let dir = line.direction;
    let mut lines = None;
    let origin = if points_equal(qa, qb, EQUAL_POINT) {
        if is_perpendicular_to(la.direction, dir, EQUAL_VECTOR)
            && is_perpendicular_to(lb.direction, dir, EQUAL_VECTOR)
        {
            lines = Some((la, lb));
        }
        qa
    } else {
        let v1 = normalize(sub(k.edge_end(ea), k.edge_start(ea)));
        let v2 = normalize(sub(qb, qa));
        if dot(v1, v2) <= 0.0 { qa } else { qb }
    };
    let cross = Plane {
        normal: dir,
        point: origin,
    };
    let (line_a, line_b) = match lines {
        Some(l) => l,
        None => (
            two_fr_plane_intersection(Some(pa), Some(cross))?,
            two_fr_plane_intersection(Some(pb), Some(cross))?,
        ),
    };
    let ta = two_line_intersection(k, ea2, ea)?;
    let tb = two_line_intersection(k, eb2, eb)?;
    let ma = two_fr_plane_intersection(
        Some(Plane {
            normal: line_a.direction,
            point: ta,
        }),
        Some(cross),
    )?;
    let mb = two_fr_plane_intersection(
        Some(Plane {
            normal: line_b.direction,
            point: tb,
        }),
        Some(cross),
    )?;
    let c = two_fr_line_intersection(Some(ma), Some(mb))?;
    let d1 = distance(c, ta);
    let d2 = distance(c, tb);
    Some(if equivalent_double_values(d1, d2) {
        d1
    } else {
        (d1 + d2) * 0.5
    })
}

/// `computeVariableRadius`: the radii at the two sides of a cone or spline fillet
/// face between two planes; both must be at least 1e-6.
pub fn compute_variable_radius(k: &dyn Kernel, face: usize, r1: &mut f64, r2: &mut f64) -> bool {
    let st = surface_type(k, face);
    if st != 3 && st != 7 {
        return false;
    }
    let Some(lp) = k
        .face_loops(face)
        .into_iter()
        .find(|l| k.loop_is_external(*l))
    else {
        return false;
    };
    let edges = k.loop_edges(lp);
    let (mut a, mut b) = (None, None);
    let mut i = 0;
    while i < edges.len() {
        if k.is_edge_tangent(edges[i]) {
            if a.is_none() {
                a = Some(edges[i]);
                i += 1;
            } else {
                b = Some(edges[i]);
                break;
            }
        }
        i += 1;
    }
    let (Some(a), Some(b)) = (a, b) else {
        return false;
    };
    let (Some(fa), Some(fb)) = (next_face(k, a, face), next_face(k, b, face)) else {
        return false;
    };
    if surface_type(k, fa) != 0 || surface_type(k, fb) != 0 {
        return false;
    }
    let (Some(pa), Some(pb)) = (plane_of(k, fa), plane_of(k, fb)) else {
        return false;
    };
    let Some(line) = two_plane_intersection(k, fa, fb) else {
        return false;
    };
    let Some(first) = variable_radius_side(k, a, b, pa, pb, line) else {
        return false;
    };
    *r1 = first;
    if first < 1e-6 {
        return false;
    }
    let Some(second) = variable_radius_side(k, b, a, pb, pa, line) else {
        return false;
    };
    *r2 = second;
    second >= 1e-6 && !equivalent_double_values(*r1, 0.0) && !equivalent_double_values(*r2, 0.0)
}

/// `getSetBackFaceRadius`: the radius of the face across `edge` from `face`; 0
/// unless exactly two faces meet at the edge.
#[must_use]
pub fn get_set_back_face_radius(k: &dyn Kernel, face: usize, edge: usize) -> f64 {
    let faces = k.edge_faces(edge);
    if faces.len() != 2 {
        return 0.0;
    }
    let other = if face == faces[0] { faces[1] } else { faces[0] };
    get_face_single_radius(k, other)
}

/// `isSetbackFace`: a sphere or spline face whose edges are all tangent, more than
/// two of them circular.
#[must_use]
pub fn is_setback_face(k: &dyn Kernel, face: usize) -> bool {
    let st = surface_type(k, face);
    if st != 6 && st != 7 {
        return false;
    }
    let mut arcs = 0;
    for e in k.face_edges(face) {
        let c = curve_type(k, e);
        if c == 2 || c == 3 {
            arcs += 1;
        }
        if !k.is_edge_tangent(e) {
            return false;
        }
    }
    arcs > 2
}

/// `isValidFace`: whether `face` can be a fillet face.
#[must_use]
pub fn is_valid_face(k: &dyn Kernel, face: usize) -> bool {
    is_valid_face_with_edges(k, face, &k.face_edges(face))
}

/// `isValidFace` over the face's edges.
#[must_use]
pub fn is_valid_face_with_edges(k: &dyn Kernel, face: usize, edges: &[usize]) -> bool {
    if k.is_face_spherical(face) {
        if edges.len() > 2 {
            let tangent_arcs = edges
                .iter()
                .filter(|e| curve_type(k, **e) == 3 && k.is_edge_tangent(**e))
                .count();
            return tangent_arcs > 2;
        }
        return false;
    }
    if k.is_face_toroidal(face) {
        let Some(torus) = k.torus_info(face) else {
            return false;
        };
        let mut along_axis = 0;
        for e in edges {
            let Some((_, normal, _)) = circular_edge_definition(k, *e) else {
                continue;
            };
            if biparallel(torus.axis, normal, 1e-6) {
                along_axis += 1;
            } else {
                match curve_type(k, *e) {
                    3 => {
                        if k.ellipse_arc_sweep_angle(*e) - PI >= 1e-6 {
                            return false;
                        }
                    }
                    2 => return false,
                    _ => {}
                }
            }
        }
        return along_axis > 1;
    }
    if k.is_face_cylindrical(face) {
        let mut tangent_lines = 0;
        for e in edges {
            match curve_type(k, *e) {
                7 | 2 => return false,
                3 => {
                    if k.ellipse_arc_sweep_angle(*e) - PI >= -1e-6 {
                        return false;
                    }
                }
                1 if k.is_edge_tangent(*e) => tangent_lines += 1,
                _ => {}
            }
        }
        return tangent_lines > 1;
    }
    if k.is_face_conical(face) {
        let mut tangent_lines = 0;
        for e in edges {
            match curve_type(k, *e) {
                7 => return false,
                1 => {
                    if k.is_edge_tangent(*e) {
                        tangent_lines += 1;
                    }
                }
                2 | 3 => {
                    let faces = k.edge_faces(*e);
                    if faces.len() != 2 {
                        return false;
                    }
                    let other = if faces[0] == face { faces[1] } else { faces[0] };
                    if surface_type(k, other) == 1 {
                        return false;
                    }
                }
                _ => {}
            }
        }
        return tangent_lines > 1;
    }
    k.is_face_spline(face) && is_valid_bspline_fillet(k, face)
}

/// `isValidBSplineFillet`: whether a spline face can be a fillet face.
#[must_use]
pub fn is_valid_bspline_fillet(k: &dyn Kernel, face: usize) -> bool {
    if surface_type(k, face) != 7 {
        return false;
    }
    let edges = k.face_edges(face);
    let mut tangent = 0;
    let mut arcs = 0;
    for e in &edges {
        let c = curve_type(k, *e);
        if k.is_edge_tangent(*e) {
            tangent += 1;
        }
        if c == 3 || c == 5 {
            if k.ellipse_arc_sweep_angle(*e) - PI >= 1e-6 {
                return false;
            }
            arcs += 1;
        }
    }
    if tangent < 2 {
        return false;
    }
    if arcs != 0 {
        return true;
    }
    let mut smooth = 0;
    for e in &edges {
        if curve_type(k, *e) != 6 {
            return false;
        }
        if !k.is_edge_concave(*e) && !k.is_edge_convex(*e) {
            smooth += 1;
        }
    }
    smooth > 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_geometry::V3;
    use crate::recognition_testkit::{TEdge, TableKernel};

    #[test]
    fn a_cylinder_needs_two_tangent_lines_and_arcs_under_a_half_turn() {
        let mut k = TableKernel::default();
        let tangent = |k: &mut TableKernel| {
            k.edge(TEdge {
                curve: 0,
                tangent: true,
                ..TEdge::default()
            })
        };
        let a = tangent(&mut k);
        let b = tangent(&mut k);
        let arc = k.edge(TEdge {
            curve: 1,
            sweep: PI / 2.0,
            ..TEdge::default()
        });
        let f = k.face(1, &[a, b, arc]);
        assert!(is_valid_face(&k, f));
        k.edges[arc].sweep = PI;
        assert!(!is_valid_face(&k, f));
        k.edges[arc].sweep = PI / 2.0;
        k.edges[b].tangent = false;
        assert!(!is_valid_face(&k, f));
    }

    #[test]
    fn a_new_fillet_has_the_default_options_and_reports_its_first_radius() {
        let mut f = FeatureFillet::new();
        assert_eq!(f.base.feature_type, 8);
        assert_eq!(f.get_fillet_options(), [false, false, false, true, true]);
        assert_eq!(f.get_fillet_type(), 1);
        assert!(f.get_radius_vec().is_empty());
        f.insert_variable_radius_edge(VariableRadiusEdge {
            start_radius: 1.0,
            end_radius: 2.0,
            points: vec![VariableRadiusPoint {
                value1: 0.5,
                value2: 1.5,
                ..VariableRadiusPoint::default()
            }],
            ..VariableRadiusEdge::default()
        });
        assert_eq!(f.get_radius_vec(), vec![1.0, 2.0, 0.5, 1.5]);
        assert!(!f.insert_constant_radius_edge_from_faces(Some(1), None, 3.0, None));
        assert!(f.insert_constant_radius_edge_from_faces(Some(1), Some(2), 3.0, None));
        assert_eq!(f.get_fillet_type(), 0);
        assert_eq!(f.get_radius_vec(), vec![3.0]);
    }

    #[test]
    fn splitting_moves_the_faces_of_the_first_other_radius_into_a_new_fillet() {
        let mut f = FeatureFillet::new();
        for face in [4, 5, 6] {
            f.base.add_face(face, FILLET_FACE);
        }
        f.file_under_radius(2.0, 4);
        f.file_under_radius(1.0, 5);
        f.file_under_radius(2.000_000_5, 6);
        assert_eq!(f.faces_by_radius.len(), 2);
        assert_eq!(f.faces_by_radius[1].1, vec![4, 6]);
        let split = f.split_feature(2.0).expect("split");
        assert_eq!(split.base.faces, vec![5]);
        assert_eq!(split.constant_radius_edges[0].radius, 1.0);
        assert_eq!(f.base.faces, vec![4, 6]);
        let mut single = FeatureFillet::new();
        single.file_under_radius(1.0, 1);
        assert!(single.split_feature(5.0).is_none());
    }

    #[test]
    fn validation_turns_away_invalid_faces_and_a_lone_sphere() {
        let mut k = TableKernel::default();
        let arc = |k: &mut TableKernel| {
            k.edge(TEdge {
                curve: 1,
                tangent: true,
                sweep: PI / 2.0,
                ..TEdge::default()
            })
        };
        let arcs = [arc(&mut k), arc(&mut k), arc(&mut k)];
        let sphere = k.face(6, &arcs);
        let plane = k.face(0, &[]);
        let mut f = FeatureFillet::new();
        f.base.add_face(plane, FILLET_FACE);
        f.base.add_face(sphere, FILLET_FACE);
        assert!(is_setback_face(&k, sphere));
        assert!(!f.validate_feature(&k));
        assert_eq!(f.base.invalid_faces, vec![plane, sphere]);
        assert!(f.base.faces.is_empty());
    }

    /// A spline fillet between the floor z = 0 and the wall x = 0, radius 2 at y = 4
    /// and 3 at y = 0. Its loop is A, a tangent edge the search steps over, B, and
    /// an edge back.
    fn variable_corner() -> (TableKernel, usize) {
        let mut k = TableKernel::default();
        let tangent = |k: &mut TableKernel, s: V3, e: V3| {
            let i = k.line(s, e);
            k.edges[i].tangent = true;
            i
        };
        let a = tangent(&mut k, [3.0, 0.0, 0.0], [2.0, 4.0, 0.0]);
        let x = tangent(&mut k, [2.0, 4.0, 0.0], [0.0, 4.0, 2.0]);
        let b = tangent(&mut k, [0.0, 4.0, 2.0], [0.0, 0.0, 3.0]);
        let y = k.line([0.0, 0.0, 3.0], [3.0, 0.0, 0.0]);
        let fillet = k.face(7, &[a, x, b, y]);
        let f0 = k.line([9.0, 0.0, 0.0], [3.0, 0.0, 0.0]);
        let f1 = k.line([2.0, 4.0, 0.0], [9.0, 4.0, 0.0]);
        let floor = k.face(0, &[f0, a, f1]);
        k.faces[floor].normal = [0.0, 0.0, 1.0];
        let w0 = k.line([0.0, 4.0, 9.0], [0.0, 4.0, 2.0]);
        let w1 = k.line([0.0, 0.0, 3.0], [0.0, 0.0, 9.0]);
        let wall = k.face(0, &[w0, b, w1]);
        k.faces[wall].normal = [1.0, 0.0, 0.0];
        let cylinder = k.face(1, &[x]);
        k.faces[cylinder].normal = [0.0, 0.0, 1.0];
        (k, fillet)
    }

    #[test]
    fn the_variable_radius_is_measured_at_both_sides_of_the_corner() {
        let (k, fillet) = variable_corner();
        let (mut r1, mut r2) = (0.0, 0.0);
        assert!(compute_variable_radius(&k, fillet, &mut r1, &mut r2));
        assert!((r1 - 2.0).abs() < 1e-9, "{r1}");
        assert!((r2 - 3.0).abs() < 1e-9, "{r2}");
        let (mut c1, mut c2) = (9.0, 9.0);
        assert!(get_cone_bspline_face_radius(&k, fillet, &mut c1, &mut c2));
        assert_eq!((c1, c2), (r1, r2));
    }

    /// A body whose floor and wall meet at an edge along y at x = z = 0, and a
    /// recognised fillet (floor, wall, rounding face) of radius 0.5 standing in
    /// for it: (kernel, body faces, the edge, floor, wall, rounding face).
    fn corner_and_fillet() -> (TableKernel, Vec<usize>, usize, usize, usize, usize) {
        let mut k = TableKernel::default();
        let boxed = |k: &mut TableKernel, f: usize, lo: V3, hi: V3| {
            k.faces[f].extent = Some((lo, hi));
            k.faces[f].point = [
                (lo[0] + hi[0]) / 2.0,
                (lo[1] + hi[1]) / 2.0,
                (lo[2] + hi[2]) / 2.0,
            ];
        };
        let e = k.line([0.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        let floor_body = k.face(0, &[e]);
        boxed(&mut k, floor_body, [0.0, 0.0, 0.0], [2.0, 1.0, 0.0]);
        let wall_body = k.face(0, &[e]);
        boxed(&mut k, wall_body, [0.0, 0.0, 0.0], [0.0, 1.0, 2.0]);
        let fa = k.line([0.5, 0.0, 0.0], [0.5, 1.0, 0.0]);
        let fb = k.line([0.0, 0.0, 0.5], [0.0, 1.0, 0.5]);
        let floor = k.face(0, &[fa]);
        boxed(&mut k, floor, [0.5, 0.0, 0.0], [2.0, 1.0, 0.0]);
        let wall = k.face(0, &[fb]);
        boxed(&mut k, wall, [0.0, 0.0, 0.5], [0.0, 1.0, 2.0]);
        let round = k.face(1, &[fa, fb]);
        boxed(&mut k, round, [0.0, 0.0, 0.0], [0.5, 1.0, 0.5]);
        (k, vec![floor_body, wall_body], e, floor, wall, round)
    }

    #[test]
    fn a_fillet_edge_is_found_where_its_faces_meet_on_the_body() {
        let (k, body, e, floor, wall, round) = corner_and_fillet();
        let edge = ConstantRadiusEdge {
            face1: Some(floor),
            face2: Some(wall),
            fillet_face: Some(round),
            radius: 0.5,
        };
        assert_eq!(edge.get_asm_edge(&k, &body), Some(e));
        assert_eq!(
            get_fillet_edge(&k, &body, Some(floor), Some(wall), None),
            Some(e)
        );
        assert_eq!(
            get_fillet_edge(&k, &body, None, Some(wall), Some(round)),
            None
        );
        assert_eq!(
            get_fillet_edge(&k, &body[..1], Some(floor), Some(wall), None),
            None
        );
    }
}
