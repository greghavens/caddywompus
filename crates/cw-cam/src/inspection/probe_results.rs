//! The probing results model: probe paths of inspection points with their measured probe
//! centres, and the inspection features of the report records, built from a results file.
//!
//! Results belong to the toolpath named by the last TOOLPATHID line (and its pattern
//! instance). Points and features are placed through the current workplane (G330 applied on
//! top of G331) and features lie at the current cycle depth.

use super::results::{
    AngleValue, Circle2, ExtractionStatus, Grammar, LineParser, Plane3, PositionValue, RecordCode,
    ResultsCallbacks, ResultsUnits, SinCos, SizeValue, Workplane, parse_range, read_lines,
    split_sections,
};

/// Status bit: the data ends inside a section (a START without its END).
pub const STATUS_UNCLOSED_SECTION: u32 = 0;
/// Status bit: a measured point came with no inspection point waiting for it.
pub const STATUS_ORPHAN_MEASURED_POINT: u32 = 2;
/// Status bit: an inspection point was left without a measured point.
pub const STATUS_UNMEASURED_POINT: u32 = 3;
/// Status bit: data did not fit the current toolpath, or a feature repeated the last one.
pub const STATUS_TOOLPATH_MISMATCH: u32 = 6;

/// A measured probe: centre and radius, in the workplane-placed model frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredPoint {
    pub centre: [f64; 3],
    pub radius: f64,
}

/// A nominal inspection point of a probe path.
#[derive(Clone, Debug, PartialEq)]
pub struct InspectionPoint {
    /// "Path <toolpath>[ (<instance>)]: Inspection Point <n>", n counting from 1.
    pub name: String,
    pub point: [f64; 3],
    pub normal: [f64; 3],
    pub offset: f64,
    pub upper_tolerance: f64,
    pub lower_tolerance: f64,
    pub measured: Option<MeasuredPoint>,
}

/// The inspection points one toolpath (instance) probed.
#[derive(Clone, Debug, PartialEq)]
pub struct ProbePath {
    pub inspection_points: Vec<InspectionPoint>,
}

/// A circle in space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle3 {
    pub center: [f64; 3],
    pub normal: [f64; 3],
    pub radius: f64,
}

/// A distance measured along a direction from a point, on the plane of `normal`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Distance3 {
    pub point: [f64; 3],
    pub normal: [f64; 3],
    pub direction: [f64; 3],
    pub distance: f64,
}

/// A rectangle: centre, plane normal, length direction, length and width.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rectangle3 {
    pub center: [f64; 3],
    pub normal: [f64; 3],
    pub x_direction: [f64; 3],
    pub length: f64,
    pub width: f64,
}

/// A corner edge: a point and the edge direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge3 {
    pub point: [f64; 3],
    pub direction: [f64; 3],
}

/// What an inspection feature measured.
#[derive(Clone, Debug, PartialEq)]
pub enum FeatureKind {
    Circle {
        nominal: Circle3,
        actual: Circle3,
        diameter_tolerance: Option<f64>,
        true_position_tolerance: Option<f64>,
    },
    Rectangle {
        nominal: Rectangle3,
        actual: Rectangle3,
        length_tolerance: Option<f64>,
        width_tolerance: Option<f64>,
        position_tolerance: Option<f64>,
    },
    PerpendicularDistance {
        wcs_axis: usize,
        nominal: Distance3,
        actual: Distance3,
        distance_tolerance: Option<f64>,
        position_tolerance: Option<f64>,
    },
    Surface {
        wcs_axis: usize,
        nominal: Plane3,
        actual: Plane3,
        position_tolerance: Option<f64>,
    },
    Corner {
        nominal_edge: Edge3,
        actual_edge: Edge3,
        true_position_tolerance: Option<f64>,
    },
    AngleSurface {
        coordinate_plane: Plane3,
        x_axis_direction: [f64; 3],
        /// Degrees in [0, 360).
        nominal_angle: f64,
        actual_angle: f64,
        angular_tolerance: Option<f64>,
    },
}

/// One result of a toolpath.
#[derive(Clone, Debug, PartialEq)]
pub enum ResultBody {
    ProbePath(ProbePath),
    Feature {
        code: RecordCode,
        kind: Box<FeatureKind>,
    },
}

/// A toolpath result: the toolpath number, its pattern instance and the result itself.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolpathResult {
    pub toolpath_id: u32,
    pub pattern_instance: Option<u32>,
    pub body: ResultBody,
}

/// The results of one file (or one section of it).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ResultsData {
    /// Probe paths and features, in creation order.
    pub toolpath_results: Vec<ToolpathResult>,
    pub results_file_name: String,
    pub status: ExtractionStatus,
}

impl ResultsData {
    pub fn probe_paths(&self) -> impl Iterator<Item = (&ToolpathResult, &ProbePath)> {
        self.toolpath_results.iter().filter_map(|r| match &r.body {
            ResultBody::ProbePath(p) => Some((r, p)),
            ResultBody::Feature { .. } => None,
        })
    }
    pub fn probe_paths_count(&self) -> usize {
        self.probe_paths().count()
    }
    pub fn toolpath_results_count(&self) -> usize {
        self.toolpath_results.len()
    }
    /// Results exist when at least one probe path does.
    pub fn has_results(&self) -> bool {
        self.probe_paths_count() > 0
    }
}

/// The results of every section of a file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MultipleResultsData {
    pub results: Vec<ResultsData>,
    pub status: ExtractionStatus,
}

fn normalize(v: [f64; 3]) -> [f64; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    [v[0] / len, v[1] / len, v[2] / len]
}

const IDENTITY: Workplane = Workplane {
    origin: [0.0; 3],
    x: [1.0, 0.0, 0.0],
    y: [0.0, 1.0, 0.0],
    z: [0.0, 0.0, 1.0],
};

fn frame_vector(f: &Workplane, v: [f64; 3]) -> [f64; 3] {
    let row = |i: usize| 0.0 + f.x[i] * v[0] + f.y[i] * v[1] + f.z[i] * v[2];
    [row(0), row(1), row(2)]
}

fn frame_point(f: &Workplane, p: [f64; 3]) -> [f64; 3] {
    let v = frame_vector(f, p);
    [v[0] + f.origin[0], v[1] + f.origin[1], v[2] + f.origin[2]]
}

/// `inner` placed by `outer`.
fn compose(outer: &Workplane, inner: &Workplane) -> Workplane {
    Workplane {
        origin: frame_point(outer, inner.origin),
        x: normalize(frame_vector(outer, inner.x)),
        y: normalize(frame_vector(outer, inner.y)),
        z: normalize(frame_vector(outer, inner.z)),
    }
}

fn degrees(a: SinCos) -> f64 {
    let d = a.sin.atan2(a.cos) * 180.0 / std::f64::consts::PI;
    if d < 0.0 { d + 360.0 } else { d }
}

/// The receiver of one file's (or section's) callbacks.
struct Builder {
    data: ResultsData,
    toolpath_id: u32,
    pattern_instance: Option<u32>,
    cycle_depth: f64,
    last: Option<usize>,
    current_path: Option<usize>,
    g330: Workplane,
    g331: Workplane,
    frame: Workplane,
    in_section: bool,
    sections_seen: u32,
    status: ExtractionStatus,
}

impl Builder {
    fn new() -> Self {
        Self {
            data: ResultsData::default(),
            toolpath_id: 0,
            pattern_instance: None,
            cycle_depth: 0.0,
            last: None,
            current_path: None,
            g330: IDENTITY,
            g331: IDENTITY,
            frame: IDENTITY,
            in_section: false,
            sections_seen: 0,
            status: ExtractionStatus::default(),
        }
    }

    fn reset_frames(&mut self) {
        self.g330 = IDENTITY;
        self.g331 = IDENTITY;
        self.update_frame();
    }

    fn update_frame(&mut self) {
        self.frame = compose(&self.g330, &compose(&self.g331, &IDENTITY));
    }

    fn reset_model(&mut self) {
        self.data.toolpath_results.clear();
        self.last = None;
        self.current_path = None;
        self.reset_frames();
    }

    /// 0: start a new probe path; 1: continue the current one; 2: the data does not fit.
    fn path_state(&self, measured: bool) -> u8 {
        let Some(last) = self.last.map(|i| &self.data.toolpath_results[i]) else {
            return 0;
        };
        if last.toolpath_id != self.toolpath_id {
            return 0;
        }
        if let Some(path) = self.current_path.map(|i| &self.data.toolpath_results[i])
            && path.toolpath_id == last.toolpath_id
        {
            if path.pattern_instance == self.pattern_instance {
                return 1;
            }
            if !measured {
                return 0;
            }
        }
        2
    }

    fn push(&mut self, body: ResultBody) -> usize {
        self.data.toolpath_results.push(ToolpathResult {
            toolpath_id: self.toolpath_id,
            pattern_instance: self.pattern_instance,
            body,
        });
        let at = self.data.toolpath_results.len() - 1;
        self.last = Some(at);
        at
    }

    /// Whether a feature may be added: inside a section and not a repeat of the last result.
    fn feature_allowed(&mut self, code: &RecordCode) -> bool {
        if !self.in_section {
            self.status
                .set(super::results::STATUS_DATA_OUTSIDE_SECTION, true);
            return false;
        }
        if let Some(last) = self.last.map(|i| &self.data.toolpath_results[i])
            && last.toolpath_id == self.toolpath_id
            && let ResultBody::Feature {
                code: last_code, ..
            } = &last.body
            && last_code == code
            && last.pattern_instance == self.pattern_instance
        {
            self.status.set(STATUS_TOOLPATH_MISMATCH, true);
            return false;
        }
        true
    }

    fn at_depth(&self, p: [f64; 2]) -> [f64; 3] {
        frame_point(&self.frame, [p[0], p[1], self.cycle_depth])
    }

    fn direction(&self, v: [f64; 3]) -> [f64; 3] {
        normalize(frame_vector(&self.frame, v))
    }

    fn add_feature(&mut self, code: &RecordCode, kind: FeatureKind) {
        self.push(ResultBody::Feature {
            code: code.clone(),
            kind: Box::new(kind),
        });
    }

    fn outside(&mut self) -> bool {
        if !self.in_section {
            self.status
                .set(super::results::STATUS_DATA_OUTSIDE_SECTION, true);
            return true;
        }
        false
    }

    fn perpendicular(
        &mut self,
        code: &RecordCode,
        axis: usize,
        size: &SizeValue,
        nominal: [f64; 2],
        actual: [f64; 2],
        position_tolerance: Option<f64>,
    ) {
        if !self.feature_allowed(code) {
            return;
        }
        let z = self.direction([0.0, 0.0, 1.0]);
        let mut dir = [0.0; 3];
        dir[axis] = 1.0;
        let dir = self.direction(dir);
        let entity = |p: [f64; 3], d: f64| Distance3 {
            point: p,
            normal: z,
            direction: dir,
            distance: d,
        };
        let kind = FeatureKind::PerpendicularDistance {
            wcs_axis: axis,
            nominal: entity(self.at_depth(nominal), size.nominal),
            actual: entity(self.at_depth(actual), size.actual),
            distance_tolerance: size.tolerance,
            position_tolerance,
        };
        self.add_feature(code, kind);
    }
}

impl ResultsCallbacks for Builder {
    fn start(&mut self) {
        if self.sections_seen != 0 {
            self.status = ExtractionStatus::default();
            self.status
                .set(super::results::STATUS_MULTIPLE_SECTIONS, true);
        }
        self.reset_model();
        self.sections_seen += 1;
        self.in_section = true;
    }

    fn end(&mut self) {
        self.in_section = false;
    }

    fn workplane_g330(&mut self, frame: &Workplane) {
        if self.outside() {
            return;
        }
        self.g330 = *frame;
        self.update_frame();
    }

    fn workplane_g331(&mut self, frame: &Workplane) {
        if self.outside() {
            return;
        }
        self.g331 = *frame;
        self.update_frame();
    }

    fn inspection_point(
        &mut self,
        point: [f64; 3],
        normal: [f64; 3],
        offset: f64,
        upper: f64,
        lower: f64,
    ) {
        if self.outside() {
            return;
        }
        match self.path_state(false) {
            0 => {
                let at = self.push(ResultBody::ProbePath(ProbePath {
                    inspection_points: Vec::new(),
                }));
                self.current_path = Some(at);
            }
            1 => {}
            _ => {
                self.status.set(STATUS_TOOLPATH_MISMATCH, true);
                return;
            }
        }
        let Some(at) = self.current_path else { return };
        let frame = self.frame;
        let result = &mut self.data.toolpath_results[at];
        let (id, instance) = (result.toolpath_id, result.pattern_instance);
        let ResultBody::ProbePath(path) = &mut result.body else {
            return;
        };
        if path
            .inspection_points
            .last()
            .is_some_and(|p| p.measured.is_none())
        {
            self.status.set(STATUS_UNMEASURED_POINT, true);
        }
        let mut name = format!("Path {id}");
        if let Some(i) = instance {
            name.push_str(&format!(" ({i})"));
        }
        name.push_str(&format!(
            ": Inspection Point {}",
            path.inspection_points.len() + 1
        ));
        path.inspection_points.push(InspectionPoint {
            name,
            point: frame_point(&frame, point),
            normal: normalize(frame_vector(&frame, normal)),
            offset,
            upper_tolerance: upper,
            lower_tolerance: lower,
            measured: None,
        });
    }

    fn measured_point(&mut self, centre: [f64; 3], radius: f64) {
        if self.outside() {
            return;
        }
        match self.path_state(true) {
            1 => {
                let frame = self.frame;
                let Some(at) = self.current_path else { return };
                if let ResultBody::ProbePath(path) = &mut self.data.toolpath_results[at].body {
                    match path.inspection_points.last_mut() {
                        Some(p) if p.measured.is_none() => {
                            p.measured = Some(MeasuredPoint {
                                centre: frame_point(&frame, centre),
                                radius,
                            });
                        }
                        _ => self.status.set(STATUS_ORPHAN_MEASURED_POINT, true),
                    }
                }
            }
            2 => self.status.set(STATUS_TOOLPATH_MISMATCH, true),
            _ => self.status.set(STATUS_ORPHAN_MEASURED_POINT, true),
        }
    }

    fn toolpath_id(&mut self, id: u32, sub_id: Option<u32>) {
        if self.outside() {
            return;
        }
        self.toolpath_id = id;
        self.pattern_instance = sub_id;
        self.cycle_depth = 0.0;
        self.reset_frames();
    }

    fn cycle_depth(&mut self, depth: f64) {
        self.cycle_depth = depth;
    }

    fn results_file(&mut self, name: &str) {
        self.data.results_file_name = name.to_owned();
    }

    fn circle(
        &mut self,
        code: &RecordCode,
        nominal: Circle2,
        actual: Circle2,
        diameter_tolerance: Option<f64>,
        position_tolerance: Option<f64>,
    ) {
        if !self.feature_allowed(code) {
            return;
        }
        let normal = self.direction([0.0, 0.0, 1.0]);
        let circle = |c: [f64; 3], r: f64| Circle3 {
            center: c,
            normal,
            radius: r,
        };
        let kind = FeatureKind::Circle {
            nominal: circle(self.at_depth(nominal.center), nominal.radius),
            actual: circle(self.at_depth(actual.center), actual.radius),
            diameter_tolerance,
            true_position_tolerance: position_tolerance,
        };
        self.add_feature(code, kind);
    }

    fn rectangle(
        &mut self,
        code: &RecordCode,
        length: &SizeValue,
        width: &SizeValue,
        x: &PositionValue,
        y: &PositionValue,
    ) {
        if !self.feature_allowed(code) {
            return;
        }
        let normal = self.direction([0.0, 0.0, 1.0]);
        let x_direction = self.direction([1.0, 0.0, 0.0]);
        let rect = |c: [f64; 3], l: f64, w: f64| Rectangle3 {
            center: c,
            normal,
            x_direction,
            length: l,
            width: w,
        };
        let kind = FeatureKind::Rectangle {
            nominal: rect(
                self.at_depth([x.nominal, y.nominal]),
                length.nominal,
                width.nominal,
            ),
            actual: rect(
                self.at_depth([x.actual, y.actual]),
                length.actual,
                width.actual,
            ),
            length_tolerance: length.tolerance,
            width_tolerance: width.tolerance,
            position_tolerance: x.tolerance,
        };
        self.add_feature(code, kind);
    }

    fn perpendicular_x(
        &mut self,
        code: &RecordCode,
        size: &SizeValue,
        x: &PositionValue,
        y_nominal: f64,
    ) {
        if self.outside() {
            return;
        }
        self.perpendicular(
            code,
            0,
            size,
            [x.nominal, y_nominal],
            [x.actual, y_nominal],
            x.tolerance,
        );
    }

    fn perpendicular_y(
        &mut self,
        code: &RecordCode,
        size: &SizeValue,
        x_nominal: f64,
        y: &PositionValue,
    ) {
        if self.outside() {
            return;
        }
        self.perpendicular(
            code,
            1,
            size,
            [x_nominal, y.nominal],
            [x_nominal, y.actual],
            y.tolerance,
        );
    }

    fn surface(
        &mut self,
        code: &RecordCode,
        axis: usize,
        nominal: Plane3,
        actual: Plane3,
        tolerance: Option<f64>,
    ) {
        if !self.feature_allowed(code) {
            return;
        }
        let place = |p: Plane3| Plane3 {
            normal: normalize(frame_vector(&self.frame, p.normal)),
            point: frame_point(&self.frame, p.point),
        };
        let kind = FeatureKind::Surface {
            wcs_axis: axis,
            nominal: place(nominal),
            actual: place(actual),
            position_tolerance: tolerance,
        };
        self.add_feature(code, kind);
    }

    fn corner(
        &mut self,
        code: &RecordCode,
        nominal: [f64; 2],
        actual: [f64; 2],
        tolerance: Option<f64>,
    ) {
        if !self.feature_allowed(code) {
            return;
        }
        let direction = self.direction([0.0, 0.0, 1.0]);
        let kind = FeatureKind::Corner {
            nominal_edge: Edge3 {
                point: self.at_depth(nominal),
                direction,
            },
            actual_edge: Edge3 {
                point: self.at_depth(actual),
                direction,
            },
            true_position_tolerance: tolerance,
        };
        self.add_feature(code, kind);
    }

    fn angle(&mut self, code: &RecordCode, value: &AngleValue) {
        if !self.feature_allowed(code) {
            return;
        }
        let kind = FeatureKind::AngleSurface {
            coordinate_plane: Plane3 {
                normal: self.direction([0.0, 0.0, 1.0]),
                point: self.at_depth([0.0, 0.0]),
            },
            x_axis_direction: self.direction([1.0, 0.0, 0.0]),
            nominal_angle: degrees(value.nominal),
            actual_angle: degrees(value.actual),
            angular_tolerance: value.tolerance.map(degrees),
        };
        self.add_feature(code, kind);
    }
}

/// Runs a fresh builder over `lines[from..to]` and closes its data: no probe path sets the
/// no-data bit, ending inside a section sets the unclosed-section bit.
fn build(parser: &LineParser<'_>, lines: &[String], from: usize, to: usize) -> ResultsData {
    let mut b = Builder::new();
    parse_range(parser, lines, from, to, &mut b);
    if !b.data.has_results() {
        b.status.set(super::results::STATUS_NO_DATA, true);
    }
    if b.in_section {
        b.status.set(STATUS_UNCLOSED_SECTION, true);
    }
    b.data.status = b.status;
    b.data
}

/// Extracts one results set from a whole file. Every START begins the data afresh (a second
/// one resets the status to the multiple-sections bit alone); `units_code` is 0 for
/// millimetre and 1 for inch.
pub fn extract_results(bytes: &[u8], units_code: i32) -> Result<ResultsData, i32> {
    let units = ResultsUnits::from_code(units_code)?;
    let grammar = Grammar::new();
    let parser = LineParser {
        grammar: &grammar,
        units,
    };
    let lines = read_lines(bytes);
    Ok(build(&parser, &lines, 0, lines.len()))
}

/// Extracts one results set per section of a file. The status gathers the split's and every
/// section's bits, without the no-data bit when any section has results.
pub fn extract_multiple_results(bytes: &[u8], units_code: i32) -> Result<MultipleResultsData, i32> {
    let units = ResultsUnits::from_code(units_code)?;
    let grammar = Grammar::new();
    let parser = LineParser {
        grammar: &grammar,
        units,
    };
    let lines = read_lines(bytes);
    let sections = split_sections(&parser, &lines);
    let mut status = sections.status;
    let mut results = Vec::with_capacity(sections.ranges.len());
    for &(from, to) in &sections.ranges {
        let data = build(&parser, &lines, from, to);
        status.merge(data.status);
        results.push(data);
    }
    if results.iter().any(ResultsData::has_results) {
        status.set(super::results::STATUS_NO_DATA, false);
    }
    Ok(MultipleResultsData { results, status })
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = "START\nTOOLPATHID 12\nG800 N1 X1 Y2 Z3 I0 J0 K1 O0 U0.1 L-0.1\nG801 N2 X1 Y2 Z3.5 R0.5\n--------\nCOMPONENT NO 1  FEATURE NO 4\n--------\nSIZE D 10.000 ACTUAL 10.020 TOL 0.050 DEV 0.020\nPOSN X 5.000 ACTUAL 5.010 TOL TP 0.100 DEV 0.010\nPOSN Y 6.000 ACTUAL 5.990 TOL TP 0.100 DEV -0.010\nEND\n";

    #[test]
    fn one_section_gives_a_measured_probe_path_and_a_circle() {
        let data = extract_results(FILE.as_bytes(), 0).unwrap();
        assert_eq!(data.status, ExtractionStatus::default());
        assert_eq!(data.toolpath_results.len(), 2);
        let (path_result, path) = data.probe_paths().next().unwrap();
        assert_eq!(path_result.toolpath_id, 12);
        let point = &path.inspection_points[0];
        assert_eq!(point.name, "Path 12: Inspection Point 1");
        assert_eq!(point.point, [1.0, 2.0, 3.0]);
        assert_eq!(point.measured.unwrap().centre, [1.0, 2.0, 3.5]);
        let ResultBody::Feature { code, kind } = &data.toolpath_results[1].body else {
            panic!("feature expected")
        };
        assert_eq!((code.component, code.feature), (1, 4));
        let FeatureKind::Circle {
            nominal,
            actual,
            diameter_tolerance,
            true_position_tolerance,
        } = &**kind
        else {
            panic!("circle expected")
        };
        assert_eq!(nominal.center, [5.0, 6.0, 0.0]);
        assert_eq!(nominal.radius, 5.0);
        assert_eq!(actual.radius, 5.01);
        assert_eq!(*diameter_tolerance, Some(0.05));
        assert_eq!(*true_position_tolerance, Some(0.1));
    }

    #[test]
    fn inch_files_are_converted_and_orphans_flagged() {
        let text = "START\nTOOLPATHID 3.0002\nG801 N1 X1 Y0 Z0 R0.1\nG800 N1 X1 Y0 Z0 I1 J0 K0 O0 U0 L0\nG800 N2 X2 Y0 Z0 I1 J0 K0 O0 U0 L0\nEND\n";
        let data = extract_results(text.as_bytes(), 1).unwrap();
        assert!(data.status.test(STATUS_ORPHAN_MEASURED_POINT));
        assert!(data.status.test(STATUS_UNMEASURED_POINT));
        let (r, path) = data.probe_paths().next().unwrap();
        assert_eq!((r.toolpath_id, r.pattern_instance), (3, Some(2)));
        assert_eq!(path.inspection_points[1].point, [50.8, 0.0, 0.0]);
        assert_eq!(
            path.inspection_points[1].name,
            "Path 3 (2): Inspection Point 2"
        );
    }

    #[test]
    fn sections_are_extracted_apart() {
        let text = format!("{FILE}G801 N2 X1 Y2 Z3.5 R0.5\n{FILE}");
        let multi = extract_multiple_results(text.as_bytes(), 0).unwrap();
        assert_eq!(multi.results.len(), 2);
        assert!(
            multi
                .status
                .test(super::super::results::STATUS_MULTIPLE_SECTIONS)
        );
        assert!(
            multi
                .status
                .test(super::super::results::STATUS_DATA_OUTSIDE_SECTION)
        );
        assert!(!multi.status.test(super::super::results::STATUS_NO_DATA));
        assert_eq!(
            extract_results(b"", 2),
            Err(super::super::results::ERROR_BAD_UNITS)
        );
    }
}

/// Extracts one results set from the file at `path`. A file that cannot be read gives no
/// lines (and so the no-data bit).
pub fn extract_results_file(path: &std::path::Path, units_code: i32) -> Result<ResultsData, i32> {
    ResultsUnits::from_code(units_code)?;
    extract_results(&std::fs::read(path).unwrap_or_default(), units_code)
}

/// Extracts one results set per section of the file at `path`; an unreadable file gives no
/// lines.
pub fn extract_multiple_results_file(
    path: &std::path::Path,
    units_code: i32,
) -> Result<MultipleResultsData, i32> {
    ResultsUnits::from_code(units_code)?;
    extract_multiple_results(&std::fs::read(path).unwrap_or_default(), units_code)
}

#[cfg(test)]
mod file_tests {
    use super::*;
    use crate::inspection::results::STATUS_NO_DATA;

    #[test]
    fn missing_results_files_have_no_data() {
        let missing = std::path::Path::new("/nonexistent/cw-cam-results.txt");
        assert!(
            extract_results_file(missing, 0)
                .unwrap()
                .status
                .test(STATUS_NO_DATA)
        );
        assert!(
            extract_multiple_results_file(missing, 1)
                .unwrap()
                .status
                .test(STATUS_NO_DATA)
        );
        assert_eq!(
            extract_results_file(missing, 5),
            Err(crate::inspection::results::ERROR_BAD_UNITS)
        );
    }
}
