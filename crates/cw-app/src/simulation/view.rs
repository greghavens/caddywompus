//! Display the solver's boundary grid, including local body previews. The colour
//! samples belong to the solution nodes or elements, including quadratic midsides.
use super::*;
use crate::{
    camera::Camera,
    viewport::{self, ViewRect},
};
use cw_math::Point3;
use eframe::egui::{Color32, Painter, Pos2};
use xml::reader::{EventReader, XmlEvent};

struct Face {
    ids: [usize; 3],
    element: usize,
}

type Cell = ([usize; 4], usize);

pub(super) struct View {
    points: Vec<Point3>,
    skin: Vec<Face>,
    pub(super) colors: Vec<Color32>,
    nodal: bool,
    legend: Option<String>,
    field: Option<u32>,
    elements: usize,
    pub(super) wire: bool,
}

fn array<T: std::str::FromStr>(a: &str) -> AppResult<Vec<T>> {
    a.split_ascii_whitespace()
        .map(|x| x.parse().map_err(|_| fail("invalid mesh entry")))
        .collect()
}

fn parse(bytes: &[u8]) -> AppResult<(Vec<Point3>, Vec<Cell>)> {
    let (mut points, mut connectivity, mut offsets) = (Vec::new(), Vec::new(), Vec::new());
    let mut inside = false;
    let mut which = String::new();
    let mut buffer = String::new();
    for node in EventReader::new(bytes) {
        match node.map_err(fail)? {
            XmlEvent::StartElement {
                name, attributes, ..
            } => match name.local_name.as_str() {
                "Points" => inside = true,
                "DataArray" => {
                    which = if inside {
                        "xyz".into()
                    } else {
                        attributes
                            .iter()
                            .find(|v| v.name.local_name == "Name")
                            .map(|v| v.value.clone())
                            .unwrap_or_default()
                    };
                    buffer.clear();
                }
                _ => {}
            },
            XmlEvent::Characters(s) | XmlEvent::CData(s) if !which.is_empty() => {
                buffer.push_str(&s)
            }
            XmlEvent::EndElement { name } if name.local_name == "Points" => inside = false,
            XmlEvent::EndElement { name } if name.local_name == "DataArray" => {
                match which.as_str() {
                    "xyz" => {
                        let f = array::<f64>(&buffer)?;
                        if !f.len().is_multiple_of(3) || !f.iter().all(|v| v.is_finite()) {
                            return Err(fail("invalid mesh points"));
                        }
                        points = f
                            .as_chunks::<3>()
                            .0
                            .iter()
                            .map(|p| Point3::new(p[0], p[1], p[2]))
                            .collect();
                    }
                    "connectivity" => connectivity = array::<usize>(&buffer)?,
                    "offsets" => offsets = array::<usize>(&buffer)?,
                    _ => {}
                }
                which.clear();
            }
            _ => {}
        }
    }
    let mut cells = vec![];
    let mut start = 0;
    for (element, end) in offsets.into_iter().enumerate() {
        let row = connectivity
            .get(start..end)
            .ok_or_else(|| fail("invalid cell offset"))?;
        if !matches!(row.len(), 4 | 10) || row.iter().any(|&i| i >= points.len()) {
            return Err(fail("invalid tetrahedron"));
        }
        if row.len() == 10 {
            let [a, b, c, d, ab, bc, ac, ad, bd, cd] = <[usize; 10]>::try_from(row).unwrap();
            // Split the central octahedron about a common diagonal. Each
            // shared quadratic triangle then has the same four subfaces.
            cells.extend(
                [
                    [a, ab, ac, ad],
                    [b, bc, ab, bd],
                    [c, ac, bc, cd],
                    [d, ad, bd, cd],
                    [ab, cd, ac, ad],
                    [ab, cd, ad, bd],
                    [ab, cd, bd, bc],
                    [ab, cd, bc, ac],
                ]
                .map(|t| (t, element)),
            );
        } else {
            cells.push(([row[0], row[1], row[2], row[3]], element));
        }

        start = end;
    }
    if start != connectivity.len() || cells.is_empty() {
        return Err(fail("no local tetrahedral mesh"));
    }
    Ok((points, cells))
}

fn exterior(cells: &[Cell]) -> Vec<Face> {
    use std::collections::btree_map::Entry;
    let mut outer = std::collections::BTreeMap::new();
    for &([a, b, c, d], element) in cells {
        for mut ids in [[a, b, c], [a, c, d], [a, b, d], [b, c, d]] {
            ids.sort_unstable();
            match outer.entry(ids) {
                Entry::Vacant(e) => {
                    e.insert(element);
                }
                Entry::Occupied(e) => {
                    e.remove();
                }
            }
        }
    }
    outer
        .into_iter()
        .map(|(ids, element)| Face { ids, element })
        .collect()
}

fn color(v: f64, lo: f64, hi: f64) -> Color32 {
    if !v.is_finite() {
        return Color32::GRAY;
    }
    let t = if hi > lo {
        ((v - lo) / (hi - lo)).clamp(0., 1.)
    } else {
        0.5
    };
    #[allow(clippy::cast_possible_truncation)]
    let hue = (1. - t) as f32 * 0.66;
    egui::ecolor::Hsva::new(hue, 0.95, 0.95, 1.).into()
}

impl View {
    fn grid(blob: &[u8], wire: bool) -> AppResult<Self> {
        let (points, skin, elements) = if blob.starts_with(&[0; 4]) {
            let preview =
                cw_simulation::lightmesh::Preview::parse(blob).map_err(|e| fail(e.message()))?;
            let boundary = preview.boundary();
            let mut skin = Vec::with_capacity(boundary.len() * 4);
            for ([a, b, c, ab, bc, ca], element) in boundary {
                skin.extend(
                    [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]
                        .map(|ids| Face { ids, element }),
                );
            }
            let points = preview
                .points
                .into_iter()
                .map(|[x, y, z]| Point3::new(x, y, z))
                .collect();
            (points, skin, preview.solids.len() + preview.triangles.len())
        } else {
            let (points, cells) = parse(blob)?;
            let n = cells.last().map_or(0, |(_, i)| i + 1);
            (points, exterior(&cells), n)
        };
        if skin.is_empty() {
            return Err(fail("mesh has no exterior faces"));
        }
        Ok(Self {
            points,
            skin,
            colors: vec![],
            nodal: true,
            legend: None,
            field: None,
            elements,
            wire,
        })
    }
    pub(super) fn read(
        study: &cw_simulation::Study,
        wire: bool,
        requested: &str,
    ) -> AppResult<Self> {
        let solved = study.result_state() == cw_simulation::StudyResultStates::UpToDateResultState;
        if study.mesh_state() != cw_simulation::StudyMeshStates::UpToDateMeshState && !solved {
            return Err(fail("generate the mesh after editing the study"));
        }
        let db = study.mesh_db();
        // An explicit mesh command has no field. Solution colouring, even
        // in wireframe, must use the grid that supplied the field indices.
        if wire
            && requested.is_empty()
            && let Some(bytes) = db.mesh_preview()
            && let Ok(view) = Self::grid(&bytes, true)
        {
            return Ok(view);
        }
        let fragment = db
            .mesh_fragments()
            .last()
            .ok_or_else(|| fail("generate a mesh with analysis data"))?;
        let blob = db.read_mesh_fragment_blob(fragment.id).map_err(fail)?;
        let mut view = Self::grid(&blob, wire)?;
        if blob.starts_with(&[0; 4]) {
            if wire && requested.is_empty() {
                return Ok(view);
            }
            return Err(fail("generate results on the analysis grid"));
        }
        if !solved {
            return Ok(view);
        }
        let choices = db
            .fields()
            .iter()
            .filter(|field| !matches!(field.values, FieldValues::Tensor2(_)));
        let field = if requested.is_empty() && study.is_thermal_transient() {
            choices.clone().rfind(|f| f.name.ends_with(": Temperature"))
        } else if requested.is_empty() {
            choices
                .clone()
                .find(|f| matches!(&f.values,FieldValues::Scalar(v) if v.len()==view.points.len()))
                .or_else(|| {
                    choices
                        .clone()
                        .find(|f| matches!(&f.values, FieldValues::Displacement(_)))
                })
        } else {
            choices.clone().find(|f| {
                f.name.eq_ignore_ascii_case(requested)
                    || f.name
                        .rsplit_once(": ")
                        .is_some_and(|(_, q)| q.eq_ignore_ascii_case(requested))
            })
        };
        let Some(field) = field else {
            return if requested.is_empty() {
                Ok(view)
            } else {
                Err(fail("select an available result field"))
            };
        };
        view.select(field)?;
        Ok(view)
    }

    fn select(&mut self, field: &cw_simulation::results::Field) -> AppResult<()> {
        let values: Vec<f64> = match &field.values {
            FieldValues::Scalar(v) => v.clone(),
            FieldValues::Displacement(v) | FieldValues::Vector(v) => {
                v.iter().map(|v| v.x.hypot(v.y).hypot(v.z)).collect()
            }
            FieldValues::Tensor2(_) => unreachable!(),
        };
        let nodal = values.len() == self.points.len();
        if !nodal && values.len() != self.elements {
            return Err(fail("field and mesh have different sizes"));
        }
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for &v in &values {
            if v.is_finite() {
                lo = lo.min(v);
                hi = hi.max(v);
            }
        }
        if !lo.is_finite() {
            return Err(fail("no finite field values"));
        }
        self.nodal = nodal;
        self.colors = values.into_iter().map(|v| color(v, lo, hi)).collect();
        self.legend = Some(format!("{}  {lo:.4e} … {hi:.4e}", field.name));
        self.field = Some(field.id);
        Ok(())
    }

    pub(super) fn result_window(
        &mut self,
        ctx: &egui::Context,
        study: &cw_simulation::Study,
    ) -> AppResult<()> {
        let Some(id) = self.field else { return Ok(()) };
        let fields = study.mesh_db().fields();
        let Some(current) = fields.iter().find(|f| f.id == id) else {
            return Ok(());
        };
        if fields.len() < 2 {
            return Ok(());
        }
        let mut next = current;
        egui::Window::new("Study results")
            .resizable(false)
            .default_width(240.)
            .show(ctx, |ui| {
                egui::ComboBox::from_id_salt("study-fields")
                    .selected_text(&current.name)
                    .show_ui(ui, |ui| {
                        for field in fields {
                            if !matches!(field.values, FieldValues::Tensor2(_))
                                && ui.selectable_label(field.id == id, &field.name).clicked()
                            {
                                next = field;
                            }
                        }
                    });
            });
        if next.id != id {
            self.select(next)?;
        }
        Ok(())
    }

    #[allow(clippy::cast_possible_truncation)]
    pub(super) fn paint(&self, painter: &Painter, camera: &Camera, rect: ViewRect, origin: Pos2) {
        let back = camera.basis().2;
        let screen: Vec<_> = self
            .points
            .iter()
            .map(|&p| {
                viewport::project(camera, rect, p).map(|xy| {
                    (
                        egui::pos2(origin.x + xy[0] as f32, origin.y + xy[1] as f32),
                        camera.target.vector_to(p).dot(back),
                    )
                })
            })
            .collect();
        let mut order = Vec::new();
        for f in &self.skin {
            if let [Some((p, a)), Some((q, b)), Some((r, c))] = f.ids.map(|k| screen[k]) {
                order.push((a + b + c, [p, q, r], f));
            }
        }
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut mesh = egui::Mesh::default();
        for (_, triangle, f) in order {
            let Ok(base) = u32::try_from(mesh.vertices.len()) else {
                break;
            };
            if base > u32::MAX - 15 {
                break;
            }
            for (p, k) in triangle.into_iter().zip(f.ids) {
                let idx = if self.nodal { k } else { f.element };
                mesh.colored_vertex(
                    p,
                    self.colors
                        .get(idx)
                        .copied()
                        .unwrap_or(Color32::from_gray(175)),
                );
            }
            mesh.add_triangle(base, base + 1, base + 2);
            if self.wire {
                for i in 0..3 {
                    let (a, b) = (triangle[i], triangle[(i + 1) % 3]);
                    let offset = (b - a).normalized().rot90() * 0.4;
                    for v in [a + offset, a - offset, b - offset, b + offset] {
                        mesh.colored_vertex(v, Color32::from_gray(40));
                    }
                    let k = base + 3 + 4 * i as u32;
                    mesh.add_triangle(k, k + 1, k + 2);
                    mesh.add_triangle(k, k + 2, k + 3);
                }
            }
        }
        painter.add(egui::Shape::mesh(mesh));
        if let Some(label) = &self.legend {
            painter.text(
                origin + egui::vec2(16., 12.),
                egui::Align2::LEFT_TOP,
                label,
                egui::FontId::proportional(13.),
                Color32::BLACK,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn light_sheet_and_volume_preview_render_the_same_quadratic_skin() {
        let mut raw = vec![0; 4];
        raw.extend_from_slice(&10_u32.to_le_bytes());
        for point in [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [0.5, 0., 0.],
            [0.5, 0.5, 0.],
            [0., 0.5, 0.],
            [0., 0., 0.5],
            [0.5, 0., 0.5],
            [0., 0.5, 0.5],
        ] {
            for n in point {
                raw.extend_from_slice(&f32::to_le_bytes(n));
            }
        }
        let body = |tag: u16, records: &[u32]| {
            let mut grid = raw.clone();
            grid.extend_from_slice(&tag.to_le_bytes());
            grid.extend_from_slice(&1_u32.to_le_bytes());
            for k in records {
                grid.extend_from_slice(&k.to_le_bytes());
            }
            View::grid(&grid, true).unwrap()
        };
        let part = body(0x0601, &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
        let sheet = body(0x0401, &[0, 2, 1, 6, 5, 4]);
        assert_eq!(part.skin.len(), 16);
        assert_eq!(sheet.skin.len(), 4);
        assert_eq!(part.elements, 1);
        assert_eq!(part.points[5], Point3::new(50., 50., 0.));
        assert!(
            sheet
                .skin
                .iter()
                .all(|t| part.skin.iter().any(|f| f.ids == t.ids && f.element == 0))
        );
        assert!(View::grid(&raw, true).is_err());
    }

    #[test]
    fn surface_cancels_common_faces_and_maps_quadratic_triangles_to_the_parent() {
        let corners = [([0, 1, 2, 3], 0), ([2, 1, 0, 4], 1)];
        let boundary = exterior(&corners);
        assert_eq!(boundary.len(), 6);
        assert!(boundary.iter().all(|f| f.ids != [0, 1, 2]));
        let data = br#"<Piece><Points><DataArray>0 0 0 1 0 0 0 1 0 0 0 1
        0.5 0 0 0.5 0.5 0 0 0.5 0 0 0 0.5 0.5 0 0.5 0 0.5 0.5</DataArray></Points>
        <Cells><DataArray Name="connectivity">0 1 2 3 4 5 6 7 8 9</DataArray>
        <DataArray Name="offsets">10</DataArray></Cells></Piece>"#;
        let (nodes, tets) = parse(data).unwrap();
        assert_eq!(nodes.len(), 10);
        let boundary = exterior(&tets);
        assert_eq!(boundary.len(), 16);
        assert!(boundary.iter().all(|f| f.element == 0));
        assert!(parse(&data[..data.len() - 4]).is_err());
    }
}
