//! ASCII laser projection drawings with 3D polylines.

use super::Trail;
use crate::{CamError, CamResult};
use cw_math::Point3;
use cw_translators::{
    InsUnits,
    formats::{
        cad::CadKind,
        dxf::{read_dxf, real},
    },
};
use std::collections::BTreeSet;
use std::fmt::{Display, Write};

#[derive(Default)]
struct Drawing(String);
impl Drawing {
    fn pair(&mut self, code: i32, value: impl Display) {
        let _ = write!(self.0, "{code:>3}\r\n{value}\r\n");
    }
    fn section(&mut self, name: &str) {
        self.pair(0, "SECTION");
        self.pair(2, name);
    }
    fn point(&mut self, p: &[f64]) {
        for (code, &v) in [10, 20, 30].iter().zip(p) {
            self.pair(*code, real(v));
        }
    }
    fn entity(&mut self, name: &str, layer: &str) {
        self.pair(0, name);
        self.pair(8, layer);
    }
}

/// Write a millimetre drawing. Layer names come from the trails.
/// Coordinates retain the tool surface height.
///
/// # Errors
/// Rejects empty drawings, invalid layers and incomplete geometry.
pub fn write(trails: &[Trail]) -> CamResult<String> {
    if trails.is_empty() {
        return Err(CamError::bad_call("empty projection"));
    }
    let mut layers = BTreeSet::from(["0"]);
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mm = |p: Point3| p.as_array().map(|v| v * 10.);
    for trail in trails {
        if trail.layer.trim().is_empty()
            || trail
                .layer
                .chars()
                .any(|c| !c.is_ascii() || c.is_control() || "<>/\\\":;?*|=,".contains(c))
        {
            return Err(CamError::bad_call("invalid projection layer"));
        }
        if trail.points.len() < if trail.closed { 3 } else { 2 } {
            return Err(CamError::bad_call("incomplete projection contour"));
        }
        layers.insert(&trail.layer);
        for &p in &trail.points {
            for (k, x) in mm(p).into_iter().enumerate() {
                if !x.is_finite() {
                    return Err(CamError::bad_call("invalid projection point"));
                }
                min[k] = min[k].min(x);
                max[k] = max[k].max(x);
            }
        }
    }
    let mut d = Drawing::default();
    d.section("HEADER");
    d.pair(9, "$ACADVER");
    d.pair(1, "AC1009");
    d.pair(9, "$INSUNITS");
    d.pair(70, 4);
    for (key, p) in [
        ("$EXTMIN", &min[..]),
        ("$EXTMAX", &max[..]),
        ("$LIMMIN", &min[..2]),
        ("$LIMMAX", &max[..2]),
    ] {
        d.pair(9, key);
        d.point(p);
    }
    d.pair(0, "ENDSEC");
    d.section("TABLES");
    d.pair(0, "TABLE");
    d.pair(2, "LTYPE");
    d.pair(70, 1);
    d.pair(0, "LTYPE");
    d.pair(2, "CONTINUOUS");
    d.pair(70, 0);
    d.pair(3, "");
    d.pair(72, 65);
    d.pair(73, 0);
    d.pair(40, 0);
    d.pair(0, "ENDTAB");
    d.pair(0, "TABLE");
    d.pair(2, "LAYER");
    d.pair(70, layers.len());
    for layer in layers {
        d.pair(0, "LAYER");
        d.pair(2, layer);
        d.pair(70, 0);
        d.pair(62, 7);
        d.pair(6, "CONTINUOUS");
    }
    d.pair(0, "ENDTAB");
    d.pair(0, "ENDSEC");
    d.section("ENTITIES");
    for trail in trails {
        d.entity("POLYLINE", &trail.layer);
        d.pair(66, 1);
        d.point(&[0.; 3]);
        d.pair(70, 8 | i32::from(trail.closed));
        for &p in &trail.points {
            d.entity("VERTEX", &trail.layer);
            d.point(&mm(p));
            d.pair(70, 32);
        }
        d.entity("SEQEND", &trail.layer);
    }
    d.pair(0, "ENDSEC");
    d.pair(0, "EOF");
    Ok(d.0)
}

/// Read a 3D polyline projection file into centimetres.
///
/// # Errors
/// Rejects invalid DXF data and unsupported or empty geometry.
pub fn read(bytes: &[u8]) -> CamResult<Vec<Trail>> {
    let (db, _) = read_dxf(bytes).map_err(|e| CamError::bad_call(e.to_string()))?;
    let cm = InsUnits::cm_factor_of_code(i32::from(db.insunits));
    let mut out = Vec::new();
    for entity in db.entities {
        let CadKind::Polyline3d { points, closed } = entity.kind else {
            return Err(CamError::bad_call("expected 3D polylines"));
        };
        let layer = db
            .layers
            .get(entity.layer)
            .ok_or_else(|| CamError::bad_call("missing projection layer"))?;
        if points.len() < if closed { 3 } else { 2 } {
            return Err(CamError::bad_call("incomplete projection contour"));
        }
        out.push(Trail {
            layer: layer.name.clone(),
            closed,
            points: points
                .into_iter()
                .map(|p| Point3::new(p.x * cm, p.y * cm, p.z * cm))
                .collect(),
        });
    }
    if out.is_empty() {
        return Err(CamError::bad_call("missing projection geometry"));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn projection_keeps_layers_heights_and_closure() -> CamResult<()> {
        let mut paths = vec![
            Trail {
                layer: "PLY".into(),
                points: vec![
                    Point3::ORIGIN,
                    Point3::new(1., 0., 0.5),
                    Point3::new(1., 1., -1.),
                ],
                closed: true,
            },
            Trail {
                layer: "SEED".into(),
                points: vec![Point3::ORIGIN, Point3::new(2., 3., 4.)],
                closed: false,
            },
        ];
        let text = write(&paths)?;
        assert!(text.contains("$EXTMAX\r\n 10\r\n20.0\r\n 20\r\n30.0\r\n 30\r\n40.0"));
        assert_eq!(read(text.as_bytes())?, paths);
        paths[0].layer = "invalid\nlayer".into();
        assert!(write(&paths).is_err());
        Ok(())
    }
}
