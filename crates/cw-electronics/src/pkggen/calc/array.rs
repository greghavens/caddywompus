//! Arrays with extended end contacts or a pair of transverse lands.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Array(pub Base);
impl Array {
    fn four(&self) -> bool {
        self.0.pkg_type == "chiparray4sideflat"
    }
    fn convex(&self) -> bool {
        self.0.pkg_type.ends_with("convex")
    }
    fn land(&self, outer: bool) -> GenResult<(f64, f64, f64)> {
        let u = &self.0.ui;
        let rotated = self.four() && outer;
        if u.b("hasCustomFootprint")? {
            let length = u.f(if rotated {
                "customOddPadLength"
            } else {
                "customPadLength"
            })?;
            return Ok((
                length,
                u.f(if outer {
                    "customOddPadWidth"
                } else {
                    "customPadWidth"
                })?,
                length
                    + u.f(if rotated {
                        "customPadToPadGap1"
                    } else {
                        "customPadToPadGap"
                    })?,
            ));
        }
        let bounds =
            |k: &str| Ok::<_, GenError>((u.f(&format!("{k}Min"))?, u.f(&format!("{k}Max"))?));
        let (a, b) = bounds(if rotated { "bodyLength" } else { "bodyWidth" })?;
        let (c, d) = bounds(if rotated { "oddPadWidth" } else { "padWidth" })?;
        let (e, f) = bounds(if outer { "oddPadHeight" } else { "padHeight" })?;
        let i = u.i("densityLevel")?;
        let g = ipc::CHIPARRAY;
        smd_data(
            u,
            a,
            b,
            c,
            d,
            e,
            f,
            pick(&g.toe, i)?,
            pick(&g.heel, i)?,
            pick(&g.side, i)?,
        )
    }
}
impl Calculator for Array {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let mut out = Vec::new();
        let total = u.i("horizontalPadCount")?;
        if total % 2 != 0 || !(4..=16384).contains(&total) {
            return Err(GenError::BadValue("horizontalPadCount".into()));
        }
        let n = total / 2 - i64::from(self.four());
        let pitch = u.f("verticalPinPitch")?;
        let top = (n - 1) as f64 * pitch / 2.;
        let mut pad = |x, y, (l, w, _): (f64, f64, f64), rot: bool| -> GenResult<()> {
            let mut p = Smd::new(x, y, l, w);
            p.name = (out.len() + 1).to_string();
            p.roundness = Some(smd_pad_roundness(u)?);
            if rot {
                p.angle = Some("R90.0".into())
            }
            out.push(p.into());
            Ok(())
        };
        let normal = self.land(false)?;
        let edge = if self.convex() || self.four() {
            self.land(true)?
        } else {
            normal
        };
        for sign in [1., -1.] {
            if self.four() {
                pad(0., sign * edge.2 / 2., edge, true)?
            }
            for i in 0..n {
                let size = if self.convex() && (i == 0 || i == n - 1) {
                    edge
                } else {
                    normal
                };
                pad(
                    -sign * size.2 / 2.,
                    sign * ((n - 1) as f64 / 2. - i as f64) * pitch + 0.,
                    size,
                    false,
                )?
            }
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let x = silkscreen_body_width(u, map)? / 2.;
        let y = silkscreen_body_length(u, map)? / 2.;
        let s = ipc::SILK_STROKE_WIDTH;
        if self.four() {
            let a = top + normal.1 / 2. + ipc::SILK_CLEARANCE;
            let b = edge.1 / 2. + ipc::SILK_CLEARANCE;
            let r = ipc::SILK_DOT_PIN_MARKER_SIZE / 2.;
            out.push(Circle::new(-b - r, y + r + ipc::SILK_PIN_MARKER_DOT_CLEARANCE, 0., r).into());
            for (i, j) in [(-1., 1.), (1., 1.), (-1., -1.), (1., -1.)] {
                if a < y {
                    out.push(Wire::new(i * x, j * a, i * x, j * y, s).into())
                }
                if b < x {
                    out.push(Wire::new(i * x, j * y, i * b, j * y, s).into())
                }
            }
        } else {
            build_silkscreen_pin_one_marker(
                &mut out,
                -edge.2 / 2.,
                top,
                edge.0,
                edge.1,
                x * 2.,
                false,
            );
            let a = top + edge.1 / 2. + ipc::SILK_CLEARANCE;
            for j in [1., -1.] {
                let y1 = j * if a < y { y } else { a + s / 2. };
                if a < y {
                    out.push(Wire::new(-x, y1, -x, j * a, s).into())
                }
                out.push(Wire::new(-x, y1, x, y1, s).into());
                if a < y {
                    out.push(Wire::new(x, j * a, x, y1, s).into())
                }
            }
        }
        build_assembly_body_outline(&mut out, u.f("bodyWidthMax")?, u.f("bodyLengthMax")?, s);
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let mut m = Record::new();
        let u = &self.0.ui;
        m.set("type", self.0.pkg_type.as_str());
        for (k, v) in [
            ("A", "bodyHeightMax"),
            ("D", "bodyLengthMax"),
            ("b", "padHeightMax"),
            ("b1", "oddPadHeightMax"),
            ("E", "bodyWidthMax"),
            ("e", "verticalPinPitch"),
            ("L", "padWidthMax"),
            ("L1", "oddPadWidthMax"),
        ] {
            if (k != "b1" || self.convex() || self.four()) && u.has(v) {
                m.set(k, u.req(v)?.clone())
            }
        }
        m.set(
            if self.four() { "N" } else { "DPins" },
            u.req("horizontalPadCount")?.clone(),
        );
        for k in ["color_r", "color_g", "color_b"] {
            m.set(k, 10i64)
        }
        if !self.convex() {
            m.set("isFlatLead", i64::from(u.is("leadShapeType", "Flat")?))
        }
        Ok(m)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let prefix = if u.is("componentFamily", "Resistor")? {
            "RES"
        } else {
            "CAP"
        };
        let shape = if self.convex() {
            "XS"
        } else if u.is("leadShapeType", "Concave")? {
            "V"
        } else {
            "F"
        };
        let size = |k| {
            Ok::<_, GenError>(
                ((u.f(&format!("body{k}Min"))? + u.f(&format!("body{k}Max"))?) * 500.) as i64,
            )
        };
        let level = if u.b("hasCustomFootprint")? {
            ""
        } else {
            density_level_for_smd(u.i("densityLevel")?)
        };
        Ok(format!(
            "{prefix}CA{shape}{}P{}X{}X{}-{}{level}",
            (u.f("verticalPinPitch")? * 1000.) as i64,
            size("Length")?,
            size("Width")?,
            (u.f("bodyHeightMax")? * 1000.) as i64,
            u.i("horizontalPadCount")?
        ))
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{} array with {} contacts",
            self.0.ui.s("componentFamily")?,
            self.0.ui.i("horizontalPadCount")?
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, false)?;
        let u = &self.0.ui;
        m.set("ipcFamily", "CHIPARR");
        m.set("pins", u.i("horizontalPadCount")?.to_string());
        m.set("pitch", r4(Num::Float(u.f("verticalPinPitch")? * 10.)));
        Ok(m)
    }
}
