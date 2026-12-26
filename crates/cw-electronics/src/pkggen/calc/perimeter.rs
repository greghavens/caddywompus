//! Dual and quad surface-mount packages with a uniform pitch.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Perimeter(pub Base);
fn nominal(u: &Record, key: &str) -> GenResult<f64> {
    Ok((u.f(&format!("{key}Max"))? + u.f(&format!("{key}Min"))?) / 2.)
}
impl Perimeter {
    fn kind(&self) -> &str {
        &self.0.pkg_type
    }
    fn quad(&self) -> bool {
        matches!(self.kind(), "qfn" | "qfp" | "plcc")
    }
    fn flat(&self) -> bool {
        matches!(self.kind(), "qfn" | "son")
    }
    fn counts(&self) -> GenResult<(i64, i64)> {
        let u = &self.0.ui;
        let h = u.i("horizontalPadCount")?;
        let v = if self.quad() {
            u.i("verticalPadCount")?
        } else {
            0
        };
        if !(1..=16384).contains(&h)
            || !(0..=16384).contains(&v)
            || (!self.quad() && h % 2 != 0)
            || (self.quad() && v == 0)
        {
            return Err(GenError::BadValue("pad count".into()));
        }
        Ok((if self.quad() { h } else { h / 2 }, v))
    }
    fn span(&self, second: bool) -> &'static str {
        match (self.flat(), second) {
            (true, false) => "bodyWidth",
            (true, true) => "bodyLength",
            (false, false) => "horizontalLeadToLeadSpan",
            (false, true) => "verticalLeadToLeadSpan",
        }
    }
    fn thermal(&self) -> bool {
        self.0.ui.get("hasThermalPad") == Some(&Value::Bool(true))
    }
    fn lands(&self, second: bool) -> GenResult<(f64, f64, f64)> {
        let u = &self.0.ui;
        if u.b("hasCustomFootprint")? {
            let len = u.f("customPadLength")?;
            return Ok((
                len,
                u.f("customPadWidth")?,
                u.f(if second {
                    "customPadSpan2"
                } else {
                    "customPadSpan1"
                })? - len,
            ));
        }
        let goals = if self.kind() == "plcc" {
            ipc::PLCC
        } else if self.kind() == "oscillator_j" {
            ipc::OSCILLATOR_JLEAD
        } else if self.kind() == "oscillator_l" {
            ipc::OSCILLATOR_LBEND
        } else if self.flat() {
            ipc::NOLEAD
        } else if matches!(
            self.kind(),
            "plcc" | "soj" | "oscillator_j" | "oscillator_l"
        ) {
            ipc::SOJ
        } else if u.f("verticalPinPitch")? > ipc::GULLWING_PITCH_TH {
            ipc::GULLWING_GT
        } else {
            ipc::GULLWING_LTE
        };
        let density = u.i("densityLevel")?;
        let (toe, heel, side) = (
            pick(&goals.toe, density)?,
            pick(&goals.heel, density)?,
            pick(&goals.side, density)?,
        );
        let span = self.span(second);
        let (a, b) = (u.f(&format!("{span}Min"))?, u.f(&format!("{span}Max"))?);
        let (c, d) = if matches!(
            self.kind(),
            "plcc" | "soj" | "oscillator_j" | "oscillator_l"
        ) {
            let center = u.f(if second {
                "terminalCenterToCenterDistance2"
            } else {
                "terminalCenterToCenterDistance"
            })?;
            (a - center, b - center)
        } else {
            (u.f("padWidthMin")?, u.f("padWidthMax")?)
        };
        let (e, f) = (u.f("padHeightMin")?, u.f("padHeightMax")?);
        if self.flat()
            || matches!(
                self.kind(),
                "plcc" | "soj" | "oscillator_j" | "oscillator_l"
            )
        {
            smd_data(u, a, b, c, d, e, f, toe, heel, side)
        } else {
            smd_data1(
                u,
                b,
                a,
                d,
                c,
                f,
                e,
                u.f(if second {
                    "bodyLengthMax"
                } else {
                    "bodyWidthMax"
                })?,
                toe,
                heel,
                side,
            )
        }
    }
}
impl Calculator for Perimeter {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let (n, m) = self.counts()?;
        let pitch = u.f("verticalPinPitch")?;
        let first = self.lands(false)?;
        let second = if self.quad() {
            self.lands(true)?
        } else {
            first
        };
        let mut out = Vec::new();
        for side in 0..4 {
            let rotated = side % 2 == 1;
            let count = if rotated { m } else { n };
            let (len, width, span) = if rotated { second } else { first };
            let sign = if side < 2 { 1. } else { -1. };
            for i in 0..count {
                let v = sign * (0.5 * (count - 1) as f64 - i as f64) * pitch;
                let v = if self.kind() == "plcc" { v } else { v + 0. };
                let (x, y) = if rotated {
                    (-v, -sign * span / 2.)
                } else {
                    (-sign * span / 2., v)
                };
                let mut pad = Smd::new(x, y, len, width);
                if rotated {
                    pad.angle = Some("R90.0".into())
                }
                pad.name = if self.kind() == "plcc" {
                    ((out.len() as i64 - n / 2).rem_euclid(2 * (n + m)) + 1).to_string()
                } else {
                    (out.len() + 1).to_string()
                };
                pad.roundness = Some(smd_pad_roundness(u)?);
                out.push(pad.into())
            }
        }
        if self.thermal() {
            let (x, y) = (u.f("thermalPadLength")?, u.f("thermalPadWidth")?);
            let mut pad = Smd::new(0., 0., x, y);
            pad.name = (out.len() + 1).to_string();
            pad.thermals = Some("no".into());
            let paste = u.b("thermalPadSolderPasteOverride")?;
            if paste {
                pad.cream = Some("no".into())
            }
            out.push(pad.into());
            if paste {
                let (rows, cols) = (
                    u.i("thermalPadSolderPasteStencilRowCount")?,
                    u.i("thermalPadSolderPasteStencilColCount")?,
                );
                if rows <= 0 || cols <= 0 || rows.saturating_mul(cols) > 65536 {
                    return Err(GenError::BadValue("stencil count".into()));
                }
                build_solder_paste_of_thermal_pad(
                    &mut out,
                    x,
                    y,
                    rows,
                    cols,
                    u.f("thermalPadSolderPasteStencilApertureLength")?,
                    u.f("thermalPadSolderPasteStencilApertureWidth")?,
                    u.f("thermalPadSolderPasteStencilApertureGapX")?,
                    u.f("thermalPadSolderPasteStencilApertureGapY")?,
                )
            }
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let x = silkscreen_body_width(u, map)? / 2.;
        let y = silkscreen_body_length(u, map)? / 2.;
        let stroke = ipc::SILK_STROKE_WIDTH;
        let top = (n - 1) as f64 * pitch / 2.;
        if self.kind() == "plcc" {
            build_silkscreen_pin_one_marker(
                &mut out,
                -first.2 / 2.,
                0.,
                first.0,
                first.1,
                2. * x,
                true,
            )
        } else {
            build_silkscreen_pin_one_marker(
                &mut out,
                -first.2 / 2.,
                top,
                first.0,
                first.1,
                2. * x,
                false,
            );
        }
        let dy = top + first.1 / 2. + ipc::SILK_CLEARANCE;
        let dx = (m - 1) as f64 * pitch / 2. + second.1 / 2. + ipc::SILK_CLEARANCE;
        let mut wire = |a, b, c, d| out.push(Wire::new(a, b, c, d, stroke).into());
        if !self.quad() {
            for sign in [1., -1.] {
                let y1 = sign * y.max(dy);
                if y > dy {
                    wire(-x, sign * dy, -x, y1)
                }
                wire(-x, y1, x, y1);
                if y > dy {
                    wire(x, y1, x, sign * dy)
                }
            }
        } else {
            let corners = [(-1., 1.), (1., 1.), (-1., -1.), (1., -1.)];
            for (s, t) in corners {
                if y > dy {
                    if self.flat() && s < 0. {
                        wire(s * x, t * dy, s * x, t * y)
                    } else {
                        wire(s * x, t * y, s * x, t * dy)
                    }
                }
                if self.flat() && x > dx {
                    wire(s * x, t * y, s * dx, t * y)
                }
            }
            if !self.flat() && x > dx {
                for (s, t) in corners {
                    wire(s * x, t * y, s * dx, t * y)
                }
            }
        }
        build_assembly_body_outline(
            &mut out,
            u.f("bodyWidthMax")?,
            u.f("bodyLengthMax")?,
            stroke,
        );
        build_footprint_text_default(
            &mut out,
            (!self.kind().starts_with("oscillator_")).then_some(0.),
        )?;
        Ok(out)
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut model = Record::new();
        model.set("type", self.kind());
        let fields: &[(&str, &str)] = match self.kind() {
            "plcc" => &[
                ("A", "bodyHeightMax"),
                ("A1", "bodyOffsetMin"),
                ("b", "padHeightMax"),
                ("D", "verticalLeadToLeadSpanMax"),
                ("E", "horizontalLeadToLeadSpanMax"),
                ("E1", "bodyWidthMax"),
                ("D1", "bodyLengthMax"),
                ("D2", "terminalCenterToCenterDistance2"),
                ("E2", "terminalCenterToCenterDistance"),
            ],
            "soj" | "oscillator_j" | "oscillator_l" => &[
                ("A", "bodyHeightMax"),
                ("A1", "bodyOffsetMin"),
                ("E", "horizontalLeadToLeadSpanMax"),
                ("E1", "bodyWidthMax"),
                ("E2", "terminalCenterToCenterDistance"),
                ("D", "bodyLengthMax"),
                ("b", "padHeightMax"),
            ],
            "son" => &[
                ("A", "bodyHeightMax"),
                ("D", "bodyLengthMax"),
                ("b", "padHeightMax"),
                ("E", "bodyWidthMax"),
            ],
            "qfn" => &[
                ("A", "bodyHeightMax"),
                ("E", "bodyLengthMax"),
                ("b", "padHeightMax"),
                ("D", "bodyWidthMax"),
            ],
            "qfp" => &[
                ("A", "bodyHeightMax"),
                ("E1", "bodyWidthMax"),
                ("D1", "bodyLengthMax"),
                ("A1", "bodyOffsetMin"),
                ("b", "padHeightMax"),
                ("D", "verticalLeadToLeadSpanMax"),
                ("E", "horizontalLeadToLeadSpanMax"),
            ],
            _ => &[
                ("A", "bodyHeightMax"),
                ("E1", "bodyWidthMax"),
                ("D", "bodyLengthMax"),
                ("A1", "bodyOffsetMin"),
                ("b", "padHeightMax"),
                ("E", "horizontalLeadToLeadSpanMax"),
            ],
        };
        for &(k, v) in fields {
            if k == "A1" && self.kind() == "oscillator_l" {
                continue;
            }
            model.set(k, u.req(v)?.clone())
        }
        model.set("e", u.req("verticalPinPitch")?.clone());
        if !matches!(
            self.kind(),
            "plcc" | "soj" | "oscillator_j" | "oscillator_l"
        ) {
            model.set(
                "L",
                if self.kind() == "son" {
                    u.f("padWidthMax")?
                } else {
                    nominal(u, "padWidth")?
                },
            )
        }
        let (n, m) = self.counts()?;
        if self.kind() == "plcc" {
            model.set("EPins", m * 2);
            model.set("DPins", n * 2)
        } else if self.kind() == "qfn" {
            model.set("EPins", n);
            model.set("DPins", m)
        } else {
            model.set("DPins", n * 2);
            if self.quad() {
                model.set("EPins", m * 2)
            }
        }
        if self.thermal() {
            model.set("thermal", 1i64);
            if self.kind() == "qfn" {
                model.set("D1", u.f("thermalPadLength")?);
                model.set("E1", u.f("thermalPadWidth")?);
            } else {
                model.set("E2", u.f("thermalPadLength")?);
                model.set("D2", u.f("thermalPadWidth")?);
            }
        }
        Ok(model)
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut md = base_metadata(self, false)?;
        let u = &self.0.ui;
        let (n, m) = self.counts()?;
        if self.kind().starts_with("oscillator_") {
            md.set("ipcFamily", "OSCIL");
            md.set("pins", (n * 2).to_string());
            return Ok(md);
        }
        md.set("ipcFamily", self.kind().to_uppercase());
        if self.kind() != "plcc" {
            md.set("pitch", r4(Num::Float(u.f("verticalPinPitch")? * 10.)));
        }
        md.set("pins", ((n + m) * 2).to_string());
        if !self.flat() {
            md.set(
                "leadSpan",
                r4(Num::Float(nominal(u, self.span(false))? * 10.)),
            );
            if self.quad() {
                md.set(
                    "leadSpan2",
                    r4(Num::Float(nominal(u, self.span(true))? * 10.)),
                )
            }
        }
        Ok(md)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let (n, m) = self.counts()?;
        let mut name = self.kind().to_uppercase();
        let size = |x: f64| (x * 1000.) as i64;
        let dim = |key| nominal(u, key).map(size);
        name.push_str(&format!("{}P", size(u.f("verticalPinPitch")?)));
        if self.kind().starts_with("oscillator_") {
            let kind = if self.kind() == "oscillator_l" {
                "OSCL"
            } else {
                "OSCJ"
            };
            let level = if u.b("hasCustomFootprint")? {
                ""
            } else {
                density_level_for_smd(u.i("densityLevel")?)
            };
            return Ok(format!(
                "{kind}{}P{}X{}X{}-{}{level}",
                size(u.f("verticalPinPitch")?),
                dim("bodyLength")?,
                dim("bodyWidth")?,
                size(u.f("bodyHeightMax")?),
                n * 2
            ));
        }
        if self.flat() || self.quad() {
            name.push_str(&format!("{}X", dim(self.span(self.kind() != "son"))?))
        }
        name.push_str(&format!(
            "{}X{}-{}",
            dim(self.span(self.kind() == "son"))?,
            size(u.f("bodyHeightMax")?),
            (n + m) * 2 + i64::from(self.thermal())
        ));
        if self.thermal() {
            let mut a = size(u.f("thermalPadLength")?);
            let mut b = size(u.f("thermalPadWidth")?);
            if self.kind() == "qfn" {
                std::mem::swap(&mut a, &mut b)
            }
            name.push_str(&format!("T{a}"));
            if a != b {
                name.push_str(&format!("X{b}"))
            }
        }
        if !u.b("hasCustomFootprint")? {
            name.push_str(density_level_for_smd(u.i("densityLevel")?))
        }
        Ok(name)
    }
    fn package_description(&mut self) -> GenResult<String> {
        let (n, m) = self.counts()?;
        Ok(format!(
            "{}-lead {} on {} mm pitch",
            2 * (n + m),
            self.kind().to_uppercase(),
            f2(10. * self.0.ui.f("verticalPinPitch")?)
        ))
    }
}
