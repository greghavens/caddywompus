//! Two-terminal through-hole components.
use super::*;
pub(super) struct Pair(pub Base);
impl Pair {
    fn kind(&self) -> &str {
        &self.0.pkg_type
    }
    fn wire(&self) -> GenResult<f64> {
        self.0.ui.f(if self.kind() == "crystal_hc49" {
            "terminalWidth"
        } else {
            "terminalWidthMax"
        })
    }
    fn bend(&self) -> GenResult<(f64, f64)> {
        let wire = self.wire()?;
        let table = if wire <= ipc::AXIAL_THRESHOLDS[0] {
            ipc::AXIAL_RANGE1
        } else if wire <= ipc::AXIAL_THRESHOLDS[1] {
            ipc::AXIAL_RANGE2
        } else {
            ipc::AXIAL_RANGE3
        };
        Ok((
            wire * table[3],
            pick(&table[..3], self.0.ui.i("densityLevel")?)?,
        ))
    }
    fn pitch(&self) -> GenResult<f64> {
        let u = &self.0.ui;
        if self.kind() == "axial_resistor" && !u.b("pitchOverride")? {
            let (r, l) = self.bend()?;
            Ok(u.f("bodyWidthMax")? + 2. * (r + l))
        } else {
            u.f("verticalPinPitch")
        }
    }
    fn polarized(&self) -> bool {
        self.0.ui.get("componentFamily").and_then(Value::as_str) == Some("Polarized Capacitor")
    }
}
impl Calculator for Pair {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("type", self.kind());
        m.set("A", u.req("bodyHeightMax")?.clone());
        if self.kind() == "radial_round_led" {
            m.set("A1", u.req("bodyOffset")?.clone())
        }
        if matches!(self.kind(), "crystal_hc49" | "axial_resistor") {
            m.set("E", u.req("bodyLengthMax")?.clone())
        }
        m.set("D", u.req("bodyWidthMax")?.clone());
        if self.kind() == "radial_dipped_rectangle" {
            m.set("E", u.req("bodyLengthMax")?.clone())
        }
        m.set("b", self.wire()?);
        if self.kind() == "radial_round_led" {
            m.set("c", u.req("terminalThicknessMax")?.clone())
        }
        if self.kind() == "axial_resistor" {
            let (r, l) = self.bend()?;
            m.set("R", r);
            m.set(
                "L1",
                if u.b("pitchOverride")? {
                    (self.pitch()? - u.f("bodyWidthMax")?) / 2. - r
                } else {
                    l
                },
            );
        } else {
            m.set("e", self.pitch()?)
        }
        if self.kind() != "crystal_hc49" {
            if self.kind() == "radial_dipped_rectangle" {
                m.set("isLED", 0i64)
            } else if self.kind() == "radial_round_led" {
                m.set(
                    "isRectangularTerminal",
                    i64::from(u.is("leadShape", "Rectangle")?),
                )
            } else {
                m.set("isPolarized", i64::from(self.polarized()))
            }
            let rgb = if self.kind() == "axial_resistor" {
                0xdeb57f
            } else {
                let s = u.s("bodyColor")?.trim_start_matches('#');
                i64::from_str_radix(s, 16).map_err(|_| GenError::BadValue("bodyColor".into()))?
            };
            for (k, shift) in [("color_r", 16), ("color_g", 8), ("color_b", 0)] {
                m.set(k, (rgb >> shift) & 255i64)
            }
        }
        Ok(m)
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let x = self.pitch()? / 2.;
        let wire = if self.kind() == "radial_round_led" && u.is("leadShape", "Rectangle")? {
            self.wire()?.hypot(u.f("terminalThicknessMax")?)
        } else {
            self.wire()?
        };
        let density = u.i("densityLevel")?;
        let (d, h) = if u.b("hasCustomFootprint")? {
            (u.f("customPadDiameter")?, u.f("customHoleDiameter")?)
        } else {
            (
                pad_diameter(density, wire, u.f("padToHoleRatio")?)?,
                pad_drill_size(density, wire)?,
            )
        };
        let mut out = Vec::new();
        for (i, p) in [-x, x].into_iter().enumerate() {
            let mut pad = Pad::new(p, 0., d, h);
            pad.shape = u.s("padShape")?.into();
            pad.name = if self.kind() == "radial_round_led" {
                ["A", "C"][i].into()
            } else {
                (i + 1).to_string()
            };
            out.push(pad.into())
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let w = silkscreen_body_width(u, map)?;
        let l = silkscreen_body_length(u, map)?;
        let (mw, ml) = (u.f("bodyWidthMax")?, u.f("bodyLengthMax")?);
        let s = ipc::SILK_STROKE_WIDTH;
        let gap = ipc::SILK_CLEARANCE + d / 2.;
        match self.kind() {
            "crystal_hc49" => {
                for (layer, a, b) in [(21, w, l), (51, mw, ml)] {
                    let r = b / 2.;
                    let z = a / 2. - r;
                    for sign in [-1., 1.] {
                        out.push(
                            Wire::new(sign * z, r, sign * z, -r, s)
                                .on(layer)
                                .arc(-180. * sign)
                                .into(),
                        )
                    }
                    for y in [r, -r] {
                        out.push(Wire::new(-z, y, z, y, s).on(layer).into())
                    }
                }
            }
            "radial_ecap" | "radial_round_led" => {
                let led = self.kind() == "radial_round_led";
                if led {
                    let r = w / 2.;
                    let x = r * 0.9;
                    let y = sqrt(r * r - x * x)?;
                    let sweep = -(-0.9_f64).acos().to_degrees();
                    out.push(Wire::new(-r, 0., x, y, s).arc(sweep).into());
                    out.push(Wire::new(x, -y, -r, 0., s).arc(sweep).into());
                    out.push(Wire::new(x, y, x, -y, s).into());
                }
                for (layer, r) in [(21, w / 2.), (51, mw / 2.)] {
                    if led && layer == 21 {
                        continue;
                    }
                    let mut c = Circle::new(0., 0., s, r);
                    c.layer = layer;
                    out.push(c.into())
                }
                if led || self.polarized() {
                    // The rounded angle affects the last exported coordinate digit.
                    let radius = w / 2. + ipc::SILK_CLEARANCE + s / 2.;
                    let angle = 2.35619_f64;
                    let a = -radius * angle.cos();
                    let b = radius * angle.sin() + 0.0375;
                    out.push(Wire::new(-a - 0.0375, b, -a + 0.0375, b, s).into());
                    out.push(Wire::new(-a, b + 0.0375, -a, b - 0.0375, s).into());
                }
            }
            "axial_resistor" => {
                let mut rect = Vec::new();
                build_assembly_body_outline(&mut rect, w, l, s);
                for e in rect {
                    if let Elem::Wire(v) = e {
                        out.push(v.on(21).into())
                    }
                }
                if x - gap > w / 2. {
                    for sign in [-1., 1.] {
                        out.push(Wire::new(sign * w / 2., 0., sign * (x - gap), 0., s).into())
                    }
                }
                build_assembly_body_outline(&mut out, mw, ml, s)
            }
            _ => {
                for y in [l / 2., -l / 2.] {
                    out.push(Wire::new(-w / 2., y, w / 2., y, s).into())
                }
                if (w / 2. - x).abs() >= gap + s / 2. {
                    for u in [-w / 2., w / 2.] {
                        out.push(Wire::new(u, -l / 2., u, l / 2., s).into())
                    }
                }
                build_assembly_body_outline(&mut out, mw, ml, s);
            }
        }
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let size = |x: f64| (x * 1000.).round() as i64;
        let pitch = size(self.pitch()?);
        let wire = size(self.wire()?);
        let w = size((u.f("bodyWidthMax")? + u.f("bodyWidthMin")?) / 2.);
        let l = size((u.f("bodyLengthMax")? + u.f("bodyLengthMin")?) / 2.);
        let h = size(u.f("bodyHeightMax")?);
        let level = if u.b("hasCustomFootprint")? {
            ""
        } else {
            producibility_level_for_pth(u.i("densityLevel")?)
        };
        let prefix = if self.polarized() { "CAPP" } else { "CAP" };
        Ok(match self.kind() {
            "crystal_hc49" => format!("XTALRR{pitch}W{wire}L{w}T{l}H{h}{level}"),
            "axial_resistor" => format!("RESAD{pitch}W{wire}L{w}D{l}{level}"),
            "radial_round_led" => format!("LEDRD{pitch}W{wire}D{w}H{h}{level}"),
            "radial_ecap" => format!("{prefix}RD{pitch}W{wire}D{w}H{h}{level}"),
            _ => format!("{prefix}RR{pitch}W{wire}L{w}T{l}H{h}{level}"),
        })
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{} with {} mm lead spacing",
            self.kind().replace('_', " "),
            f2(self.pitch()? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, true)?;
        m.set(
            "ipcFamily",
            match self.kind() {
                "crystal_hc49" => "CRYSTAL",
                "axial_resistor" => "AXIAL",
                _ => "RADIAL",
            },
        );
        if self.kind() == "radial_ecap" {
            m.set("bodyWidth", m.req("bodyLength")?.clone())
        }
        m.set("pins", "2");
        m.set("pitch", r4(Num::Float(self.pitch()? * 10.)));
        Ok(m)
    }
}
