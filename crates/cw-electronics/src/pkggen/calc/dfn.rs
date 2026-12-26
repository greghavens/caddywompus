//! Two-, three- and four-terminal dual flat no-lead components.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Dfn(pub Base);
impl Dfn {
    fn pins(&self) -> usize {
        match self.0.pkg_type.as_str() {
            "dfn2" => 2,
            "dfn3" => 3,
            _ => 4,
        }
    }
    fn size(&self, odd: bool) -> GenResult<(f64, f64, f64)> {
        let u = &self.0.ui;
        if u.b("hasCustomFootprint")? {
            let length = u.f(if odd {
                "customOddPadLength"
            } else {
                "customPadLength"
            })?;
            return Ok((
                length,
                u.f(if odd {
                    "customOddPadWidth"
                } else {
                    "customPadWidth"
                })?,
                length + u.f("customPadToPadGap")?,
            ));
        }
        let goal = pick(&ipc::DFN_PERIPHERY, u.i("densityLevel")?)?;
        let p = u.f("horizontalPinPitch")?;
        let pad = |k| u.f(&format!("{}{k}", if odd { "oddPad" } else { "pad" }));
        let (a, b) = (pad("WidthMin")?, pad("WidthMax")?);
        smd_data(
            u,
            p + a,
            p + b,
            a,
            b,
            pad("HeightMin")?,
            pad("HeightMax")?,
            goal,
            goal,
            goal,
        )
    }
}
impl Calculator for Dfn {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("type", self.0.pkg_type.as_str());
        m.set("A", u.req("bodyHeightMax")?.clone());
        if self.pins() == 4 {
            m.set("E", u.req("bodyLengthMax")?.clone());
            m.set("D", u.req("bodyWidthMax")?.clone())
        }
        if self.pins() == 2 {
            m.set("e", u.req("horizontalPinPitch")?.clone())
        } else {
            m.set("e", u.req("verticalPinPitch")?.clone());
            m.set("d", u.req("horizontalPinPitch")?.clone())
        }
        m.set("b", u.req("padHeightMax")?.clone());
        if self.pins() == 3 {
            m.set("b1", u.req("oddPadWidthMax")?.clone())
        }
        m.set("L", u.req("padWidthMax")?.clone());
        if self.pins() == 3 {
            m.set("L1", u.req("oddPadHeightMax")?.clone())
        }
        if self.pins() != 4 {
            m.set("D", u.req("bodyWidthMax")?.clone());
            m.set("E", u.req("bodyLengthMax")?.clone())
        }
        Ok(m)
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let count = self.pins();
        let mut out = Vec::new();
        let main = self.size(false)?;
        let y = if count == 2 {
            0.
        } else {
            u.f("verticalPinPitch")? / 2.
        };
        let map = u.req("silkscreenMappingTypeToBody")?;
        let x = silkscreen_body_width(u, map)? / 2.;
        let mut top = silkscreen_body_length(u, map)? / 2.;
        let s = ipc::SILK_STROKE_WIDTH;
        let diode = count == 2 && u.s("componentFamily")? == "Diode";
        for i in 0..count {
            let (l, w, p) = if i == 2 && count == 3 {
                self.size(true)?
            } else {
                main
            };
            let py = if count == 2 || (count == 3 && i == 2) {
                0.
            } else if matches!(i, 0 | 3) {
                y
            } else {
                -y
            };
            let mut pad = Smd::new(
                if i < count.div_ceil(2) {
                    -p / 2.
                } else {
                    p / 2.
                },
                py,
                l,
                w,
            );
            pad.name = if diode {
                ["C", "A"][i].into()
            } else {
                (i + 1).to_string()
            };
            pad.roundness = Some(smd_pad_roundness(u)?);
            top = top.max(py.abs() + w / 2. + ipc::SILK_CLEARANCE + s / 2.);
            out.push(pad.into())
        }
        let left = if diode {
            -x.max((main.2 + main.0) / 2.) - ipc::SILK_CLEARANCE
        } else {
            -x
        };
        out.push(Wire::new(left, top, x, top, s).into());
        if diode {
            out.push(Wire::new(left, top, left, -top, s).into())
        }
        if count == 4 {
            out.push(Wire::new(x, -top, left, -top, s).into())
        } else {
            out.push(Wire::new(left, -top, x, -top, s).into())
        }
        let marker = |out: &mut Vec<Elem>| {
            build_silkscreen_pin_one_marker(out, -main.2 / 2., y, main.0, main.1, 2. * x, true)
        };
        if count == 3 {
            marker(&mut out)
        }
        build_assembly_body_outline(&mut out, u.f("bodyWidthMax")?, u.f("bodyLengthMax")?, s);
        if count == 4 {
            marker(&mut out)
        }
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let size = |k| {
            Ok::<_, GenError>(
                ((u.f(&format!("body{k}Min"))? + u.f(&format!("body{k}Max"))?) * 500.) as i64,
            )
        };
        let prefix = match u.s("componentFamily")? {
            "Diode" => "DIO",
            "Resistor" => "RES",
            "Inductor" => "IND",
            "Transistor" => "TR",
            _ => "",
        };
        let suffix = if u.b("hasCustomFootprint")? {
            ""
        } else {
            density_level_for_smd(u.i("densityLevel")?)
        };
        Ok(format!(
            "{prefix}DFN{}X{}X{}-{}{suffix}",
            size("Width")?,
            size("Length")?,
            (u.f("bodyHeightMax")? * 1000.) as i64,
            u.i("horizontalPadCount")?
        ))
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{}-terminal DFN, {} mm across contacts",
            self.pins(),
            f2(self.0.ui.f("horizontalPinPitch")? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let rotated = self.pins() != 4;
        let mut m = base_metadata(self, rotated)?;
        let u = &self.0.ui;
        m.set("ipcFamily", "DFN");
        m.set("pins", u.i("horizontalPadCount")?.to_string());
        if self.pins() > 2 {
            m.set("pitch", r4(Num::Float(u.f("verticalPinPitch")? * 10.)))
        }
        m.set("pitch2", r4(Num::Float(u.f("horizontalPinPitch")? * 10.)));
        Ok(m)
    }
}
