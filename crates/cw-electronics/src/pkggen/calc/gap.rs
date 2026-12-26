//! Packages sized from opposing terminal gaps.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Gap(pub Base);
impl Gap {
    fn kind(&self) -> &str {
        &self.0.pkg_type
    }
    fn land(&self) -> GenResult<(f64, f64, f64, f64)> {
        let u = &self.0.ui;
        let corner = self.kind() == "cornerconcave";
        if u.b("hasCustomFootprint")? {
            let w = u.f("customPadLength")?;
            let h = u.f("customPadWidth")?;
            return Ok((
                w,
                h,
                if u.has("customPadPitch") && !u.s("optionalCustomDimension")?.starts_with('g') {
                    u.f("customPadPitch")?
                } else {
                    w + u.f("customPadToPadGap")?
                },
                if corner {
                    h + u.f("customPadToPadGap1")?
                } else {
                    0.
                },
            ));
        }
        let density = u.i("densityLevel")?;
        let tol = 2.
            * u.f("fabricationTolerance")?
                .hypot(u.f("placementTolerance")?);
        let bounds =
            |key| Ok::<_, GenError>((u.f(&format!("{key}Min"))?, u.f(&format!("{key}Max"))?));
        if corner {
            let pair = |span, gap| -> GenResult<(f64, f64)> {
                let (a, _) = bounds(span)?;
                let (c, d) = bounds(gap)?;
                let excess = 2. * pick(&ipc::OSCILLATOR_CORNERCONCAVE.toe, density)?;
                let outer = a + tol + excess;
                let inner = d
                    - (d - c).hypot(tol)
                    - 2. * pick(&ipc::OSCILLATOR_CORNERCONCAVE.heel, density)?;
                Ok(((outer - inner) / 2., (outer + inner) / 2.))
            };
            let (w, p) = pair("bodyWidth", "horizontalTerminalGap")?;
            let (h, q) = pair("bodyLength", "verticalTerminalGap")?;
            return Ok((w, h, p, q));
        }
        let g = if u.f("bodyHeightMax")? >= ipc::ALUMI_ELECTROLYTIC_BODY_HEIGHT_TH {
            ipc::ALUMI_ELECTROLYTIC_GTE
        } else {
            ipc::ALUMI_ELECTROLYTIC_LT
        };
        let (mut a, mut b) = bounds("horizontalLeadToLeadSpan")?;
        let (mut c, mut d) = bounds("terminalGap")?;
        let (e, f) = bounds("padWidth")?;
        let (w, h) = bounds("padHeight")?;
        let dim = u.s("optionalDimension")?;
        if dim.starts_with('D') {
            let delta = ((d - c).powi(2) + 2. * (f - e).powi(2)).sqrt() / 4.;
            let mean = (d + c) / 2. + e + f;
            a = mean - delta;
            b = mean + delta
        } else if dim.starts_with('S') {
            let delta = ((b - a).powi(2) + 2. * (f - e).powi(2)).sqrt() / 2.;
            let mean = (a + b) / 2. - e - f;
            c = mean - delta;
            d = mean + delta
        }
        let outer = a + (b - a).hypot(tol) + 2. * pick(&g.toe, density)?;
        let inner = d - (d - c).hypot(tol) - 2. * pick(&g.heel, density)?;
        let width = w + (h - w).hypot(tol) + 2. * pick(&g.side, density)?;
        Ok(((outer - inner) / 2., width, (outer + inner) / 2., 0.))
    }
}
impl Calculator for Gap {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let mut out = Vec::new();
        let (l, w, p, q) = self.land()?;
        let corner = self.kind() == "cornerconcave";
        for (i, (a, b)) in [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)]
            .into_iter()
            .enumerate()
            .take(if corner { 4 } else { 2 })
        {
            let mut pad = Smd::new(a * p / 2., if corner { b * q / 2. } else { 0. }, l, w);
            pad.name = (i + 1).to_string();
            pad.roundness = Some(smd_pad_roundness(u)?);
            out.push(pad.into())
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let x = silkscreen_body_width(u, map)? / 2.;
        let y = silkscreen_body_length(u, map)? / 2.;
        let stroke = ipc::SILK_STROKE_WIDTH;
        let mut wire = |a, b, c, d| out.push(Wire::new(a, b, c, d, stroke).into());
        let clearance = ipc::SILK_CLEARANCE;
        let stop = w / 2. + clearance;
        if corner {
            let u = (p + l + stroke) / 2.;
            let v = (q + w + stroke) / 2.;
            let a = (p - l) / 2. - clearance;
            let b = (q - w) / 2. - clearance;
            if b > 0. {
                wire(-u, b, -u, -b);
                wire(u, -b, u, b)
            }
            if a > 0. {
                wire(-a, v, a, v);
                wire(a, -v, -a, -v)
            }
            build_silkscreen_pin_one_marker(&mut out, -p / 2., -q / 2., l, w, x * 2., true)
        } else if self.kind() == "ecap" {
            let c = (y + w / 2.) / 2.;
            wire(-x, stop, -x, c);
            wire(-x, c, -c, y);
            wire(-c, y, x, y);
            wire(x, y, x, stop);
            wire(x, -y, x, -stop);
            wire(-c, -y, x, -y);
            wire(-x, -c, -c, -y);
            wire(-x, -stop, -x, -c);
        } else {
            wire(-x, y, x, y);
            wire(x, -y, -x, -y);
            if y > stop {
                wire(-x, stop, -x, y);
                wire(-x, -y, -x, -stop);
                wire(x, y, x, stop);
                wire(x, -stop, x, -y)
            }
        }
        build_assembly_body_outline(
            &mut out,
            u.f("bodyWidthMax")?,
            u.f("bodyLengthMax")?,
            stroke,
        );
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("type", self.kind());
        m.set("A", u.req("bodyHeightMax")?.clone());
        if self.kind() == "cornerconcave" {
            for (k, v) in [
                ("D", "bodyWidthMax"),
                ("E", "bodyLengthMax"),
                ("D1", "horizontalTerminalGapMax"),
                ("E1", "verticalTerminalGapMax"),
            ] {
                m.set(k, u.req(v)?.clone())
            }
        } else {
            m.set("b", u.req("padHeightMax")?.clone());
            m.set("D1", u.req("bodyWidthMax")?.clone());
            if self.kind() == "crystal" {
                m.set("E", u.req("bodyLengthMax")?.clone())
            }
            m.set("L", u.req("padWidthMax")?.clone());
            m.set("D2", u.req("terminalGapMax")?.clone());
        }
        Ok(m)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let size = |k| {
            Ok::<_, GenError>(
                ((u.f(&format!("body{k}Min"))? + u.f(&format!("body{k}Max"))?) * 500.).round()
                    as i64,
            )
        };
        let (w, l, h) = (
            size("Width")?,
            size("Length")?,
            (u.f("bodyHeightMax")? * 1000.).round() as i64,
        );
        let level = if u.b("hasCustomFootprint")? {
            ""
        } else {
            density_level_for_smd(u.i("densityLevel")?)
        };
        Ok(match self.kind() {
            "crystal" => format!("XTAL{w}X{l}X{h}{level}"),
            "ecap" => format!("CAPAE{w}X{h}{level}"),
            _ => format!("OSCCC{w}X{l}X{h}{level}"),
        })
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{} surface mount, {} mm maximum height",
            self.kind(),
            f2(self.0.ui.f("bodyHeightMax")? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, true)?;
        let u = &self.0.ui;
        m.set(
            "ipcFamily",
            if self.kind() == "cornerconcave" {
                "OSCIL".into()
            } else {
                self.kind().to_uppercase()
            },
        );
        m.set("pins", u.i("horizontalPadCount")?.to_string());
        if self.kind() != "cornerconcave" {
            m.set(
                "leadSpan",
                r4(Num::Float(
                    (u.f("horizontalLeadToLeadSpanMin")? + u.f("horizontalLeadToLeadSpanMax")?)
                        * 5.,
                )),
            )
        }
        Ok(m)
    }
}
