//! Transistor packages with unequal pin counts and terminal sizes.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Sot(pub Base);
impl Sot {
    fn kind(&self) -> &str {
        &self.0.pkg_type
    }
    fn size(&self, odd: bool) -> GenResult<(f64, f64, f64)> {
        let u = &self.0.ui;
        if u.b("hasCustomFootprint")? {
            return Ok((
                u.f(if odd {
                    "customOddPadWidth"
                } else {
                    "customPadWidth"
                })?,
                u.f(if odd {
                    "customOddPadLength"
                } else {
                    "customPadLength"
                })?,
                u.f("customPadPitch")?,
            ));
        }
        let goals = if self.kind() == "sotfl" {
            ipc::SMALLOUTLINEFLATLEAD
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
        let (a, b) = (
            u.f("horizontalLeadToLeadSpanMin")?,
            u.f("horizontalLeadToLeadSpanMax")?,
        );
        let (c, d) = (u.f("padWidthMin")?, u.f("padWidthMax")?);
        let (e, f) = if odd {
            (u.f("oddPadHeightMin")?, u.f("oddPadHeightMax")?)
        } else {
            (u.f("padHeightMin")?, u.f("padHeightMax")?)
        };
        if self.kind() == "sotfl" {
            smd_data(u, a, b, c, d, e, f, toe, heel, side)
        } else {
            smd_data1(u, b, a, d, c, f, e, u.f("bodyWidthMax")?, toe, heel, side)
        }
    }
}
impl Calculator for Sot {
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
        let l = (u.f("padWidthMax")? + u.f("padWidthMin")?) / 2.;
        if matches!(self.kind(), "sot143" | "sot223") {
            m.set("E", u.req("horizontalLeadToLeadSpanMax")?.clone());
            m.set("L", l);
            for (k, v) in [
                ("b", "padHeightMax"),
                ("b1", "oddPadHeightMax"),
                ("E1", "bodyWidthMax"),
                ("D", "bodyLengthMax"),
                ("e", "verticalPinPitch"),
                ("DPins", "horizontalPadCount"),
                ("A1", "bodyOffsetMin"),
            ] {
                m.set(k, u.req(v)?.clone())
            }
            if self.kind() == "sot143" {
                m.set("e1", u.req("pinPitch1")?.clone())
            }
        } else {
            for (k, v) in [
                ("E1", "bodyWidthMax"),
                ("D", "bodyLengthMax"),
                ("A1", "bodyOffsetMin"),
                ("b", "padHeightMax"),
                ("E", "horizontalLeadToLeadSpanMax"),
                ("e", "verticalPinPitch"),
            ] {
                if u.has(v) {
                    m.set(k, u.req(v)?.clone())
                }
            }
            m.set("L", l);
            m.set("DPins", u.req("horizontalPadCount")?.clone())
        }
        Ok(m)
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let mut out = Vec::new();
        let n = u.i("horizontalPadCount")?;
        if !(3..=64).contains(&n) {
            return Err(GenError::BadValue("horizontalPadCount".into()));
        }
        let left = if self.kind() == "sot223" {
            n - 1
        } else {
            (n + 1) / 2
        };
        let right = n - left;
        let pitch = u.f("verticalPinPitch")?;
        let xstep = if self.kind() == "sot143" {
            u.f("pinPitch1")?
        } else if n == 3 {
            2. * pitch
        } else {
            pitch
        };
        let ystep = if right == 2 && n == 5 {
            2. * pitch
        } else {
            pitch
        };
        let mut bounds = [0_f64; 2];
        let map = u.req("silkscreenMappingTypeToBody")?;
        let x = silkscreen_body_width(u, map)? / 2.;
        let mut top = silkscreen_body_length(u, map)? / 2.;
        let s = ipc::SILK_STROKE_WIDTH;
        let mut first = None;
        for i in 0..n {
            let (a, b, p) = self.size(
                (self.kind() == "sot143" && i == 0) || (self.kind() == "sot223" && i >= left),
            )?;
            let y = if i < left {
                ((left - 1) as f64 / 2. - i as f64) * xstep
            } else {
                ((i - left) as f64 - (right - 1) as f64 / 2.) * ystep
            };
            let mut pad = Smd::new(if i < left { -p / 2. } else { p / 2. }, y, a, b);
            pad.roundness = Some(smd_pad_roundness(u)?);
            pad.name = (i + 1).to_string();
            if i == 0 {
                first = Some((pad.x, y, a, b))
            }
            out.push(pad.into());
            let edge = &mut bounds[usize::from(i >= left)];
            *edge = edge.max(y.abs() + b / 2. + ipc::SILK_CLEARANCE);
        }
        let (px, py, a, b) = first.unwrap();
        build_silkscreen_pin_one_marker(&mut out, px, py, a, b, 2. * x, false);
        let limit = bounds[0].max(bounds[1]);
        if limit + s / 2. >= top {
            top = limit + s / 2.
        }
        for sign in [1., -1.] {
            if top > bounds[0] + s / 2. {
                out.push(Wire::new(-x, sign * bounds[0], -x, sign * top, s).into())
            }
            out.push(Wire::new(-x, sign * top, x, sign * top, s).into());
            if top > bounds[1] + s / 2. && self.kind() != "sot143" {
                out.push(Wire::new(x, sign * top, x, sign * bounds[1], s).into())
            }
        }
        build_assembly_body_outline(&mut out, u.f("bodyWidthMax")?, u.f("bodyLengthMax")?, s);
        build_footprint_text_default(&mut out, (self.kind() != "sotfl").then_some(0.))?;
        Ok(out)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let prefix = if self.kind() == "sotfl" {
            "SOTFL"
        } else {
            "SOT"
        };
        let level = if u.b("hasCustomFootprint")? {
            ""
        } else {
            density_level_for_smd(u.i("densityLevel")?)
        };
        Ok(format!(
            "{prefix}{}P{}X{}-{}{level}",
            (u.f("verticalPinPitch")? * 1000.) as i64,
            ((u.f("horizontalLeadToLeadSpanMax")? + u.f("horizontalLeadToLeadSpanMin")?) * 500.)
                as i64,
            (u.f("bodyHeightMax")? * 1000.) as i64,
            u.i("horizontalPadCount")?
        ))
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{} with {} contacts",
            self.kind().to_uppercase(),
            self.0.ui.i("horizontalPadCount")?
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, false)?;
        let u = &self.0.ui;
        m.set("ipcFamily", self.kind().to_uppercase());
        m.set("pins", u.i("horizontalPadCount")?.to_string());
        m.set("pitch", r4(Num::Float(u.f("verticalPinPitch")? * 10.)));
        Ok(m)
    }
}
