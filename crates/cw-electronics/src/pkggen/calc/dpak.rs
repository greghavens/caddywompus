//! Power packages with a single row of gull-wing leads opposite a wide tab.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Dpak(pub Base);
impl Dpak {
    fn land(&self, tab: bool) -> GenResult<(f64, f64, f64)> {
        let u = &self.0.ui;
        if u.b("hasCustomFootprint")? {
            let w = u.f(if tab {
                "customOddPadWidth"
            } else {
                "customPadWidth"
            })?;
            return Ok((
                w,
                u.f(if tab {
                    "customOddPadLength"
                } else {
                    "customPadLength"
                })?,
                u.f("customPadSpan1")? - w,
            ));
        }
        let g = if u.f("verticalPinPitch")? > ipc::GULLWING_PITCH_TH {
            ipc::GULLWING_GT
        } else {
            ipc::GULLWING_LTE
        };
        let d = u.i("densityLevel")?;
        let toe = pick(&g.toe, d)?;
        let side = pick(&g.side, d)?;
        let a = u.f("horizontalLeadToLeadSpanMin")?;
        let b = u.f("horizontalLeadToLeadSpanMax")?;
        if tab {
            smd_data(
                u,
                a,
                b,
                u.f("oddPadWidthMin")?,
                u.f("oddPadWidthMax")?,
                u.f("oddPadHeightMin")?,
                u.f("oddPadHeightMax")?,
                toe,
                side,
                side,
            )
        } else {
            smd_data1(
                u,
                b,
                a,
                u.f("padWidthMax")?,
                u.f("padWidthMin")?,
                u.f("padHeightMax")?,
                u.f("padHeightMin")?,
                u.f("bodyWidthMax")?,
                toe,
                pick(&g.heel, d)?,
                side,
            )
        }
    }
    fn span(&self) -> GenResult<f64> {
        Ok((self.0.ui.f("horizontalLeadToLeadSpanMin")?
            + self.0.ui.f("horizontalLeadToLeadSpanMax")?)
            / 2.)
    }
    fn pins(&self) -> GenResult<i64> {
        Ok(self.0.ui.i("horizontalPadCount")? - i64::from(self.0.ui.b("hasTruncatedPin")?))
    }
}
impl Calculator for Dpak {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let n = u.i("horizontalPadCount")?;
        if !(3..=256).contains(&n) {
            return Err(GenError::BadValue("horizontalPadCount".into()));
        }
        let pitch = u.f("verticalPinPitch")?;
        let (l, w, p) = self.land(false)?;
        let (a, b, c) = self.land(true)?;
        let mut out = Vec::new();
        let y0 = (n - 2) as f64 * pitch / 2.;
        for i in 0..n - 1 {
            if u.b("hasTruncatedPin")? && i == (n - 1) / 2 {
                continue;
            }
            let mut pad = Smd::new(-p / 2., y0 - i as f64 * pitch, l, w);
            pad.name = (i + 1).to_string();
            pad.roundness = Some(smd_pad_roundness(u)?);
            out.push(pad.into())
        }
        let mut pad = Smd::new(c / 2., 0., a, b);
        pad.name = n.to_string();
        pad.roundness = Some(smd_pad_roundness(u)?);
        out.push(pad.into());
        let map = u.req("silkscreenMappingTypeToBody")?;
        let right = self.span()? / 2. - u.f("extendedEdgeWidth")? + ipc::EXTENDED_EDGE_TOL;
        let left = right - silkscreen_body_width(u, map)?;
        let top = silkscreen_body_length(u, map)? / 2.;
        let stop = b / 2. + ipc::SILK_CLEARANCE;
        let s = ipc::SILK_STROKE_WIDTH;
        out.push(Wire::new(left, top, left, -top, s).into());
        for j in [1., -1.] {
            out.push(Wire::new(left, j * top, right, j * top, s).into());
            if stop < top {
                out.push(Wire::new(right, j * top, right, j * stop, s).into())
            }
        }
        let mut assembly = Vec::new();
        build_assembly_body_outline(
            &mut assembly,
            u.f("bodyWidthMax")?,
            u.f("bodyLengthMax")?,
            s,
        );
        let offset = right - u.f("bodyWidthMax")? / 2.;
        for e in assembly {
            if let Elem::Wire(mut wire) = e {
                wire.x1 += offset;
                wire.x2 += offset;
                out.push(wire.into())
            }
        }
        let r = ipc::SILK_DOT_PIN_MARKER_SIZE / 2.;
        out.push(
            Circle::new(
                -p / 2.,
                y0 + w / 2. + ipc::SILK_PIN_MARKER_DOT_CLEARANCE + r,
                0.,
                r,
            )
            .into(),
        );
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("type", "dpak");
        for (k, v) in [
            ("A", "bodyHeightMax"),
            ("E", "horizontalLeadToLeadSpanMax"),
            ("L", "padWidthMax"),
            ("L1", "extendedEdgeWidth"),
            ("b", "padHeightMax"),
            ("b1", "oddPadHeightMax"),
            ("E1", "bodyWidthMax"),
            ("E2", "oddPadWidthMax"),
            ("D", "bodyLengthMax"),
            ("e", "verticalPinPitch"),
            ("DPins", "horizontalPadCount"),
        ] {
            m.set(k, u.req(v)?.clone())
        }
        m.set("truncatedFlag", i64::from(u.b("hasTruncatedPin")?));
        Ok(m)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let suffix = if u.b("hasCustomFootprint")? {
            ""
        } else {
            density_level_for_smd(u.i("densityLevel")?)
        };
        Ok(format!(
            "TO{}P{}X{}-{}{suffix}",
            (u.f("verticalPinPitch")? * 1000.) as i64,
            (self.span()? * 1000.).round() as i64,
            (u.f("bodyHeightMax")? * 1000.) as i64,
            self.pins()?
        ))
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "DPAK, {} terminals including the tab",
            self.pins()?
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, false)?;
        m.set("ipcFamily", "DPAK");
        m.set("pins", self.pins()?.to_string());
        m.set(
            "pitch",
            r4(Num::Float(self.0.ui.f("verticalPinPitch")? * 10.)),
        );
        m.set("leadSpan", r4(Num::Float(self.span()? * 10.)));
        Ok(m)
    }
}
