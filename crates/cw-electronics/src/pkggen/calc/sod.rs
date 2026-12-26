//! Small outline diode (two gull-wing leads).

use super::super::footprint::{Elem, Smd, Wire};
use super::super::ipc;
use super::super::record::{GenResult, Record, int_of, pick};
use super::{
    Base, Calculator, base_metadata, build_assembly_body_outline, build_footprint_text_default,
    density_level_for_smd, f2, r4, silkscreen_body_length, silkscreen_body_width, smd_data1,
    smd_pad_roundness, two_digits,
};
use crate::pkggen::py::Num;

/// Small outline diode calculator.
#[derive(Debug)]
pub struct Sod(pub Base);

impl Calculator for Sod {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }

    fn model_data(&mut self) -> GenResult<Record> {
        let ui = &self.0.ui;
        let mut m = Record::new();
        m.set("type", self.0.pkg_type.as_str());
        m.set("A", ui.req("bodyHeightMax")?.clone());
        m.set("A1", ui.req("bodyOffsetMin")?.clone());
        m.set("b", ui.req("padHeightMax")?.clone());
        m.set("D", ui.req("horizontalLeadToLeadSpanMax")?.clone());
        m.set("E", ui.req("bodyLengthMax")?.clone());
        m.set("D1", ui.req("bodyWidthMax")?.clone());
        m.set("L", ui.req("padWidthMax")?.clone());
        Ok(m)
    }

    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let ui = &self.0.ui;
        let mut out = Vec::new();
        let d = ui.i("densityLevel")?;
        let toe = pick(&ipc::GULLWING_GT.toe, d)?;
        let heel = pick(&ipc::GULLWING_GT.heel, d)?;
        let side = pick(&ipc::GULLWING_GT.side, d)?;
        let (pad_width, pad_height, pitch) = if ui.b("hasCustomFootprint")? {
            (
                ui.f("customPadLength")?,
                ui.f("customPadWidth")?,
                ui.f("customPadToPadGap")? + ui.f("customPadLength")?,
            )
        } else {
            smd_data1(
                ui,
                ui.f("horizontalLeadToLeadSpanMax")?,
                ui.f("horizontalLeadToLeadSpanMin")?,
                ui.f("padWidthMax")?,
                ui.f("padWidthMin")?,
                ui.f("padHeightMax")?,
                ui.f("padHeightMin")?,
                ui.f("bodyWidthMax")?,
                toe,
                heel,
                side,
            )?
        };
        let mut left = Smd::new(-pitch / 2.0, 0.0, pad_width, pad_height);
        left.name = "C".into();
        left.roundness = Some(smd_pad_roundness(ui)?);
        let mut right = Smd::new(pitch / 2.0, 0.0, pad_width, pad_height);
        right.name = "A".into();
        right.roundness = Some(smd_pad_roundness(ui)?);
        let map = ui.req("silkscreenMappingTypeToBody")?;
        let body_width = silkscreen_body_width(ui, map)?;
        let body_length = silkscreen_body_length(ui, map)?;
        let stroke = ipc::SILK_STROKE_WIDTH;
        let left_edge_x = left.x - left.width / 2.0 - ipc::SILK_CLEARANCE - stroke / 2.0;
        let mut top_edge_y = left.y + left.height / 2.0 + ipc::SILK_CLEARANCE + stroke / 2.0;
        out.push(left.into());
        out.push(right.into());
        if top_edge_y < body_length / 2.0 {
            top_edge_y = body_length / 2.0;
        }
        out.push(Wire::new(left_edge_x, top_edge_y, left_edge_x, -top_edge_y, stroke).into());
        out.push(
            Wire::new(
                left_edge_x,
                top_edge_y,
                body_width / 2.0,
                top_edge_y,
                stroke,
            )
            .into(),
        );
        out.push(
            Wire::new(
                left_edge_x,
                -top_edge_y,
                body_width / 2.0,
                -top_edge_y,
                stroke,
            )
            .into(),
        );
        build_assembly_body_outline(
            &mut out,
            ui.f("bodyWidthMax")?,
            ui.f("bodyLengthMax")?,
            stroke,
        );
        build_footprint_text_default(&mut out, Some(0.0))?;
        Ok(out)
    }

    fn package_name(&mut self) -> GenResult<String> {
        let ui = &self.0.ui;
        let span = int_of(
            (ui.f("horizontalLeadToLeadSpanMax")? * 1000.0
                + ui.f("horizontalLeadToLeadSpanMin")? * 1000.0)
                / 20.0,
        )?;
        let length =
            int_of((ui.f("bodyLengthMax")? * 1000.0 + ui.f("bodyLengthMin")? * 1000.0) / 20.0)?;
        let mut name = format!("SOD{}{}X", two_digits(span), two_digits(length));
        name += &int_of(ui.f("bodyHeightMax")? * 1000.0)?.to_string();
        if !ui.b("hasCustomFootprint")? {
            name += density_level_for_smd(ui.i("densityLevel")?);
        }
        Ok(name)
    }

    fn package_description(&mut self) -> GenResult<String> {
        let ui = &self.0.ui;
        let unit = "mm";
        let span = self.0.units.convert(
            (ui.f("horizontalLeadToLeadSpanMax")? + ui.f("horizontalLeadToLeadSpanMin")?) / 2.0,
            "cm",
            unit,
        )?;
        Ok(format!(
            "SOD, {}{unit} body, {} {unit} lead span",
            super::body_description(ui, true, false)?,
            f2(span)
        ))
    }

    fn metadata(&mut self) -> GenResult<Record> {
        base_metadata(self, true)?;
        let ui = self.0.ui.clone();
        let span = self.0.units.mm((ui.f("horizontalLeadToLeadSpanMax")?
            + ui.f("horizontalLeadToLeadSpanMin")?)
            / 2.0)?;
        let md = &mut self.0.metadata;
        md.set("ipcFamily", "SOD");
        md.set("leadSpan", r4(Num::Float(span)));
        md.set("pins", ui.req("horizontalPadCount")?.to_text());
        Ok(md.clone())
    }
}
