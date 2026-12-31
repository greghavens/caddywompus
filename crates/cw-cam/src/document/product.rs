//! One lazily resolved manufacturing product per open document.
use crate::{
    CamResult,
    document::CamDocument,
    model::{DesignModel, InMemoryModel},
    nesting::sheet_model::SheetModel,
};
use cw_design::{DesignError, DesignResult, Document};
use std::borrow::Cow;

/// The editable CAM product and the last resolved design geometry.
#[derive(Debug, Default)]
pub struct Manufacturing {
    current: Option<Box<(CamDocument, InMemoryModel)>>,
    /// The nest sheets' models the resolved geometry holds.
    sheets: Vec<SheetModel>,
}

impl Manufacturing {
    /// Resolve once per design transaction. Packet data is optional so that
    /// documents containing just design geometry need no machining resources.
    ///
    /// # Errors
    /// Stored data cannot be decoded or a design placement cannot be resolved.
    pub fn resolve(&mut self, doc: &Document) -> DesignResult<(&mut CamDocument, &InMemoryModel)> {
        let design = doc.design();
        if let Some(product) = &mut self.current {
            if product.1.revision() != design.state_revision()
                || self.sheets != product.0.nesting.sheet_models
            {
                product.1 = InMemoryModel::from_design(design)?;
                self.sheets.clone_from(&product.0.nesting.sheet_models);
                product.1.add_sheet_models(design, &self.sheets);
                product.0.check_validity(&product.1);
            }
        } else {
            let cam = match doc.manufacturing_data() {
                Some(data) => {
                    CamDocument::from_native(data).map_err(|e| DesignError::bad_call(e.message))?
                }
                None => CamDocument::new(),
            };
            let mut model = InMemoryModel::from_design(design)?;
            self.sheets.clone_from(&cam.nesting.sheet_models);
            model.add_sheet_models(design, &self.sheets);
            self.current = Some(Box::new((cam, model)));
        }
        let (cam, model) = self.current.as_deref_mut().expect("initialised");
        Ok((cam, model))
    }

    /// Current native data. Pass through an unopened product verbatim.
    ///
    /// # Errors
    /// An input cannot be encoded.
    pub fn data<'a>(&self, doc: &'a Document) -> CamResult<Option<Cow<'a, [u8]>>> {
        let saved = doc.manufacturing_data();
        let Some(product) = &self.current else {
            return Ok(saved.map(Cow::Borrowed));
        };
        let bytes = product.0.to_native()?;
        if saved.is_none() && bytes == CamDocument::new().to_native()? {
            return Ok(None);
        }
        Ok(Some(Cow::Owned(bytes)))
    }

    /// The manufacturing save state, independent of generated paths and events.
    #[must_use]
    pub fn modified(&self, doc: &Document) -> bool {
        self.current.is_some()
            && !self
                .data(doc)
                .is_ok_and(|data| data.as_deref() == doc.manufacturing_data())
    }
}
