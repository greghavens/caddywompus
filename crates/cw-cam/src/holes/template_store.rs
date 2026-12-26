//! The templates a document keeps copies of (`DocumentTemplateStore`), by document template id.

use std::collections::BTreeMap;
use std::sync::Arc;

use super::hole_group::HoleTemplate;

/// The document's template copies.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DocumentTemplateStore {
    /// Templates by id (ids start at 1; 0 means none).
    pub templates: BTreeMap<u64, Arc<HoleTemplate>>,
    /// The next id to hand out.
    pub next_id: u64,
    /// When each copy was last saved.
    pub last_saved: BTreeMap<u64, String>,
}

impl DocumentTemplateStore {
    /// `get`: the template with an id.
    #[must_use]
    pub fn get(&self, id: u64) -> Option<&Arc<HoleTemplate>> {
        self.templates.get(&id)
    }

    /// `find`: the id of a stored copy of the same template document, if any.
    #[must_use]
    pub fn find(&self, template: &Arc<HoleTemplate>) -> Option<u64> {
        self.templates
            .iter()
            .find(|(_, t)| HoleTemplate::same_document(t, template))
            .map(|(id, _)| *id)
    }

    /// `add`: a copy of the same template document (same object or same original URL) is
    /// replaced under its id; otherwise the template gets the next id. The copy's last-saved
    /// time is set to `now`.
    pub fn add(&mut self, template: Arc<HoleTemplate>, now: &str) -> u64 {
        let id = match self.find(&template) {
            Some(id) => id,
            None => {
                let id = self.next_id.max(1);
                self.next_id = id + 1;
                id
            }
        };
        self.templates.insert(id, template);
        self.last_saved.insert(id, now.to_string());
        id
    }

    /// `remove`.
    pub fn remove(&mut self, id: u64) -> bool {
        self.templates.remove(&id).is_some()
    }
}
