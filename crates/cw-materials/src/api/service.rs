//! The local content service: registered appearance libraries and their cache records,
//! unique asset names, keyword search, favourites bookkeeping and the current locale.
//!
//! Libraries are registered by file path through [`ContentService::load_asset_library`];
//! each holds a list of cache records, one per non-hidden appearance definition with a
//! non-empty id. A record's name, categories and the rest are taken in the localisation in
//! effect when the record is built and are never re-localised.
//!
//! Search runs without threads: [`ContentService::start_search`] prepares it and each
//! [`ContentService::continue_search`] call indexes up to [`INDEX_BATCH`] records; once every
//! library is indexed the query is matched and a "search finished" message is posted.

use std::collections::{BTreeMap, BTreeSet};

use super::asset::{ApiAsset, AssetKind};
use super::wide::Wide;

/// Records indexed per `continue_search` call.
pub const INDEX_BATCH: usize = 100;

/// The aspect type of appearance records.
pub const APPEARANCE_ASPECT: &str = "materialappearance";

/// The localisation code used before any locale change.
pub const DEFAULT_LOCALISATION: &str = "eng";

/// The locale used before any locale change.
pub const DEFAULT_LOCALE: &str = "en-US";

/// Locale to localisation-code map (data identifiers, including the `zn-TW` spelling).
pub const LOCALES: &[(&str, &str)] = &[
    ("de-DE", "deu"),
    ("en-US", "eng"),
    ("cs-CZ", "csy"),
    ("es-ES", "esp"),
    ("fr-FR", "fra"),
    ("hu-HU", "hun"),
    ("it-IT", "ita"),
    ("ja-JP", "jpn"),
    ("ko-KR", "kor"),
    ("pl-PL", "plk"),
    ("pt-BR", "ptb"),
    ("ru-RU", "rus"),
    ("zh-CN", "chs"),
    ("zn-TW", "cht"),
    ("tr-TR", "trk"),
];

/// A library's asset definition with the metadata records are built from.
#[derive(Debug, Clone, PartialEq)]
pub struct Definition {
    /// The asset (id, kind, schema, properties, version and revision).
    pub asset: ApiAsset,
    /// Hidden definitions get no record.
    pub hidden: bool,
    /// The aspect type; [`APPEARANCE_ASPECT`] for appearances.
    pub aspect: String,
    /// Display names by localisation code.
    pub ui_names: BTreeMap<String, Wide>,
    /// Description.
    pub description: String,
    /// Keywords.
    pub keywords: Vec<String>,
    /// Categories by localisation code; the empty code holds the global categories.
    pub categories: BTreeMap<String, Vec<String>>,
    /// Attachments as (name, path).
    pub attachments: Vec<(String, String)>,
}

/// The library engine behind the content service.
pub trait AssetLibraryManager {
    /// Open the library file; its library id, or `None` when it cannot be opened.
    fn open(&mut self, path: &str) -> Option<String>;
    /// The definitions of an open library, in enumeration order.
    fn definitions(&self, library_id: &str) -> Vec<Definition>;
    /// Add (or replace by id) a definition in a library.
    fn put_definition(&mut self, library_id: &str, definition: Definition) -> bool;
    /// Remove a definition by id; false when there is none.
    fn remove_definition(&mut self, library_id: &str, id: &str) -> bool;
    /// Save a library to its file.
    fn save(&mut self, library_id: &str) -> bool;
    /// A fresh UUID for a cloned definition.
    fn new_uuid(&mut self) -> String;
    /// Resolve a record image path to a URL through the library.
    fn resolve_image(&self, library_id: &str, image: &str) -> String;
}

/// One cache record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CacheRecord {
    /// The library's file path.
    pub library: String,
    /// Library id.
    pub library_id: String,
    /// Asset id.
    pub id: String,
    /// Display name in the localisation in effect when the record was built (UTF-16).
    pub name: Wide,
    /// Description.
    pub description: String,
    /// Keywords.
    pub keywords: Vec<String>,
    /// Localised categories.
    pub categories: Vec<String>,
    /// Global categories (the category read with an empty locale).
    pub global_categories: Vec<String>,
    /// Aspect type.
    pub aspect_type: String,
    /// The path of the first attachment named `thumbnail`, with `/` separators; empty when
    /// it is a web address.
    pub image: String,
    /// The image path resolved through the library.
    pub image_url: String,
    /// Data state (1).
    pub data_state: i32,
    /// Publish state (100).
    pub publish_state: i32,
}

/// A message posted by the content service.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Message {
    /// A search ended; `zero_results` when every library counted no hit.
    SearchFinished {
        /// Whether all per-library counts are zero.
        zero_results: bool,
    },
    /// The current library changed.
    LibrarySettingChanged,
    /// An asset was added to a library's records.
    AssetAdded {
        /// Library id.
        library_id: String,
        /// Asset id.
        id: String,
    },
    /// An asset's record was refreshed.
    AssetUpdated {
        /// Library id.
        library_id: String,
        /// Asset id.
        id: String,
    },
    /// An asset's record was removed.
    AssetRemoved {
        /// Library id.
        library_id: String,
        /// Asset id.
        id: String,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct RegisteredLibrary {
    id: String,
    path: String,
    records: Vec<CacheRecord>,
    loaded: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct SearchNode {
    library_id: String,
    records: Vec<CacheRecord>,
    /// Records indexed so far.
    indexed: usize,
    /// Token → record ids.
    index: BTreeMap<Wide, Vec<String>>,
    hits: usize,
}

/// The content service state.
pub struct ContentService {
    manager: Box<dyn AssetLibraryManager>,
    libraries: Vec<RegisteredLibrary>,
    locale: String,
    localisation: String,
    locale_latched: bool,
    current_library: String,
    favorite_library: String,
    /// Posted messages, oldest first.
    pub messages: Vec<Message>,
    tree: Option<Vec<SearchNode>>,
    vocabulary: BTreeSet<Wide>,
    query: String,
    terms: Vec<Wide>,
    hits: BTreeSet<(String, String)>,
    searching: bool,
    requested: bool,
    cursor: usize,
}

impl std::fmt::Debug for ContentService {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ContentService")
            .field("locale", &self.locale)
            .field("searching", &self.searching)
            .finish_non_exhaustive()
    }
}

/// Split text into lower-cased tokens on whitespace runs, dropping empty parts.
#[must_use]
pub fn tokens(text: &Wide) -> Vec<Wide> {
    text.split_whitespace()
        .iter()
        .map(Wide::to_lowercase)
        .collect()
}

fn build_record(
    lib: &RegisteredLibrary,
    def: &Definition,
    localisation: &str,
    manager: &dyn AssetLibraryManager,
) -> Option<CacheRecord> {
    if def.hidden || def.asset.id.is_empty() || def.aspect != APPEARANCE_ASPECT {
        return None;
    }
    let image = def
        .attachments
        .iter()
        .find(|(name, _)| name == "thumbnail")
        .map(|(_, path)| path.replace('\\', "/"))
        .filter(|p| !p.contains("http://"))
        .unwrap_or_default();
    Some(CacheRecord {
        library: lib.path.clone(),
        library_id: lib.id.clone(),
        id: def.asset.id.clone(),
        name: def.ui_names.get(localisation).cloned().unwrap_or_default(),
        description: def.description.clone(),
        keywords: def.keywords.clone(),
        categories: def
            .categories
            .get(localisation)
            .cloned()
            .unwrap_or_default(),
        global_categories: def.categories.get("").cloned().unwrap_or_default(),
        aspect_type: def.aspect.clone(),
        image_url: manager.resolve_image(&lib.id, &image),
        image,
        data_state: 1,
        publish_state: 100,
    })
}

/// The tokens of a record: name, description, each keyword, each localised category; split
/// on whitespace, lower-cased, de-duplicated in first-seen order.
#[must_use]
pub fn record_tokens(r: &CacheRecord) -> Vec<Wide> {
    let mut out: Vec<Wide> = Vec::new();
    let fields = std::iter::once(r.name.clone())
        .chain(std::iter::once(Wide::from(&r.description)))
        .chain(r.keywords.iter().map(Wide::from))
        .chain(r.categories.iter().map(Wide::from));
    for field in fields {
        for t in tokens(&field) {
            if !out.contains(&t) {
                out.push(t);
            }
        }
    }
    out
}

impl ContentService {
    /// A content service over a library engine. Library data is not loaded here.
    #[must_use]
    pub fn new(manager: Box<dyn AssetLibraryManager>) -> Self {
        Self {
            manager,
            libraries: Vec::new(),
            locale: DEFAULT_LOCALE.to_string(),
            localisation: DEFAULT_LOCALISATION.to_string(),
            locale_latched: false,
            current_library: String::new(),
            favorite_library: String::new(),
            messages: Vec::new(),
            tree: None,
            vocabulary: BTreeSet::new(),
            query: String::new(),
            terms: Vec::new(),
            hits: BTreeSet::new(),
            searching: false,
            requested: false,
            cursor: 0,
        }
    }

    fn library(&self, id: &str) -> Option<&RegisteredLibrary> {
        self.libraries.iter().find(|l| l.id == id)
    }

    /// Open and register a library file, then load its records once. The first open
    /// registers the path with an empty record list. Returns whether it opened.
    pub fn load_asset_library(&mut self, path: &str) -> bool {
        let Some(id) = self.manager.open(path) else {
            return false;
        };
        if !self.libraries.iter().any(|l| l.id == id) {
            self.libraries.push(RegisteredLibrary {
                id: id.clone(),
                path: path.to_string(),
                records: Vec::new(),
                loaded: false,
            });
        }
        self.load_library_data(&id, false);
        true
    }

    /// Build (or, with `reload`, rescan) the records of a registered library. A rescan drops
    /// records of missing assets, refreshes existing ones and adds new ones, posting the
    /// matching messages. Unknown ids do nothing.
    pub fn load_library_data(&mut self, library_id: &str, reload: bool) {
        let Some(pos) = self.libraries.iter().position(|l| l.id == library_id) else {
            return;
        };
        if self.libraries[pos].loaded && !reload {
            return;
        }
        let defs = self.manager.definitions(library_id);
        let lib = self.libraries[pos].clone();
        let fresh: Vec<CacheRecord> = defs
            .iter()
            .filter_map(|d| build_record(&lib, d, &self.localisation, self.manager.as_ref()))
            .collect();
        if !lib.loaded {
            let l = &mut self.libraries[pos];
            l.records = fresh;
            l.loaded = true;
            return;
        }
        let mut messages = Vec::new();
        let mut records = Vec::new();
        for old in &lib.records {
            match fresh.iter().find(|r| r.id == old.id) {
                Some(new) => {
                    if new != old {
                        messages.push(Message::AssetUpdated {
                            library_id: library_id.to_string(),
                            id: old.id.clone(),
                        });
                    }
                    records.push(new.clone());
                }
                None => messages.push(Message::AssetRemoved {
                    library_id: library_id.to_string(),
                    id: old.id.clone(),
                }),
            }
        }
        for new in &fresh {
            if !lib.records.iter().any(|r| r.id == new.id) {
                messages.push(Message::AssetAdded {
                    library_id: library_id.to_string(),
                    id: new.id.clone(),
                });
                records.push(new.clone());
            }
        }
        self.libraries[pos].records = records;
        self.messages.extend(messages);
        self.refresh_search_after_change();
    }

    /// Append a library's records to `out` (which is not cleared), in enumeration order then
    /// addition order; an unknown library appends nothing.
    pub fn asset_list_by_id(&self, library_id: &str, out: &mut Vec<CacheRecord>) {
        if let Some(l) = self.library(library_id) {
            out.extend(l.records.iter().cloned());
        }
    }

    /// As [`Self::asset_list_by_id`], by the library file path exactly as registered.
    pub fn asset_list_by_path(&self, path: &str, out: &mut Vec<CacheRecord>) {
        if let Some(l) = self.libraries.iter().find(|l| l.path == path) {
            out.extend(l.records.iter().cloned());
        }
    }

    /// The registered file path of a library, or "".
    #[must_use]
    pub fn library_file_by_identifier(&self, library_id: &str) -> String {
        self.library(library_id)
            .map(|l| l.path.clone())
            .unwrap_or_default()
    }

    /// Find a record by library file path and asset id (exact). The definition, when found,
    /// is returned; the result is true whenever the record exists.
    #[must_use]
    pub fn find_material(&self, library_path: &str, asset_id: &str) -> (bool, Option<Definition>) {
        let Some(l) = self.libraries.iter().find(|l| l.path == library_path) else {
            return (false, None);
        };
        if !l.records.iter().any(|r| r.id == asset_id) {
            return (false, None);
        }
        let def = self
            .manager
            .definitions(&l.id)
            .into_iter()
            .find(|d| d.asset.id == asset_id);
        (true, def)
    }

    /// The asset id of the first record with this name.
    #[must_use]
    pub fn find_asset_name_by_library_id(&self, library_id: &str, name: &Wide) -> Option<String> {
        self.library(library_id)?
            .records
            .iter()
            .find(|r| r.name == *name)
            .map(|r| r.id.clone())
    }

    /// A name not used by any record of the library: the base itself, or `base(n)` for the
    /// first free n from 1 (no space). Without the library or its records the base is
    /// returned.
    #[must_use]
    pub fn unique_asset_name(&self, library_id: &str, base: &Wide) -> Wide {
        let Some(l) = self.library(library_id) else {
            return base.clone();
        };
        let taken = |n: &Wide| l.records.iter().any(|r| r.name == *n);
        if !taken(base) {
            return base.clone();
        }
        let mut n: i64 = 1;
        loop {
            let mut candidate = base.clone();
            candidate.push_str(&format!("({n})"));
            if !taken(&candidate) {
                return candidate;
            }
            n += 1;
        }
    }

    /// Add one asset's record to a registered library: built from the library's current
    /// definition, appended when the id is new (an existing record is kept as is), added to
    /// the search index, and announced.
    pub fn add_asset_to_library(&mut self, library_id: &str, asset_id: &str) -> bool {
        let Some(pos) = self.libraries.iter().position(|l| l.id == library_id) else {
            return false;
        };
        let lib = self.libraries[pos].clone();
        let Some(def) = self
            .manager
            .definitions(library_id)
            .into_iter()
            .find(|d| d.asset.id == asset_id)
        else {
            return false;
        };
        let Some(record) = build_record(&lib, &def, &self.localisation, self.manager.as_ref())
        else {
            return false;
        };
        if !lib.records.iter().any(|r| r.id == asset_id) {
            self.libraries[pos].records.push(record.clone());
            if let Some(node) = self
                .tree
                .as_mut()
                .and_then(|t| t.iter_mut().find(|n| n.library_id == library_id))
            {
                let fully_indexed = node.indexed == node.records.len();
                node.records.push(record.clone());
                if fully_indexed {
                    for t in record_tokens(&record) {
                        self.vocabulary.insert(t.clone());
                        node.index.entry(t).or_default().push(record.id.clone());
                    }
                    node.indexed += 1;
                }
            }
        }
        self.messages.push(Message::AssetAdded {
            library_id: library_id.to_string(),
            id: asset_id.to_string(),
        });
        self.refresh_search_after_change();
        true
    }

    /// The favourites library id ("" when none).
    #[must_use]
    pub fn favorite_library(&self) -> &str {
        &self.favorite_library
    }

    /// Set the favourites library id (no message).
    pub fn set_favorite_library(&mut self, id: &str) {
        self.favorite_library = id.to_string();
    }

    /// The current library id.
    #[must_use]
    pub fn current_library(&self) -> &str {
        &self.current_library
    }

    /// Set the current library id; a change posts a library-setting message.
    pub fn set_current_library(&mut self, id: &str) {
        if self.current_library != id {
            self.current_library = id.to_string();
            self.messages.push(Message::LibrarySettingChanged);
        }
    }

    /// Copy a definition into favourites under its id, save, and add its record.
    pub fn add_asset_to_favorite(&mut self, definition: &Definition) -> bool {
        let fav = self.favorite_library.clone();
        if fav.is_empty() {
            return false;
        }
        let mut copy = definition.clone();
        copy.asset.library_id.clone_from(&fav);
        if !self.manager.put_definition(&fav, copy) || !self.manager.save(&fav) {
            return false;
        }
        self.add_asset_to_library(&fav, &definition.asset.id)
    }

    /// Remove a definition from favourites; on success the save result is returned and the
    /// record and its index entries are dropped.
    pub fn remove_asset_from_favorite(&mut self, asset_id: &str) -> bool {
        let fav = self.favorite_library.clone();
        if fav.is_empty() || !self.manager.remove_definition(&fav, asset_id) {
            return false;
        }
        let saved = self.manager.save(&fav);
        if let Some(l) = self.libraries.iter_mut().find(|l| l.id == fav) {
            l.records.retain(|r| r.id != asset_id);
        }
        if let Some(node) = self
            .tree
            .as_mut()
            .and_then(|t| t.iter_mut().find(|n| n.library_id == fav))
        {
            if let Some(i) = node.records.iter().position(|r| r.id == asset_id) {
                node.records.remove(i);
                if i < node.indexed {
                    node.indexed -= 1;
                }
            }
            for ids in node.index.values_mut() {
                ids.retain(|id| id != asset_id);
            }
        }
        self.hits.remove(&(fav.clone(), asset_id.to_string()));
        self.messages.push(Message::AssetRemoved {
            library_id: fav,
            id: asset_id.to_string(),
        });
        saved
    }

    /// Whether favourites hold a non-hidden appearance with the same content.
    #[must_use]
    pub fn is_in_favorites(&self, definition: Option<&Definition>) -> bool {
        let Some(def) = definition else {
            return false;
        };
        if self.favorite_library.is_empty() {
            return false;
        }
        self.manager
            .definitions(&self.favorite_library)
            .iter()
            .filter(|d| !d.hidden && d.asset.kind == AssetKind::Appearance)
            .any(|d| d.asset.equivalent(&def.asset))
    }

    /// A deep copy of a definition for `target_library` under a fresh UUID, keeping version
    /// and revision. `None` when either is missing or the target is the definition's own
    /// library. Nothing is saved, cached or announced.
    pub fn deep_clone(
        &mut self,
        definition: Option<&Definition>,
        target_library: Option<&str>,
    ) -> Option<Definition> {
        let def = definition?;
        let target = target_library?;
        if def.asset.library_id == target {
            return None;
        }
        let mut copy = def.clone();
        copy.asset.id = self.manager.new_uuid();
        copy.asset.library_id = target.to_string();
        Some(copy)
    }

    /// The current locale.
    #[must_use]
    pub fn current_locale(&self) -> &str {
        &self.locale
    }

    /// The current localisation code.
    #[must_use]
    pub fn localisation(&self) -> &str {
        &self.localisation
    }

    /// Set the locale; always true. An unknown locale becomes `en-US`. After the first
    /// effective change later calls are ignored. Existing records are not re-localised.
    pub fn set_current_locale(&mut self, locale: &str) -> bool {
        if self.locale_latched || self.locale == locale {
            return true;
        }
        let (loc, code) = LOCALES
            .iter()
            .find(|(l, _)| *l == locale)
            .copied()
            .unwrap_or((DEFAULT_LOCALE, DEFAULT_LOCALISATION));
        if loc != self.locale {
            self.locale = loc.to_string();
            self.localisation = code.to_string();
            self.locale_latched = true;
        }
        true
    }

    // ------------------------------------------------------------ search

    /// Whether a search is running.
    #[must_use]
    pub fn is_searching(&self) -> bool {
        self.searching
    }

    /// Whether the record is a hit of the last search.
    #[must_use]
    pub fn search_hit(&self, record: &CacheRecord) -> bool {
        self.hits
            .contains(&(record.library_id.clone(), record.id.clone()))
    }

    /// The hit count of one library in the last completed search.
    #[must_use]
    pub fn hit_count(&self, library_id: &str) -> usize {
        self.tree
            .as_ref()
            .and_then(|t| t.iter().find(|n| n.library_id == library_id))
            .map_or(0, |n| n.hits)
    }

    fn zero_results(&self) -> bool {
        self.tree
            .as_ref()
            .is_none_or(|t| t.iter().all(|n| n.hits == 0))
    }

    /// Start a search: the query is trimmed, lower-cased and split on whitespace. The first
    /// search builds the library tree from the registered libraries. An empty query clears
    /// the hits and reports the previous result state. Always true.
    pub fn start_search(&mut self, query: &str) -> bool {
        self.query = query.to_string();
        self.terms = tokens(&Wide::from(query));
        self.requested = true;
        self.hits.clear();
        if self.tree.is_none() {
            self.tree = Some(
                self.libraries
                    .iter()
                    .map(|l| SearchNode {
                        library_id: l.id.clone(),
                        records: l.records.clone(),
                        ..SearchNode::default()
                    })
                    .collect(),
            );
        }
        if self.terms.is_empty() {
            let zero = self.zero_results();
            self.messages
                .push(Message::SearchFinished { zero_results: zero });
            return true;
        }
        self.searching = true;
        self.cursor = 0;
        true
    }

    /// Index up to [`INDEX_BATCH`] records; true while indexing remains. When everything is
    /// indexed the query is matched, counts stored, a finished message posted and false
    /// returned. False without a message when no search is running.
    pub fn continue_search(&mut self) -> bool {
        if !self.searching {
            return false;
        }
        let Some(tree) = self.tree.as_mut() else {
            self.searching = false;
            return false;
        };
        while self.cursor < tree.len()
            && tree[self.cursor].indexed == tree[self.cursor].records.len()
        {
            self.cursor += 1;
        }
        if self.cursor < tree.len() {
            let node = &mut tree[self.cursor];
            let end = (node.indexed + INDEX_BATCH).min(node.records.len());
            for r in &node.records[node.indexed..end] {
                for t in record_tokens(r) {
                    self.vocabulary.insert(t.clone());
                    node.index.entry(t).or_default().push(r.id.clone());
                }
            }
            node.indexed = end;
            return true;
        }
        self.finish_matching();
        false
    }

    fn finish_matching(&mut self) {
        let terms = self.terms.clone();
        let vocabulary = &self.vocabulary;
        let mut hits = BTreeSet::new();
        if let Some(tree) = self.tree.as_mut() {
            for node in tree.iter_mut() {
                let mut survivors: Option<BTreeSet<String>> = None;
                for term in &terms {
                    let mut union = BTreeSet::new();
                    for word in vocabulary.iter().filter(|w| w.contains(term)) {
                        if let Some(ids) = node.index.get(word) {
                            union.extend(ids.iter().cloned());
                        }
                    }
                    let next: BTreeSet<String> = match survivors {
                        None => union,
                        Some(prev) => prev.intersection(&union).cloned().collect(),
                    };
                    let empty = next.is_empty();
                    survivors = Some(next);
                    if empty {
                        break;
                    }
                }
                let survivors = survivors.unwrap_or_default();
                node.hits = survivors.len();
                for id in survivors {
                    hits.insert((node.library_id.clone(), id));
                }
            }
        }
        self.hits = hits;
        self.searching = false;
        let zero = self.zero_results();
        self.messages
            .push(Message::SearchFinished { zero_results: zero });
    }

    /// Stop a running search: the partial index of the library being indexed is discarded,
    /// hits are kept, nothing is posted.
    pub fn stop_search(&mut self) {
        if !self.searching {
            return;
        }
        if let Some(node) = self.tree.as_mut().and_then(|t| t.get_mut(self.cursor))
            && node.indexed < node.records.len()
        {
            node.indexed = 0;
            node.index.clear();
        }
        self.searching = false;
    }

    /// Clear the search: stop it, clear hits, terms and query, post a finished message with
    /// no zero-results flag and forget the request. With `destroy` the library tree, indexes
    /// and vocabulary are dropped too (libraries registered since are then searched).
    pub fn clear_search(&mut self, destroy: bool) {
        self.stop_search();
        self.hits.clear();
        self.terms.clear();
        self.query.clear();
        self.messages.push(Message::SearchFinished {
            zero_results: false,
        });
        self.requested = false;
        if destroy {
            self.tree = None;
            self.vocabulary.clear();
        }
    }

    fn refresh_search_after_change(&mut self) {
        if !self.requested || self.searching {
            return;
        }
        let query = self.query.clone();
        if let Some(tree) = self.tree.as_mut() {
            for node in tree.iter_mut() {
                if let Some(lib) = self.libraries.iter().find(|l| l.id == node.library_id)
                    && lib.records != node.records
                {
                    node.records.clone_from(&lib.records);
                    node.indexed = 0;
                    node.index.clear();
                }
            }
        }
        self.start_search(&query);
        while self.continue_search() {}
    }
}

/// The logging settings read once at initialisation from `ConfigSetting.xml` in the
/// application directory (never written).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct LogConfig {
    /// Logging on.
    pub enabled: bool,
    /// The log path: a relative path is appended to the application directory as is, with
    /// no separator added; an absolute one is used unchanged.
    pub path: String,
}

/// Read the logging settings: the first `Log` child of the top element; `enabled="true"`
/// (any case) turns logging on. A missing or unreadable file turns it off.
#[must_use]
pub fn read_log_config(app_dir: &str, file: Option<&[u8]>) -> LogConfig {
    let Some(root) = file.and_then(|d| crate::xmlmini::parse_document(d).ok()) else {
        return LogConfig::default();
    };
    let Some(log) = root.children_named("Log").next() else {
        return LogConfig::default();
    };
    let enabled = log
        .attr("enabled")
        .is_some_and(|v| v.eq_ignore_ascii_case("true"));
    let path = log.attr("path").unwrap_or_default();
    let absolute =
        path.starts_with('/') || path.starts_with('\\') || path.as_bytes().get(1) == Some(&b':');
    LogConfig {
        enabled,
        path: if absolute || path.is_empty() {
            path.to_string()
        } else {
            format!("{app_dir}{path}")
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    #[derive(Default)]
    struct Engine {
        libs: Rc<RefCell<BTreeMap<String, Vec<Definition>>>>,
        saves: Rc<RefCell<usize>>,
        uuid: u32,
    }

    impl AssetLibraryManager for Engine {
        fn open(&mut self, path: &str) -> Option<String> {
            let id = path.strip_suffix(".matlib")?.to_string();
            self.libs.borrow_mut().entry(id.clone()).or_default();
            Some(id)
        }
        fn definitions(&self, library_id: &str) -> Vec<Definition> {
            self.libs
                .borrow()
                .get(library_id)
                .cloned()
                .unwrap_or_default()
        }
        fn put_definition(&mut self, library_id: &str, definition: Definition) -> bool {
            let mut libs = self.libs.borrow_mut();
            let list = libs.entry(library_id.to_string()).or_default();
            list.retain(|d| d.asset.id != definition.asset.id);
            list.push(definition);
            true
        }
        fn remove_definition(&mut self, library_id: &str, id: &str) -> bool {
            let mut libs = self.libs.borrow_mut();
            let Some(list) = libs.get_mut(library_id) else {
                return false;
            };
            let before = list.len();
            list.retain(|d| d.asset.id != id);
            list.len() != before
        }
        fn save(&mut self, _library_id: &str) -> bool {
            *self.saves.borrow_mut() += 1;
            true
        }
        fn new_uuid(&mut self) -> String {
            self.uuid += 1;
            format!("UUID-{}", self.uuid)
        }
        fn resolve_image(&self, library_id: &str, image: &str) -> String {
            format!("{library_id}:{image}")
        }
    }

    fn def(id: &str, name: &str, keywords: &[&str], hidden: bool) -> Definition {
        let mut ui = BTreeMap::new();
        ui.insert("eng".to_string(), Wide::from(name));
        ui.insert("deu".to_string(), Wide::from(format!("{name}-de")));
        let mut cats = BTreeMap::new();
        cats.insert("eng".to_string(), vec!["Metal/Steel".to_string()]);
        cats.insert(String::new(), vec!["global".to_string()]);
        Definition {
            asset: ApiAsset::new(AssetKind::Appearance, "PrismOpaque", id, name),
            hidden,
            aspect: APPEARANCE_ASPECT.into(),
            ui_names: ui,
            description: "A Shiny thing".into(),
            keywords: keywords.iter().map(|s| (*s).to_string()).collect(),
            categories: cats,
            attachments: vec![("thumbnail".into(), "sw\\a.png".into())],
        }
    }

    type Libs = Rc<RefCell<BTreeMap<String, Vec<Definition>>>>;

    fn service(defs: Vec<Definition>) -> (ContentService, Libs) {
        let engine = Engine::default();
        let libs = engine.libs.clone();
        libs.borrow_mut().insert("L".into(), defs);
        let mut s = ContentService::new(Box::new(engine));
        assert!(s.load_asset_library("L.matlib"));
        (s, libs)
    }

    #[test]
    fn records_and_lookups() {
        let (s, _) = service(vec![
            def("A", "Red", &[], false),
            def("B", "Blue", &[], true),
            def("", "NoId", &[], false),
        ]);
        let mut out = vec![];
        s.asset_list_by_id("L", &mut out);
        assert_eq!(out.len(), 1);
        let r = &out[0];
        assert_eq!(r.name, "Red");
        assert_eq!(r.image, "sw/a.png");
        assert_eq!(r.image_url, "L:sw/a.png");
        assert_eq!(r.global_categories, ["global"]);
        assert_eq!((r.data_state, r.publish_state), (1, 100));
        s.asset_list_by_path("L.matlib", &mut out);
        assert_eq!(out.len(), 2);
        s.asset_list_by_path("l.matlib", &mut out);
        assert_eq!(out.len(), 2);
        assert_eq!(s.library_file_by_identifier("L"), "L.matlib");
        assert_eq!(s.library_file_by_identifier("X"), "");
        assert_eq!(
            s.find_asset_name_by_library_id("L", &Wide::from("Red")),
            Some("A".into())
        );
        assert_eq!(
            s.find_asset_name_by_library_id("L", &Wide::from("red")),
            None
        );
        assert!(s.find_material("L.matlib", "A").0);
        assert!(!s.find_material("L.matlib", "B").0);
    }

    #[test]
    fn unique_names() {
        let (s, _) = service(vec![
            def("1", "X", &[], false),
            def("2", "X(2)", &[], false),
            def("3", "Y(1)", &[], false),
        ]);
        assert_eq!(s.unique_asset_name("L", &Wide::from("X")), "X(1)");
        assert_eq!(s.unique_asset_name("L", &Wide::from("Z")), "Z");
        assert_eq!(s.unique_asset_name("L", &Wide::from("Y(1)")), "Y(1)(1)");
        assert_eq!(s.unique_asset_name("nope", &Wide::from("X")), "X");
        // A lone surrogate in a record name is compared and kept as code units.
        let lone = Wide::from_units(vec![u16::from(b'Q'), 0xD83D]);
        let mut d = def("4", "Q", &[], false);
        d.ui_names.insert("eng".to_string(), lone.clone());
        let (s, _) = service(vec![d]);
        let mut want = lone.clone();
        want.push_str("(1)");
        assert_eq!(s.unique_asset_name("L", &lone), want);
        assert_eq!(
            s.find_asset_name_by_library_id("L", &lone),
            Some("4".into())
        );
    }

    #[test]
    fn search_and_and_substrings() {
        let mut defs = Vec::new();
        for i in 0..150 {
            defs.push(def(&format!("id{i}"), &format!("Plain {i}"), &[], false));
        }
        defs.push(def("s1", "Steel Brushed", &["Satin"], false));
        defs.push(def("s2", "Steel Polished", &[], false));
        let (mut s, _) = service(defs);
        assert!(!s.continue_search());
        assert!(s.start_search("  STEEL  sat "));
        assert!(s.is_searching());
        let mut calls = 0;
        while s.continue_search() {
            calls += 1;
        }
        assert_eq!(calls, 2);
        let mut out = vec![];
        s.asset_list_by_id("L", &mut out);
        let hits: Vec<_> = out
            .iter()
            .filter(|r| s.search_hit(r))
            .map(|r| r.id.clone())
            .collect();
        assert_eq!(hits, ["s1"]);
        assert_eq!(s.hit_count("L"), 1);
        assert_eq!(
            s.messages.last(),
            Some(&Message::SearchFinished {
                zero_results: false
            })
        );
        // Indexes persist: a repeat search matches on the first call.
        s.start_search("polish");
        assert!(!s.continue_search());
        assert_eq!(s.hit_count("L"), 1);
        // A term with no word gives no hits.
        s.start_search("steel zzz");
        assert!(!s.continue_search());
        assert_eq!(
            s.messages.last(),
            Some(&Message::SearchFinished { zero_results: true })
        );
        // Empty query: hits cleared, previous state reported.
        s.start_search("   ");
        assert!(!s.is_searching());
        assert_eq!(
            s.messages.last(),
            Some(&Message::SearchFinished { zero_results: true })
        );
        s.clear_search(true);
        assert_eq!(
            s.messages.last(),
            Some(&Message::SearchFinished {
                zero_results: false
            })
        );
    }

    #[test]
    fn favourites_and_clone() {
        let (mut s, libs) = service(vec![def("A", "Red", &[], false)]);
        libs.borrow_mut().insert("FAV".into(), vec![]);
        assert!(s.load_asset_library("FAV.matlib"));
        let d = def("A", "Red", &[], false);
        assert!(!s.add_asset_to_favorite(&d));
        s.set_favorite_library("FAV");
        assert!(s.add_asset_to_favorite(&d));
        assert!(s.is_in_favorites(Some(&d)));
        assert!(!s.is_in_favorites(None));
        let mut out = vec![];
        s.asset_list_by_id("FAV", &mut out);
        assert_eq!(out.len(), 1);
        assert!(s.remove_asset_from_favorite("A"));
        assert!(!s.remove_asset_from_favorite("A"));
        assert!(!s.is_in_favorites(Some(&d)));
        let mut own = d.clone();
        own.asset.library_id = "L".into();
        assert!(s.deep_clone(Some(&own), Some("L")).is_none());
        let c = s.deep_clone(Some(&own), Some("FAV")).unwrap();
        assert_eq!(c.asset.id, "UUID-1");
        assert_eq!(
            (c.asset.version, c.asset.revision),
            (own.asset.version, own.asset.revision)
        );
    }

    #[test]
    fn log_config() {
        let doc = b"\xef\xbb\xbf<Config><Log enabled=\"TRUE\" path=\"logs/cs.log\"/><Log enabled=\"false\"/></Config>";
        let c = read_log_config("C:/App/", Some(doc));
        assert_eq!(
            c,
            LogConfig {
                enabled: true,
                path: "C:/App/logs/cs.log".into()
            }
        );
        let abs = read_log_config(
            "C:/App/",
            Some(b"<C><Log enabled=\"no\" path=\"D:/x.log\"/></C>"),
        );
        assert_eq!(
            abs,
            LogConfig {
                enabled: false,
                path: "D:/x.log".into()
            }
        );
        assert_eq!(read_log_config("C:/App/", None), LogConfig::default());
    }

    #[test]
    fn locale_latches() {
        let (mut s, _) = service(vec![]);
        assert!(s.set_current_locale("en-US"));
        assert!(s.set_current_locale("zn-TW"));
        assert_eq!((s.current_locale(), s.localisation()), ("zn-TW", "cht"));
        assert!(s.set_current_locale("de-DE"));
        assert_eq!(s.current_locale(), "zn-TW");
        let (mut t, _) = service(vec![]);
        t.set_current_locale("zh-TW");
        assert_eq!(t.current_locale(), "en-US");
        t.set_current_locale("fr-FR");
        assert_eq!(t.localisation(), "fra");
    }

    #[test]
    fn current_library_messages() {
        let (mut s, _) = service(vec![]);
        s.set_current_library("L");
        s.set_current_library("L");
        assert_eq!(
            s.messages
                .iter()
                .filter(|m| **m == Message::LibrarySettingChanged)
                .count(),
            1
        );
    }

    #[test]
    fn reload_and_added_assets_reach_a_requested_search() {
        let (mut s, libs) = service(vec![def("A", "Red", &[], false)]);
        s.start_search("blue");
        while s.continue_search() {}
        assert_eq!(s.hit_count("L"), 0);
        libs.borrow_mut()
            .get_mut("L")
            .unwrap()
            .push(def("B", "Blue", &[], false));
        assert!(s.add_asset_to_library("L", "B"));
        assert_eq!(s.hit_count("L"), 1);
        libs.borrow_mut()
            .get_mut("L")
            .unwrap()
            .retain(|d| d.asset.id != "A");
        s.load_library_data("L", true);
        assert!(s.messages.contains(&Message::AssetRemoved {
            library_id: "L".into(),
            id: "A".into()
        }));
    }
}
