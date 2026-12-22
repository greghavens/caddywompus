//! Entity-token handles and the server-side TokenBuffers.
//!
//! §2.6: entity tokens are compressed 32-bit integers that identify faces, edges, bodies,
//! features, parameters, sketches, profiles and occurrences. The MCP layer maps the API
//! token strings of the design layer onto numeric handles in a shared cache: ids start
//! at 1 and wrap to 1, a cache hit reuses its handle, and a miss at capacity evicts the
//! least recently used entry before allocation. The default capacity is 100000. Reverse
//! lookup exists; a token can cease to resolve after eviction.
//!
//! §3.5: eligible Read results (arrays of at most 50 entries stay inline) extract the
//! unsigned integer `entityToken` values of larger arrays into named TokenBuffers stored
//! server-side. 1 to 2000 extracted tokens store a buffer; above 2000 the query errors
//! without storing. At 100 stored buffers the oldest insertion is evicted before storing
//! another; the buffer-name suffix comes from a single incrementing counter modulo 1000.

use std::collections::{BTreeMap, HashMap};

use serde_json::Value;

/// The default handle-cache capacity (§2.6).
pub const DEFAULT_TOKEN_CAPACITY: usize = 100_000;
/// The largest array a TokenBuffer may hold (§3.5).
pub const TOKEN_BUFFER_MAX_TOKENS: usize = 2_000;
/// The number of stored TokenBuffers before the oldest insertion is evicted (§3.5).
pub const TOKEN_BUFFER_MAX_BUFFERS: usize = 100;
/// Arrays of at most this many entries are returned inline (§3.5).
pub const TOKEN_INLINE_LIMIT: usize = 50;

/// The shared API-token to 32-bit-handle cache (§2.6).
///
/// Ids are allocated in order starting at 1; after the last u32 value the next id wraps
/// to 1 again. A hit reuses the handle and refreshes the entry's recency; a miss at
/// capacity evicts the least recently used entry before the new allocation.
#[derive(Debug)]
pub struct TokenCache {
    capacity: usize,
    next_id: u32,
    clock: u64,
    by_token: HashMap<String, u32>,
    by_id: HashMap<u32, String>,
    recency: HashMap<u32, u64>,
    lru: BTreeMap<u64, u32>,
}

impl Default for TokenCache {
    fn default() -> Self {
        Self::new()
    }
}

impl TokenCache {
    /// A cache with the default capacity (§2.6).
    #[must_use]
    pub fn new() -> Self {
        Self::with_capacity(DEFAULT_TOKEN_CAPACITY)
    }

    /// A cache with an explicit capacity.
    #[must_use]
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            capacity,
            next_id: 1,
            clock: 0,
            by_token: HashMap::new(),
            by_id: HashMap::new(),
            recency: HashMap::new(),
            lru: BTreeMap::new(),
        }
    }

    /// The configured capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.capacity
    }

    /// The number of resident handles.
    #[must_use]
    pub fn len(&self) -> usize {
        self.by_token.len()
    }

    /// Whether no handle is resident.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.by_token.is_empty()
    }

    /// The handle `token` maps to, allocating one on a miss (§2.6).
    pub fn encode(&mut self, token: &str) -> u32 {
        self.clock = self.clock.wrapping_add(1);
        if let Some(&id) = self.by_token.get(token) {
            self.touch(id);
            return id;
        }
        while self.by_token.len() >= self.capacity && !self.lru.is_empty() {
            self.evict_lru();
        }
        let id = self.next_id;
        // Ids start at 1 and wrap to 1 (§2.6): 0 is never allocated.
        self.next_id = self.next_id.checked_add(1).unwrap_or(1);
        self.by_token.insert(token.to_owned(), id);
        self.by_id.insert(id, token.to_owned());
        self.touch(id);
        id
    }

    /// The API token behind handle `id`, refreshing its recency (§2.6). `None` when the
    /// entry was evicted and the token no longer resolves.
    pub fn decode(&mut self, id: u32) -> Option<String> {
        let token = self.by_id.get(&id)?.clone();
        self.touch(id);
        Some(token)
    }

    /// The API token behind handle `id` without refreshing its recency.
    #[must_use]
    pub fn peek(&self, id: u32) -> Option<&str> {
        self.by_id.get(&id).map(String::as_str)
    }

    fn touch(&mut self, id: u32) {
        if let Some(old) = self.recency.remove(&id) {
            self.lru.remove(&old);
        }
        self.lru.insert(self.clock, id);
        self.recency.insert(id, self.clock);
    }

    fn evict_lru(&mut self) {
        let Some((&_clock, &id)) = self.lru.iter().next() else {
            return;
        };
        self.lru.pop_first();
        self.recency.remove(&id);
        if let Some(token) = self.by_id.remove(&id) {
            self.by_token.remove(&token);
        }
    }
}

/// A stored TokenBuffer (§3.5): the name the response carries and its tokens.
#[derive(Debug)]
pub struct StoredBuffer {
    /// The generated name (capitalised type word, underscore, three-digit sequence).
    pub name: String,
    /// The extracted unsigned integer entity tokens, in array order.
    pub tokens: Vec<u32>,
}

/// The server-side store of named TokenBuffers (§3.5).
///
/// At [`TOKEN_BUFFER_MAX_BUFFERS`] stored buffers the oldest insertion is evicted before
/// storing another. Buffer names come from a single incrementing counter modulo 1000,
/// formatted as three digits.
#[derive(Debug, Default)]
pub struct TokenBufferStore {
    buffers: Vec<StoredBuffer>,
    by_name: HashMap<String, usize>,
    counter: u32,
}

impl TokenBufferStore {
    /// An empty store.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The number of stored buffers.
    #[must_use]
    pub fn len(&self) -> usize {
        self.buffers.len()
    }

    /// Whether no buffer is stored.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.buffers.is_empty()
    }

    /// The buffer stored under `name`, if any.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&[u32]> {
        let index = *self.by_name.get(name)?;
        Some(self.buffers[index].tokens.as_slice())
    }

    /// Drops the buffer stored under `name`; false when there is none.
    pub fn remove(&mut self, name: &str) -> bool {
        let Some(index) = self.by_name.remove(name) else {
            return false;
        };
        let last = self.buffers.len() - 1;
        if index != last {
            // The last buffer takes the removed slot; its index moves with it.
            let moved = self.buffers.swap_remove(index);
            self.by_name.insert(moved.name, index);
        } else {
            self.buffers.pop();
        }
        true
    }

    /// Stores `tokens` under a generated name and returns it. Evicts the oldest insertion
    /// first when the store is at capacity (§3.5).
    pub fn store(&mut self, query_type: &str, tokens: Vec<u32>) -> String {
        if self.buffers.len() >= TOKEN_BUFFER_MAX_BUFFERS && !self.buffers.is_empty() {
            // Evict the oldest insertion (front of the list).
            if let Some(evicted) = self.buffers.first() {
                self.by_name.remove(evicted.name.as_str());
            }
            self.buffers.remove(0);
            for entry in self.by_name.values_mut() {
                *entry = entry.saturating_sub(1);
            }
        }
        let name = self.next_name(query_type);
        self.by_name.insert(name.clone(), self.buffers.len());
        self.buffers.push(StoredBuffer {
            name: name.clone(),
            tokens,
        });
        name
    }

    /// The next generated name: a capitalised type word, an underscore and the three-digit
    /// sequence number of the counter modulo 1000 (§3.5).
    fn next_name(&mut self, query_type: &str) -> String {
        let suffix = self.counter % 1000;
        self.counter = self.counter.wrapping_add(1);
        let mut word = String::new();
        let mut chars = query_type.chars();
        if let Some(first) = chars.next() {
            word.extend(first.to_uppercase());
            word.push_str(chars.as_str());
        }
        format!("{word}_{suffix:03}")
    }
}

/// Extracts the unsigned integer `entityToken` values of a result array (§3.5). Only
/// integral values count; anything else is skipped and, when nothing is extracted, the
/// response is left unchanged.
#[must_use]
pub fn extract_entity_tokens(items: &[Value]) -> Vec<u32> {
    items
        .iter()
        .filter_map(|item| item.get("entityToken"))
        .filter_map(Value::as_u64)
        .filter(|value| *value <= u64::from(u32::MAX))
        .map(|value| value as u32)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn ids_start_at_one_and_increase() {
        let mut cache = TokenCache::new();
        assert_eq!(cache.encode("t1"), 1);
        assert_eq!(cache.encode("t2"), 2);
        assert_eq!(cache.encode("t3"), 3);
    }

    #[test]
    fn cache_hit_reuses_handle() {
        let mut cache = TokenCache::new();
        let first = cache.encode("a");
        let second = cache.encode("a");
        assert_eq!(first, second);
        assert_eq!(cache.len(), 1);
    }

    #[test]
    fn last_id_wraps_to_one() {
        let mut cache = TokenCache::with_capacity(4);
        cache.next_id = u32::MAX;
        let last = cache.encode("top");
        assert_eq!(last, u32::MAX);
        let next = cache.encode("wrap-around");
        assert_eq!(next, 1);
        assert_eq!(cache.next_id, 2);
    }

    #[test]
    fn miss_at_capacity_evicts_least_recently_used() {
        let mut cache = TokenCache::with_capacity(3);
        cache.encode("a");
        cache.encode("b");
        cache.encode("c");
        // Touch "a" so "b" becomes the least recently used.
        assert_eq!(cache.encode("a"), 1);
        let d = cache.encode("d");
        assert_eq!(d, 4);
        // "b" was evicted; its token no longer resolves.
        assert_eq!(cache.decode(2), None);
        assert!(cache.peek(2).is_none());
        assert!(cache.peek(1).is_some());
        assert!(cache.peek(3).is_some());
        assert_eq!(cache.len(), 3);
    }

    #[test]
    fn decode_refreshes_recency() {
        let mut cache = TokenCache::with_capacity(3);
        cache.encode("a");
        cache.encode("b");
        cache.encode("c");
        // Decode "a" (handle 1) so "b" is the oldest.
        assert_eq!(cache.decode(1), Some("a".to_owned()));
        cache.encode("d");
        assert!(cache.peek(2).is_none());
        assert!(cache.peek(1).is_some());
    }

    #[test]
    fn reverse_lookup_round_trips() {
        let mut cache = TokenCache::new();
        let id = cache.encode("face:42");
        assert_eq!(cache.decode(id).as_deref(), Some("face:42"));
    }

    #[test]
    fn buffer_names_use_type_word_and_counter_mod_1000() {
        let mut store = TokenBufferStore::new();
        assert_eq!(store.store("edges", vec![1, 2]), "Edges_000");
        assert_eq!(store.store("edgesByType", vec![3]), "EdgesByType_001");
        assert_eq!(store.store("selection", vec![]), "Selection_002");
        assert_eq!(store.len(), 3);
    }

    #[test]
    fn buffer_suffix_wraps_at_1000() {
        let mut store = TokenBufferStore::new();
        for i in 0..1000 {
            let name = store.store("edges", vec![i]);
            assert_eq!(name, format!("Edges_{i:03}"));
        }
        assert_eq!(store.store("edges", vec![]), "Edges_000");
    }

    #[test]
    fn hundred_buffers_evict_oldest_insertion() {
        let mut store = TokenBufferStore::new();
        for i in 0..TOKEN_BUFFER_MAX_BUFFERS {
            store.store("edges", vec![i as u32]);
        }
        assert_eq!(store.len(), TOKEN_BUFFER_MAX_BUFFERS);
        // The first stored buffer is still resident.
        assert_eq!(store.get("Edges_000"), Some([0_u32].as_slice()));
        // One more evicts it.
        store.store("edges", vec![999]);
        assert_eq!(store.len(), TOKEN_BUFFER_MAX_BUFFERS);
        assert!(store.get("Edges_000").is_none());
        assert_eq!(store.get("Edges_001"), Some([1_u32].as_slice()));
    }

    #[test]
    fn buffer_lookup_after_eviction_shift() {
        let mut store = TokenBufferStore::new();
        for i in 0..101 {
            store.store("faces", vec![i as u32]);
        }
        // Faces_000 and Faces_001 were evicted; the rest resolve.
        assert!(store.get("Faces_000").is_none());
        assert_eq!(store.get("Faces_002"), Some([2_u32].as_slice()));
        assert_eq!(store.get("Faces_100"), Some([100_u32].as_slice()));
    }

    #[test]
    fn extraction_takes_only_unsigned_integers() {
        let items = vec![
            json!({"entityToken": 7}),
            json!({"entityToken": 8.5}),
            json!({"entityToken": "9"}),
            json!({"noToken": 1}),
            json!({"entityToken": 10}),
        ];
        assert_eq!(extract_entity_tokens(&items), vec![7, 10]);
    }
}
