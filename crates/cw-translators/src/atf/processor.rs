//! `ATF::TranslationProcessor`, the producer and consumer contracts, events and
//! workdata (translators-and-derivatives.md §2.2–§2.5).
//!
//! [`TranslationProcessor::process`] runs the settled order of §2.3:
//!
//! 1. the consumer is asked for the extension ids it accepts (`SupportedExtensions`), and
//!    that set is handed to the producer's startup;
//! 2. the producer loads the universe (`LoadUniverse`);
//! 3. the consumer starts (`BeginProcess`);
//! 4. the objects are traversed depth-first from the root: every admitted object is
//!    passed to `Consume`; an object with entity attributes also reaches the attribute
//!    overload; for the container-like kinds (see [`ends_container`])
//!    `EndContainerObjectConsume` follows at once, whatever `Consume` returned — it is
//!    not deferred until the children are done;
//! 5. the consumer ends (`EndProcess`), once.
//!
//! The filter of [`ProcessorOptions`] decides which objects are forwarded (§2.3). A failed
//! step makes `process` return false; failure never modifies the source (§2.2 step 12).
//! Multithreaded and single-threaded runs give identical output (D-TD-2): this
//! implementation is deterministic and records the flag only.
//!
//! The value `Consume` returns does not steer the traversal: it tells the processor
//! which objects it may release once consumed ([`ConsumptionReturn`]); the released
//! objects are recorded ([`TranslationProcessor::released`]). Every consumer of the
//! reference returns 1 for every kind, the kinds it writes included.

use cw_math::Matrix4;

use super::extension::ExtensionIdSet;
use super::filter::ProcessorOptions;
use super::model::{AtfData, NodeId, ObjectKind, Universe, mul};
use crate::error::Result;

/// The severity of an event (`ListenEventSeverity` threshold, `EventSeverity`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Severity {
    /// Information.
    Info,
    /// A warning; the run continues.
    Warning,
    /// An error on one object; the run continues.
    Error,
    /// A fatal error; the run fails.
    Fatal,
}

/// The event classes of §2.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EventKind {
    /// `ObjectProcessEvent`: a per-object warning or error.
    ObjectProcess,
    /// `ExceptionEvent`: an exception surfaced as an event.
    Exception,
    /// `GeneralWarningEvent`.
    GeneralWarning,
    /// `WorkdataEvent`.
    Workdata,
}

/// One event of a run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AtfEvent {
    /// The event class.
    pub kind: EventKind,
    /// The severity.
    pub severity: Severity,
    /// The log text (this crate's own wording; event texts go to the log only, §2.5).
    pub message: String,
    /// The object the event is about, when any (`SetObjectId`).
    pub object: Option<NodeId>,
    /// The reporting component (`SetReporter`).
    pub reporter: Option<String>,
}

/// Collects the events of one run.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct EventManager {
    events: Vec<AtfEvent>,
}

impl EventManager {
    /// Records an event.
    pub fn post(&mut self, event: AtfEvent) {
        self.events.push(event);
    }

    /// Records an `ObjectProcessEvent`.
    pub fn object(
        &mut self,
        severity: Severity,
        object: Option<NodeId>,
        message: impl Into<String>,
    ) {
        self.post(AtfEvent {
            kind: EventKind::ObjectProcess,
            severity,
            message: message.into(),
            object,
            reporter: None,
        });
    }

    /// Records a `GeneralWarningEvent`.
    pub fn warning(&mut self, message: impl Into<String>) {
        self.post(AtfEvent {
            kind: EventKind::GeneralWarning,
            severity: Severity::Warning,
            message: message.into(),
            object: None,
            reporter: None,
        });
    }

    /// Records an `ExceptionEvent`.
    pub fn exception(&mut self, severity: Severity, message: impl Into<String>) {
        self.post(AtfEvent {
            kind: EventKind::Exception,
            severity,
            message: message.into(),
            object: None,
            reporter: None,
        });
    }

    /// Every event in posting order.
    #[must_use]
    pub fn events(&self) -> &[AtfEvent] {
        &self.events
    }

    /// True when a fatal event was posted.
    #[must_use]
    pub fn has_fatal(&self) -> bool {
        self.events.iter().any(|e| e.severity == Severity::Fatal)
    }
}

/// `ATF::EventHistoryListener`: keeps the events at or above a severity threshold.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EventHistoryListener {
    threshold: Severity,
    events: Vec<AtfEvent>,
}

impl Default for EventHistoryListener {
    fn default() -> Self {
        Self::new(Severity::Info)
    }
}

impl EventHistoryListener {
    /// A listener keeping events of `threshold` and above.
    #[must_use]
    pub fn new(threshold: Severity) -> Self {
        Self {
            threshold,
            events: Vec::new(),
        }
    }

    /// `ListenEventSeverity`.
    #[must_use]
    pub const fn listen_event_severity(&self) -> Severity {
        self.threshold
    }

    /// `OnEvent`.
    pub fn on_event(&mut self, e: &AtfEvent) {
        if e.severity >= self.threshold {
            self.events.push(e.clone());
        }
    }

    /// `EventsCount`.
    #[must_use]
    pub fn events_count(&self) -> usize {
        self.events.len()
    }

    /// `EventAt`.
    #[must_use]
    pub fn event_at(&self, i: usize) -> Option<&AtfEvent> {
        self.events.get(i)
    }
}

/// `ATF::HostProductInfo`: product name, ADP session id and the ADP flag (§2.2 step 7).
/// Analytics delivery is out of scope (§12); the record is kept for completeness.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HostProductInfo {
    /// The product name.
    pub product_name: String,
    /// The analytics session id.
    pub session_id: String,
    /// The analytics flag.
    pub analytics_enabled: bool,
}

impl HostProductInfo {
    /// The host record the translators construct: product name, empty session, flag on.
    #[must_use]
    pub fn new(product_name: &str) -> Self {
        Self {
            product_name: product_name.to_owned(),
            session_id: String::new(),
            analytics_enabled: true,
        }
    }
}

/// `ATF::ProducerWorkdata`: the record of what was read (analytics only, §2.5).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ProducerWorkdata {
    /// Producer name.
    pub producer_name: String,
    /// Source file extension.
    pub file_extension: String,
    /// True when the source is an assembly.
    pub is_assembly: bool,
    /// True when the source carries PMI.
    pub has_pmi: bool,
    /// True when the source carries 2D drawings.
    pub has_2d_drawings: bool,
}

/// `ATF::ConsumerWorkdata`: the record of what was written (analytics only, §2.5).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ConsumerWorkdata {
    /// Consumer name.
    pub consumer_name: String,
    /// Target file extension.
    pub file_extension: String,
}

/// `ATF::IProducer` (§2.4).
pub trait Producer {
    /// Starts the producer with the extension ids the consumer accepts.
    ///
    /// # Errors
    /// A startup failure fails the run.
    fn startup(&mut self, _accepted: &ExtensionIdSet) -> Result<()> {
        Ok(())
    }

    /// `LoadUniverse`: reads the source.
    ///
    /// # Errors
    /// An unreadable source fails the run.
    fn load_universe(&mut self, events: &mut EventManager) -> Result<Universe>;

    /// The producer's own answer to "want invisible" (§2.2 step 5).
    fn want_invisible(&self) -> bool {
        false
    }

    /// `WorkdataForAnalytics`.
    fn workdata(&self) -> ProducerWorkdata {
        ProducerWorkdata::default()
    }
}

/// `IConsumer::ConsumptionReturnTypeEnum`: what the processor may do with an object once
/// it is consumed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ConsumptionReturn {
    /// 0: the object stays in the processor's tree.
    Keep,
    /// 1: the object is done: it is released with those of its children no other parent
    /// still refers to (the value every consumer returns).
    Release,
    /// 2 (any other nonzero value): the object and its whole subtree are released,
    /// shared children included.
    ReleaseSubtree,
    /// No value: the run aborts.
    Abort,
}

/// True for the kinds `EndContainerObjectConsume` is sent for, right after their
/// `Consume`: file, assembly, part, instance, geometric set, sketch, annotation callout,
/// annotation callout element, assembly feature override and extension geometry.
#[must_use]
pub const fn ends_container(kind: ObjectKind) -> bool {
    matches!(
        kind,
        ObjectKind::File
            | ObjectKind::Assembly
            | ObjectKind::Part
            | ObjectKind::Instance
            | ObjectKind::GeometricSet
            | ObjectKind::Sketch
            | ObjectKind::AnnotationCallout
            | ObjectKind::AnnotationCalloutElement
            | ObjectKind::AssemblyFeatureOverride
            | ObjectKind::ExtensionGeometry
    )
}

/// What a consumer sees about the object being consumed.
#[derive(Clone, Debug, PartialEq)]
pub struct ConsumeContext {
    /// The node.
    pub node: NodeId,
    /// The instance nodes from the root to the node's container.
    pub instance_path: Vec<NodeId>,
    /// The containers from the root to the node (the node excluded).
    pub container_path: Vec<NodeId>,
    /// The accumulated world transform at the node.
    pub world: Matrix4,
    /// True when the node and everything above it are visible.
    pub visible: bool,
}

/// `ATF::IConsumer` (§2.4).
pub trait Consumer {
    /// `SupportedExtensions`: the extension type ids the consumer accepts.
    fn supported_extensions(&self) -> ExtensionIdSet {
        ExtensionIdSet::new()
    }

    /// `BeginProcess`.
    ///
    /// # Errors
    /// A start failure fails the run.
    fn begin_process(&mut self, _universe: &Universe, _events: &mut EventManager) -> Result<()> {
        Ok(())
    }

    /// `Consume` for one object.
    fn consume(
        &mut self,
        universe: &Universe,
        ctx: &ConsumeContext,
        events: &mut EventManager,
    ) -> ConsumptionReturn;

    /// `EndContainerObjectConsume`.
    fn end_container(
        &mut self,
        _universe: &Universe,
        _ctx: &ConsumeContext,
        _events: &mut EventManager,
    ) {
    }

    /// The attribute overload `Consume(UTF8String, EntityAttributes)`.
    fn consume_attributes(&mut self, _name: &str, _attributes: &[(String, String)]) {}

    /// `EndProcess`: writes the output.
    ///
    /// # Errors
    /// A write failure fails the run.
    fn end_process(&mut self, universe: &Universe, events: &mut EventManager) -> Result<()>;

    /// `WorkdataForAnalytics`.
    fn workdata(&self) -> ConsumerWorkdata {
        ConsumerWorkdata::default()
    }
}

/// `ATF::TranslationProcessor`.
pub struct TranslationProcessor<'a> {
    host: HostProductInfo,
    producer: &'a mut dyn Producer,
    consumer: &'a mut dyn Consumer,
    options: ProcessorOptions,
    multi_thread: bool,
    listener: Option<&'a mut EventHistoryListener>,
    events: EventManager,
    consumed: Vec<(NodeId, ObjectKind)>,
    released: Vec<NodeId>,
}

impl std::fmt::Debug for TranslationProcessor<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TranslationProcessor")
            .field("host", &self.host)
            .field("options", &self.options)
            .field("multi_thread", &self.multi_thread)
            .finish_non_exhaustive()
    }
}

impl<'a> TranslationProcessor<'a> {
    /// `TranslationProcessor(hostInfo, producer, consumer, processorOptions)`.
    pub fn new(
        host: HostProductInfo,
        producer: &'a mut dyn Producer,
        consumer: &'a mut dyn Consumer,
        options: ProcessorOptions,
    ) -> Self {
        Self {
            host,
            producer,
            consumer,
            options,
            multi_thread: true,
            listener: None,
            events: EventManager::default(),
            consumed: Vec::new(),
            released: Vec::new(),
        }
    }

    /// `DisableMultiThread`.
    pub fn disable_multi_thread(&mut self, disable: bool) {
        self.multi_thread = !disable;
    }

    /// True unless multithreading was disabled.
    #[must_use]
    pub const fn multi_thread(&self) -> bool {
        self.multi_thread
    }

    /// `AddTranslationEventListener`.
    pub fn add_translation_event_listener(&mut self, listener: &'a mut EventHistoryListener) {
        self.listener = Some(listener);
    }

    /// The host record.
    #[must_use]
    pub const fn host(&self) -> &HostProductInfo {
        &self.host
    }

    /// The events of the last run.
    #[must_use]
    pub fn events(&self) -> &[AtfEvent] {
        self.events.events()
    }

    /// The objects the last run released, in release order.
    #[must_use]
    pub fn released(&self) -> &[NodeId] {
        &self.released
    }

    /// The objects forwarded to `Consume` in the last run, in order.
    #[must_use]
    pub fn consumed(&self) -> &[(NodeId, ObjectKind)] {
        &self.consumed
    }

    /// `Process()`: runs the translation; false on failure.
    pub fn process(&mut self) -> bool {
        self.events = EventManager::default();
        self.consumed.clear();
        let ok = self.run();
        if let Some(l) = self.listener.as_deref_mut() {
            for e in self.events.events() {
                l.on_event(e);
            }
        }
        ok
    }

    fn run(&mut self) -> bool {
        let accepted = self.consumer.supported_extensions();
        if let Err(e) = self.producer.startup(&accepted) {
            self.events.exception(Severity::Fatal, e.to_string());
            return false;
        }
        let universe = match self.producer.load_universe(&mut self.events) {
            Ok(u) => u,
            Err(e) => {
                self.events.exception(Severity::Fatal, e.to_string());
                return false;
            }
        };
        if let Err(e) = self.consumer.begin_process(&universe, &mut self.events) {
            self.events.exception(Severity::Fatal, e.to_string());
            return false;
        }
        let root = universe.root();
        self.released.clear();
        let mut walker = Walker {
            universe: &universe,
            options: &self.options,
            consumer: &mut *self.consumer,
            events: &mut self.events,
            consumed: &mut self.consumed,
            released: &mut self.released,
            parents: parent_counts(&universe),
            aborted: false,
        };
        walker.visit(
            root,
            Matrix4::IDENTITY,
            true,
            &mut Vec::new(),
            &mut Vec::new(),
        );
        if walker.aborted {
            return false;
        }
        if let Err(e) = self.consumer.end_process(&universe, &mut self.events) {
            self.events.exception(Severity::Fatal, e.to_string());
            return false;
        }
        !self.events.has_fatal()
    }
}

struct Walker<'u, 'c> {
    universe: &'u Universe,
    options: &'u ProcessorOptions,
    consumer: &'c mut dyn Consumer,
    events: &'c mut EventManager,
    consumed: &'c mut Vec<(NodeId, ObjectKind)>,
    released: &'c mut Vec<NodeId>,
    parents: Vec<usize>,
    aborted: bool,
}

/// How many parents refer to each node (child lists and instance targets).
fn parent_counts(u: &Universe) -> Vec<usize> {
    let mut n = vec![0usize; u.nodes().len()];
    for node in u.nodes() {
        if let AtfData::Instance { target, .. } = &node.data
            && let Some(c) = n.get_mut(*target)
        {
            *c += 1;
        }
        for &c in node.data.children() {
            if let Some(x) = n.get_mut(c) {
                *x += 1;
            }
        }
    }
    n
}

impl Walker<'_, '_> {
    /// Records the release of `id` (not the root) and of its children: with `subtree`
    /// all of them, otherwise only those no other parent refers to. The views, layers
    /// and groups directly under the root are never released this way.
    fn release(&mut self, id: NodeId, subtree: bool) {
        let root = self.universe.root();
        if id == root || self.released.contains(&id) {
            return;
        }
        self.released.push(id);
        let node = self.universe.node(id);
        let mut children: Vec<NodeId> = node.data.children().to_vec();
        if let AtfData::Instance { target, .. } = &node.data {
            children.push(*target);
        }
        for c in children {
            if self.top_level_kept(c) {
                continue;
            }
            if !subtree && self.parents.get(c).copied().unwrap_or(0) > 1 {
                continue;
            }
            self.release(c, subtree);
        }
    }

    /// A view, layer or group directly under the root.
    fn top_level_kept(&self, id: NodeId) -> bool {
        let root = self.universe.root();
        self.universe.node(root).data.children().contains(&id)
            && matches!(
                self.universe.node(id).kind(),
                ObjectKind::View | ObjectKind::Layer | ObjectKind::Group
            )
    }

    fn visit(
        &mut self,
        id: NodeId,
        world: Matrix4,
        visible: bool,
        instances: &mut Vec<NodeId>,
        containers: &mut Vec<NodeId>,
    ) {
        if self.aborted {
            return;
        }
        let node = self.universe.node(id);
        let visible = visible && node.visible;
        let kind = node.kind();
        let solid = matches!(node.data, AtfData::Brep { solid: true, .. });
        let hierarchy_only = self.options.hierarchy_option() != 0;
        let structural = kind.is_container() || kind == ObjectKind::Instance;
        if hierarchy_only && !structural {
            return;
        }
        if !self.options.admits(kind, solid, visible) {
            // A rejected object is never consumed and is released as a finished one.
            if !self.top_level_kept(id) {
                self.release(id, false);
            }
            return;
        }
        let world_here = match &node.data {
            AtfData::Instance { transform, .. } => mul(&world, transform),
            _ => world,
        };
        let ctx = ConsumeContext {
            node: id,
            instance_path: instances.clone(),
            container_path: containers.clone(),
            world: world_here,
            visible,
        };
        self.consumed.push((id, kind));
        let ret = self.consumer.consume(self.universe, &ctx, self.events);
        if !node.attributes.is_empty() {
            self.consumer
                .consume_attributes(&node.name, &node.attributes);
        }
        if ends_container(kind) || id == self.universe.root() {
            self.consumer
                .end_container(self.universe, &ctx, self.events);
        }
        match ret {
            ConsumptionReturn::Abort => {
                self.aborted = true;
                return;
            }
            ConsumptionReturn::Keep => {}
            ConsumptionReturn::Release | ConsumptionReturn::ReleaseSubtree => {
                if !self.top_level_kept(id) {
                    self.release(id, ret == ConsumptionReturn::ReleaseSubtree);
                }
            }
        }
        match &node.data {
            AtfData::Instance { target, .. } => {
                if instances.contains(&id) {
                    self.events
                        .object(Severity::Error, Some(id), "instance cycle cut");
                    return;
                }
                instances.push(id);
                self.visit(*target, world_here, visible, instances, containers);
                instances.pop();
            }
            data if kind.is_container() => {
                containers.push(id);
                for &c in data.children() {
                    self.visit(c, world_here, visible, instances, containers);
                }
                containers.pop();
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::model::{AtfMesh, AtfNode};
    use crate::units::AtfUnit;
    use cw_math::Point3;

    struct Fixed(Universe);
    impl Producer for Fixed {
        fn load_universe(&mut self, _e: &mut EventManager) -> Result<Universe> {
            Ok(self.0.clone())
        }
    }

    #[derive(Default)]
    struct Log {
        calls: Vec<String>,
        accepted: usize,
    }
    impl Consumer for Log {
        fn supported_extensions(&self) -> ExtensionIdSet {
            ["X"].into_iter().collect()
        }
        fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
            self.calls.push("begin".into());
            Ok(())
        }
        fn consume(
            &mut self,
            u: &Universe,
            c: &ConsumeContext,
            _e: &mut EventManager,
        ) -> ConsumptionReturn {
            self.calls.push(format!("consume {}", u.node(c.node).name));
            ConsumptionReturn::Release
        }
        fn end_container(&mut self, u: &Universe, c: &ConsumeContext, _e: &mut EventManager) {
            self.calls.push(format!("end {}", u.node(c.node).name));
        }
        fn consume_attributes(&mut self, name: &str, a: &[(String, String)]) {
            self.calls.push(format!("attrs {name} {}", a.len()));
        }
        fn end_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
            self.calls.push("endprocess".into());
            Ok(())
        }
    }

    struct Starter(Universe, usize);
    impl Producer for Starter {
        fn startup(&mut self, accepted: &ExtensionIdSet) -> Result<()> {
            self.1 = accepted.len();
            Ok(())
        }
        fn load_universe(&mut self, _e: &mut EventManager) -> Result<Universe> {
            Ok(self.0.clone())
        }
    }

    fn sample() -> Universe {
        let mut u = Universe::new("root", Some(AtfUnit::Centimeter), true);
        let part = u.add(AtfNode::new(
            "part",
            AtfData::Part {
                children: Vec::new(),
            },
        ));
        let mut mesh = AtfNode::new("mesh", AtfData::PolygonMesh(AtfMesh::default()));
        mesh.attributes.push(("k".into(), "v".into()));
        u.add_child(part, mesh);
        let mut hidden = AtfNode::new("hidden", AtfData::Point(Point3::new(0.0, 0.0, 0.0)));
        hidden.visible = false;
        u.add_child(part, hidden);
        u.add_child(
            u.root(),
            AtfNode::new(
                "inst",
                AtfData::Instance {
                    target: part,
                    transform: Matrix4::IDENTITY,
                },
            ),
        );
        u
    }

    #[test]
    fn run_order_and_container_closing() {
        let mut p = Starter(sample(), 0);
        let mut c = Log::default();
        let mut opts = ProcessorOptions::default();
        opts.set_want_invisible(false);
        let mut proc =
            TranslationProcessor::new(HostProductInfo::new("caddywompus"), &mut p, &mut c, opts);
        assert!(proc.process());
        assert_eq!(proc.consumed().len(), 4);
        drop(proc);
        assert_eq!(p.1, 1, "the consumer's id set reaches the producer startup");
        c.accepted = p.1;
        assert_eq!(
            c.calls,
            [
                "begin",
                "consume root",
                "end root",
                "consume inst",
                "end inst",
                "consume part",
                "end part",
                "consume mesh",
                "attrs mesh 1",
                "endprocess"
            ]
        );
    }

    struct Returning(ConsumptionReturn);
    impl Consumer for Returning {
        fn consume(
            &mut self,
            _u: &Universe,
            _c: &ConsumeContext,
            _e: &mut EventManager,
        ) -> ConsumptionReturn {
            self.0
        }
        fn end_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
            Ok(())
        }
    }

    #[test]
    fn release_follows_the_return_value_and_sharing() {
        // root -> inst1 -> part, root -> inst2 -> part: the part is shared.
        let mut u = sample();
        let part = 1;
        u.add_child(
            u.root(),
            AtfNode::new(
                "inst2",
                AtfData::Instance {
                    target: part,
                    transform: Matrix4::IDENTITY,
                },
            ),
        );
        let run = |ret| {
            let mut p = Fixed(u.clone());
            let mut c = Returning(ret);
            let mut opts = ProcessorOptions::default();
            opts.set_want_invisible(true);
            let mut proc =
                TranslationProcessor::new(HostProductInfo::new("h"), &mut p, &mut c, opts);
            let ok = proc.process();
            (ok, proc.released().to_vec(), proc.consumed().len())
        };
        // Keep: nothing released; the traversal is the same for every value.
        let (ok, rel, n) = run(ConsumptionReturn::Keep);
        assert!(ok && rel.is_empty());
        // Release: the shared part survives its instances; it goes when it is consumed.
        let (_, rel, n1) = run(ConsumptionReturn::Release);
        assert_eq!(n1, n);
        let first_part = rel.iter().position(|&x| x == part).unwrap();
        let insts: Vec<usize> = rel.iter().take(first_part).copied().collect();
        assert!(!insts.is_empty());
        // Release of the subtree takes the shared part with the first instance.
        let (_, rel, n2) = run(ConsumptionReturn::ReleaseSubtree);
        assert_eq!(n2, n);
        assert_eq!(rel[1], part);
        // No value aborts the run.
        assert!(!run(ConsumptionReturn::Abort).0);
    }

    #[test]
    fn invisible_objects_pass_with_the_invisible_flags() {
        let mut p = Fixed(sample());
        let mut c = Log::default();
        let mut opts = ProcessorOptions::default();
        opts.set_want_invisible(true);
        let mut listener = EventHistoryListener::new(Severity::Warning);
        let mut proc = TranslationProcessor::new(HostProductInfo::new("h"), &mut p, &mut c, opts);
        proc.add_translation_event_listener(&mut listener);
        proc.disable_multi_thread(true);
        assert!(!proc.multi_thread());
        assert!(proc.process());
        drop(proc);
        assert!(c.calls.iter().any(|s| s == "consume hidden"));
        assert_eq!(listener.events_count(), 0);
    }

    #[test]
    fn hierarchy_only_skips_geometry() {
        let mut p = Fixed(sample());
        let mut c = Log::default();
        let mut opts = ProcessorOptions::default();
        opts.set_hierarchy_option(1);
        let mut proc = TranslationProcessor::new(HostProductInfo::new("h"), &mut p, &mut c, opts);
        assert!(proc.process());
        drop(proc);
        assert!(!c.calls.iter().any(|s| s == "consume mesh"));
    }

    struct Failing;
    impl Producer for Failing {
        fn load_universe(&mut self, _e: &mut EventManager) -> Result<Universe> {
            Err(crate::error::TranslatorError::parse("bad file"))
        }
    }

    #[test]
    fn producer_failure_fails_the_run_and_reaches_the_listener() {
        let mut p = Failing;
        let mut c = Log::default();
        let mut listener = EventHistoryListener::default();
        let mut proc = TranslationProcessor::new(
            HostProductInfo::new("h"),
            &mut p,
            &mut c,
            ProcessorOptions::default(),
        );
        proc.add_translation_event_listener(&mut listener);
        assert!(!proc.process());
        drop(proc);
        assert!(c.calls.is_empty());
        assert_eq!(listener.events_count(), 1);
        assert_eq!(listener.event_at(0).unwrap().severity, Severity::Fatal);
    }
}
