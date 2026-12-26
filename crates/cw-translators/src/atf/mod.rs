//! The translation pipeline (translators-and-derivatives.md §2): the neutral model, the
//! filter and processor options, the processor with its producer and consumer contracts,
//! events, the shared settings objects and the extension-data mechanism.

pub mod extension;
pub mod filter;
pub mod materialx;
pub mod model;
pub mod processor;
pub mod settings;

pub use extension::{ExtensionData, ExtensionDataContent, ExtensionIdSet};
pub use filter::{FilterOptions, ProcessorOptions};
pub use model::{
    AtfData, AtfFile, AtfMesh, AtfNode, Camera, FileProperties, Light, LightKind, Material, NodeId,
    ObjectKind, Occurrence, RenderStyle, Rgba, Universe,
};
pub use processor::{
    AtfEvent, ConsumeContext, Consumer, ConsumerWorkdata, ConsumptionReturn, EventHistoryListener,
    EventKind, EventManager, HostProductInfo, Producer, ProducerWorkdata, Severity,
    TranslationProcessor,
};
pub use settings::{FlattenSettings, TessellationSettings, UnitScaleSettings};
