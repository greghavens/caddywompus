//! The application-wide CAM manager (`CAMManager`) and its library manager
//! (`CAMLibraryManager`).
//!
//! `CamManager::get` returns the same object for the whole application while the CAM module
//! is loaded ([`CamManager::install`]) and `None` before. The manager knows the user data
//! folder, the shipped data folder and the post engine, and from them builds the libraries:
//!
//! | Library | `user://` (user data) | `system://` (shipped data) |
//! |---|---|---|
//! | machines | `machines` | `machines` |
//! | tool libraries | `libraries` (`toollibraryroot://`) | `libraries` (`systemlibraryroot://`) |
//! | templates | `templates` | `templates` |
//! | print settings | `printsettings` | `printsettings` |
//! | posts | `posts` | `Posts` |
//! | stock materials | `stockmaterials` | `stockmaterials` |
//!
//! Network machines live in `network/machines` of the user data folder, network print settings
//! in `network/printSettings`, and linked folders in `linked`.

use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;

use super::folder::{FolderLibrary, LibraryKind, LibraryRoots};
use super::post_library::{PostInterrogator, PostLibrary};
use super::tool_libraries::{ToolLibraries, ToolLibraryRoots};
use super::{MachineLibrary, PrintSettingUrlLibrary, StockMaterialLibrary, TemplateLibrary};

/// Where the CAM data lives.
#[derive(Clone, Debug)]
pub struct CamPaths {
    /// The user data folder (writable).
    pub user_data: PathBuf,
    /// The shipped data folder.
    pub system_data: PathBuf,
    /// The post engine executable.
    pub post_engine: PathBuf,
    /// Whether deposition tooling is enabled.
    pub deposition_enabled: bool,
}

impl CamPaths {
    /// The folders from the environment: `CADDYWOMPUS_CAM_USER_DATA` (default
    /// `$XDG_DATA_HOME/caddywompus/cam`, then `$HOME/.local/share/caddywompus/cam`),
    /// `CADDYWOMPUS_CAM_SYSTEM_DATA` (default the crate's `data` folder) and
    /// `CADDYWOMPUS_POST_ENGINE` (default `cw-post` next to the running program).
    #[must_use]
    pub fn from_env() -> CamPaths {
        let env = |k: &str| {
            std::env::var_os(k)
                .filter(|v| !v.is_empty())
                .map(PathBuf::from)
        };
        let user_data = env("CADDYWOMPUS_CAM_USER_DATA").unwrap_or_else(|| {
            env("XDG_DATA_HOME")
                .or_else(|| env("HOME").map(|h| h.join(".local").join("share")))
                .unwrap_or_default()
                .join("caddywompus")
                .join("cam")
        });
        let system_data = env("CADDYWOMPUS_CAM_SYSTEM_DATA")
            .unwrap_or_else(|| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("data"));
        let post_engine = env("CADDYWOMPUS_POST_ENGINE").unwrap_or_else(|| {
            std::env::current_exe()
                .ok()
                .and_then(|p| p.parent().map(|d| d.join("cw-post")))
                .unwrap_or_else(|| PathBuf::from("cw-post"))
        });
        CamPaths {
            user_data,
            system_data,
            post_engine,
            deposition_enabled: false,
        }
    }

    /// `networkMachineFolder`.
    #[must_use]
    pub fn network_machine_folder(&self) -> PathBuf {
        self.user_data.join("network").join("machines")
    }

    fn roots(&self, user: &str, system: &str) -> LibraryRoots {
        LibraryRoots {
            user: Some(self.user_data.join(user)),
            system: Some(self.system_data.join(system)),
            network: None,
            linked: Some(self.user_data.join("linked").join(user)),
        }
    }
}

/// The library manager (`CAMLibraryManager`).
#[derive(Debug)]
pub struct CamLibraryManager {
    /// The folders the libraries were built over.
    pub paths: CamPaths,
    /// `machineLibrary`.
    pub machine_library: MachineLibrary,
    /// `toolLibraries`.
    pub tool_libraries: ToolLibraries,
    /// `templateLibrary`.
    pub template_library: TemplateLibrary,
    /// `printSettingLibrary`.
    pub print_setting_library: PrintSettingUrlLibrary,
    /// `postLibrary`.
    pub post_library: PostLibrary,
    /// `stockMaterialLibrary`.
    pub stock_material_library: StockMaterialLibrary,
}

impl CamLibraryManager {
    /// The libraries over `paths`.
    #[must_use]
    pub fn new(paths: CamPaths, interrogator: Box<dyn PostInterrogator>) -> Self {
        let mut machine_roots = paths.roots("machines", "machines");
        machine_roots.network = Some(paths.network_machine_folder());
        let print_roots = paths.roots("printsettings", "printsettings");
        CamLibraryManager {
            machine_library: MachineLibrary {
                folders: FolderLibrary::new(LibraryKind::Machine, machine_roots),
            },
            tool_libraries: ToolLibraries::new(ToolLibraryRoots {
                user: Some(paths.user_data.join("libraries")),
                system: Some(paths.system_data.join("libraries")),
                deposition_enabled: paths.deposition_enabled,
            }),
            template_library: TemplateLibrary {
                folders: FolderLibrary::new(
                    LibraryKind::Template,
                    paths.roots("templates", "templates"),
                ),
            },
            print_setting_library: PrintSettingUrlLibrary {
                folders: FolderLibrary::new(LibraryKind::PrintSetting, print_roots),
            },
            post_library: PostLibrary::new(
                FolderLibrary::new(LibraryKind::Post, paths.roots("posts", "Posts")),
                interrogator,
            ),
            stock_material_library: StockMaterialLibrary {
                folders: FolderLibrary::new(
                    LibraryKind::StockMaterial,
                    paths.roots("stockmaterials", "stockmaterials"),
                ),
            },
            paths,
        }
    }

    /// `networkMachineFolder` (absolute path).
    #[must_use]
    pub fn network_machine_folder(&self) -> PathBuf {
        self.paths.network_machine_folder()
    }

    /// The folder behaviour of one library kind (tool libraries have their own rules and are
    /// not included).
    #[must_use]
    pub fn folders(&self, kind: LibraryKind) -> Option<&FolderLibrary> {
        match kind {
            LibraryKind::Machine => Some(&self.machine_library.folders),
            LibraryKind::Template => Some(&self.template_library.folders),
            LibraryKind::PrintSetting => Some(&self.print_setting_library.folders),
            LibraryKind::Post => Some(&self.post_library.folders),
            LibraryKind::StockMaterial => Some(&self.stock_material_library.folders),
            LibraryKind::Tool => None,
        }
    }
}

/// The CAM manager (`CAMManager`).
#[derive(Debug)]
pub struct CamManager {
    paths: CamPaths,
    library_manager: CamLibraryManager,
}

thread_local! {
    static MANAGER: RefCell<Option<Rc<CamManager>>> = const { RefCell::new(None) };
}

impl CamManager {
    /// Loads the CAM module: installs the application-wide manager (replacing any earlier
    /// one) and returns it.
    pub fn install(paths: CamPaths, interrogator: Box<dyn PostInterrogator>) -> Rc<CamManager> {
        let m = Rc::new(CamManager {
            library_manager: CamLibraryManager::new(paths.clone(), interrogator),
            paths,
        });
        MANAGER.with(|g| *g.borrow_mut() = Some(m.clone()));
        m
    }

    /// Unloads the CAM module.
    pub fn uninstall() {
        MANAGER.with(|g| *g.borrow_mut() = None);
    }

    /// `get`: the manager, `None` while the CAM module is not loaded.
    #[must_use]
    pub fn get() -> Option<Rc<CamManager>> {
        MANAGER.with(|g| g.borrow().clone())
    }

    /// `libraryManager`.
    #[must_use]
    pub fn library_manager(&self) -> &CamLibraryManager {
        &self.library_manager
    }

    /// `postEnginePath`.
    #[must_use]
    pub fn post_engine_path(&self) -> PathBuf {
        self.paths.post_engine.clone()
    }

    /// The folders the manager was built over.
    #[must_use]
    pub fn paths(&self) -> &CamPaths {
        &self.paths
    }
}
