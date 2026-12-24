//! The published views of the library index: the only relations a query may
//! read.

/// A published view: its name, the relations it reads and its columns as
/// `(column, expression)` pairs in column order.
#[derive(Debug)]
pub struct PublishedView {
    /// View name.
    pub name: &'static str,
    /// The `FROM` part; `None` for `design_libraries_v1`, which is a table.
    pub from: Option<&'static str>,
    /// Columns in order.
    pub columns: &'static [(&'static str, &'static str)],
}

const LIBTYPE_NAME: &str = "CASE l.libtype WHEN 'ltLocalPath' THEN 'local' WHEN 'ltOnlineId' THEN 'managed' ELSE 'hub' END";
const PRIORITY: &str = "CASE l.libtype WHEN 'ltWipId' THEN 0 WHEN 'ltOnlineId' THEN CASE WHEN COALESCE(l.publiclibrary, 0) = 1 THEN 1 ELSE 2 END ELSE 3 END";
const COMPONENT_REF: &str = "lsref('c', l.libtype, CASE l.libtype WHEN 'ltLocalPath' THEN l.path ELSE l.urn END, ds.name, COALESCE(d.variantname, ''), COALESCE(t.technology, ''))";
const PACKAGE_REF: &str =
    "lsref('p', l.libtype, CASE l.libtype WHEN 'ltLocalPath' THEN l.path ELSE l.urn END, p.name)";

/// The published views in their fixed order.
pub const VIEWS: [PublishedView; 5] = [
    PublishedView {
        name: "libraries_v1",
        from: Some(
            "main.Libraries l LEFT JOIN main.ManagedFolders f ON f.folderid = l.managedfolderid",
        ),
        columns: &[
            ("library_id", "l.id"),
            ("name", "l.name"),
            ("description", "COALESCE(l.description, '')"),
            ("type", LIBTYPE_NAME),
            ("urn", "l.urn"),
            ("path", "l.path"),
            ("folder", "f.name"),
            ("is_active", "COALESCE(l.isused, 0)"),
            ("is_public", "COALESCE(l.publiclibrary, 0)"),
            ("priority", PRIORITY),
            ("update_available", "COALESCE(l.updateavailable, 0)"),
        ],
    },
    PublishedView {
        name: "components_v1",
        from: Some(
            "main.DeviceSets ds JOIN main.Libraries l ON l.id = ds.library JOIN main.Devices d ON d.deviceset = ds.id LEFT JOIN main.Technologies t ON t.device = d.id LEFT JOIN main.Packages p ON p.id = d.package LEFT JOIN main.DevicePackages dp ON dp.deviceid = d.id",
        ),
        columns: &[
            ("ref", COMPONENT_REF),
            ("component", "ds.name"),
            ("description", "COALESCE(ds.description, '')"),
            ("device", "COALESCE(d.variantname, '')"),
            ("technology", "COALESCE(t.technology, '')"),
            ("technology_full_name", "COALESCE(t.fullname, '')"),
            ("technology_id", "t.id"),
            ("package", "p.name"),
            ("package_id", "p.id"),
            (
                "package_ref",
                "CASE WHEN p.id IS NULL THEN NULL ELSE lsref('p', l.libtype, CASE l.libtype WHEN 'ltLocalPath' THEN l.path ELSE l.urn END, p.name) END",
            ),
            ("has_pads", "COALESCE(p.haspads, 0)"),
            ("has_smds", "COALESCE(p.hasSmds, 0)"),
            (
                "has_3d_model",
                "CASE WHEN dp.deviceid IS NULL THEN 0 ELSE 1 END",
            ),
            ("is_generic", "COALESCE(ds.uservalue, 0)"),
            ("library_id", "l.id"),
            ("library", "l.name"),
            ("library_type", LIBTYPE_NAME),
            ("library_priority", PRIORITY),
            ("library_is_active", "COALESCE(l.isused, 0)"),
        ],
    },
    PublishedView {
        name: "attributes_v1",
        from: Some(
            "main.DeviceAttributes a JOIN main.Technologies t ON t.id = a.technology JOIN main.Devices d ON d.id = t.device JOIN main.DeviceSets ds ON ds.id = d.deviceset JOIN main.Libraries l ON l.id = ds.library",
        ),
        columns: &[
            ("ref", COMPONENT_REF),
            ("technology_id", "t.id"),
            ("name", "a.name"),
            ("value", "a.value"),
            ("value_num", "value_num(a.value)"),
            ("value_unit", "value_unit(a.value)"),
        ],
    },
    PublishedView {
        name: "packages_v1",
        from: Some("main.Packages p JOIN main.Libraries l ON l.id = p.library"),
        columns: &[
            ("package_ref", PACKAGE_REF),
            ("package_id", "p.id"),
            ("package", "p.name"),
            ("description", "COALESCE(p.description, '')"),
            ("has_pads", "COALESCE(p.haspads, 0)"),
            ("has_smds", "COALESCE(p.hasSmds, 0)"),
            (
                "has_3d_model",
                "EXISTS (SELECT 1 FROM main.PackagesInstances pi WHERE pi.packageid = p.id)",
            ),
            ("library_id", "l.id"),
            ("library", "l.name"),
            ("library_type", LIBTYPE_NAME),
            ("library_priority", PRIORITY),
            ("library_is_active", "COALESCE(l.isused, 0)"),
        ],
    },
    PublishedView {
        name: "design_libraries_v1",
        from: None,
        columns: &[("library_id", ""), ("name", ""), ("type", "")],
    },
];

/// The view names as listed in messages.
pub const VIEW_LIST: &str =
    "libraries_v1, components_v1, attributes_v1, packages_v1, design_libraries_v1";

/// Whether `name` is a published view (ASCII case-insensitive).
pub fn is_published(name: &str) -> bool {
    VIEWS.iter().any(|v| v.name.eq_ignore_ascii_case(name))
}

/// What limits the libraries the views show.
#[derive(Clone, Debug, Default)]
pub struct ViewScope {
    /// Also show managed libraries that are not downloaded.
    pub include_not_downloaded: bool,
    /// The signed-in team hub; empty when there is none.
    pub team_hub: String,
    /// The signed-in region; empty when there is none.
    pub region: String,
}

fn quote(s: &str) -> String {
    format!("'{}'", s.replace('\'', "''"))
}

/// The library filter every view applies.
pub fn library_filter(scope: &ViewScope) -> String {
    let mut w = String::from("l.isexample = 0");
    if !scope.include_not_downloaded {
        w.push_str(" AND (l.downloaded = 1 OR l.libtype = 'ltLocalPath')");
    }
    if !scope.team_hub.is_empty() {
        w.push_str(&format!(
            " AND (l.teamhubid = {} OR COALESCE(l.teamhubid, '') = '')",
            quote(&scope.team_hub)
        ));
    }
    if !scope.region.is_empty() {
        w.push_str(&format!(
            " AND (l.libtype != 'ltOnlineId' OR COALESCE(l.region, '') = '' OR l.region = {} COLLATE NOCASE)",
            quote(&scope.region)
        ));
    }
    w
}

/// The libraries a design uses: URNs of managed libraries and names of local
/// ones.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DesignLibraries {
    /// Library URNs and names, as the design records them.
    pub keys: Vec<String>,
}

/// The statements that create the views (temporary, per connection) and the
/// design-library table.
pub fn view_statements(scope: &ViewScope, design: Option<&DesignLibraries>) -> Vec<String> {
    let filter = library_filter(scope);
    let mut out = Vec::new();
    for v in &VIEWS {
        let Some(from) = v.from else { continue };
        let cols: Vec<String> = v
            .columns
            .iter()
            .map(|(c, e)| format!("{e} AS {c}"))
            .collect();
        out.push(format!(
            "CREATE TEMP VIEW {} AS SELECT {} FROM {} WHERE {}",
            v.name,
            cols.join(", "),
            from,
            filter
        ));
    }
    let keys: Vec<String> = design
        .map(|d| d.keys.iter().map(|k| quote(k)).collect())
        .unwrap_or_default();
    let cond = if keys.is_empty() {
        "0".to_string()
    } else {
        let list = keys.join(", ");
        format!("urn IN ({list}) OR (type = 'local' AND name COLLATE NOCASE IN ({list}))")
    };
    out.push(format!(
        "CREATE TEMP TABLE design_libraries_v1 AS SELECT library_id, name, type FROM libraries_v1 WHERE {cond}"
    ));
    out
}

/// The statements that create empty tables with the views' names and columns,
/// used to check a query before it runs against the index.
pub fn check_statements() -> Vec<String> {
    VIEWS
        .iter()
        .map(|v| {
            let cols: Vec<&str> = v.columns.iter().map(|(c, _)| *c).collect();
            format!("CREATE TEMP TABLE {}({})", v.name, cols.join(", "))
        })
        .collect()
}
