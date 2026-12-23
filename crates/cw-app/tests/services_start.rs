//! The services start the script manager with the embedded Python host: a Python add-in
//! that runs on start-up runs when the services start and stops when they are dropped.

use cw_app::services::{ServiceFolders, Services};

#[test]
fn a_python_addin_runs_on_startup_and_stops_on_shutdown() {
    let dir = tempfile::tempdir().unwrap();
    let folders = ServiceFolders {
        install: dir.path().join("install"),
        data: dir.path().join("data"),
        config: dir.path().join("config"),
    };
    let addin = folders.data.join("API").join("AddIns").join("Hello");
    std::fs::create_dir_all(&addin).unwrap();
    let marker = dir.path().join("marker.txt");
    let marker_text = marker.to_string_lossy().replace('\\', "/");
    std::fs::write(
        addin.join("Hello.py"),
        format!(
            "import cw.core\n\
             def run(context):\n    open(r'{marker_text}', 'a').write('run ' + str(context['IsApplicationStartup']) + '\\n')\n\
             def stop(context):\n    open(r'{marker_text}', 'a').write('stop ' + str(context['IsApplicationClosing']) + '\\n')\n"
        ),
    )
    .unwrap();
    std::fs::write(
        addin.join("Hello.manifest"),
        r#"{"product": "Fusion", "type": "addin", "runOnStartup": true, "supportedOS": "windows|mac|linux"}"#,
    )
    .unwrap();

    let services = Services::start(
        folders.clone(),
        &["--enableMCPServerOption".to_owned(), "0".to_owned()],
        None,
    );
    assert!(services.python.is_ok(), "{:?}", services.python);
    assert_eq!(std::fs::read_to_string(&marker).unwrap(), "run True\n");
    drop(services);
    assert_eq!(
        std::fs::read_to_string(&marker).unwrap(),
        "run True\nstop True\n"
    );
    let log = std::fs::read_to_string(folders.data.join("logs").join("caddywompus.log")).unwrap();
    assert!(log.contains("compute backend: cpu"), "{log}");
    assert!(log.contains("1 programs ran on start-up"), "{log}");
}
