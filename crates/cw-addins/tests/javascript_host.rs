//! JavaScript programs run in the shared V8 isolate against the class table.

use std::cell::RefCell;
use std::collections::HashMap;
use std::path::Path;
use std::rc::Rc;

use cw_addins::api::Scripts;
use cw_addins::core_api::{HostSession, core_schema, install_session};
use cw_addins::dispatch::install_schema;
use cw_addins::enums::HostType;
use cw_addins::hosts::ModuleLoader;
use cw_addins::javascript::{self, JavaScriptLoader};
use cw_addins::manager::{ScriptManager, SharedManager};
use cw_addins::manifest::ReaderSettings;
use cw_addins::paths::HostPaths;

fn write_program(
    root: &Path,
    name: &str,
    kind: &str,
    files: &[(&str, &str)],
) -> std::path::PathBuf {
    let folder = root.join(name);
    std::fs::create_dir_all(&folder).unwrap();
    for (file, source) in files {
        std::fs::write(folder.join(file), source).unwrap();
    }
    std::fs::write(
        folder.join(format!("{name}.manifest")),
        format!(r#"{{"product": "Fusion", "type": "{kind}", "supportedOS": "windows|mac"}}"#),
    )
    .unwrap();
    folder
}

#[test]
fn javascript_programs_run_against_the_class_table() {
    let dir = tempfile::tempdir().unwrap();
    let paths = HostPaths::under(dir.path());
    let mut loaders: HashMap<HostType, Rc<dyn ModuleLoader>> = HashMap::new();
    loaders.insert(HostType::TypeScript, Rc::new(JavaScriptLoader));
    let manager: SharedManager = Rc::new(RefCell::new(ScriptManager::new(
        paths,
        ReaderSettings::default(),
        loaders,
    )));
    install_schema(core_schema());
    let session = HostSession::new(Rc::clone(&manager), "1.0.0");
    #[allow(clippy::arc_with_non_send_sync)]
    let document = std::sync::Arc::new(std::sync::Mutex::new(cw_design::Document::new(
        cw_design::Design::new_parametric(),
    )));
    *session.document.borrow_mut() = Some(document.clone());
    install_session(session);
    let lines = Rc::new(RefCell::new(Vec::<String>::new()));
    let sink = Rc::clone(&lines);
    javascript::set_report(Some(Rc::new(move |text: &str| {
        sink.borrow_mut().push(text.to_owned())
    })));

    let programs = dir.path().join("linked");
    let probe = write_program(
        &programs,
        "Probe",
        "script",
        &[
            (
                "Probe.ts",
                r#"
import { core, cw as named } from '@cw/fusion';
import cwDefault from '@cw/fusion';
import { twice } from 'helpers/util.js';
const record: Record<string, any> = {};
record.awaited = await new Promise(resolve => setTimeout(resolve, 2, 'ready'));
function attempt(f) {
    try { return ['ok', String(f())]; } catch (e) { return [e.constructor.name, e.message]; }
}
export function run(context) {
    const app = core.Application.get();
    const design = cw.fusion.Design.cast(app.activeProduct);
    const width = design.userParameters.add('width',core.ValueInput.createByString('5 mm'),'mm','part');
    width.expression = '12 mm';
    record.design = [design.objectType, design.allComponents.count, design.rootComponent.bRepBodies.count,
        design.timeline.markerPosition,design.allParameters.itemByName('width').value,design.userParameters.item(0).comment];
    const attrs = design.rootComponent.attributes;
    const attribute = attrs.add('impact','sample','old');
    attribute.value = 'new';
    record.attrs = [attrs.count,attrs.itemByName('impact','sample').value,design.findAttributes('impact','sample')[0].name,attribute.deleteMe(),attrs.count];
    const matrix = core.Matrix3D.create();
    matrix.translation = core.Vector3D.create(1, 2, 3);
    const parent = design.rootComponent.occurrences.addNewComponent(matrix);
    matrix.translation = core.Vector3D.create(4, 5, 6);
    const child = parent.component.occurrences.addNewComponent(matrix);
    const proxy = parent.childOccurrences.item(0);
    const point = core.Point3D.create();
    point.transformBy(proxy.transform2);
    record.placement = [point.x, point.y, point.z, proxy.nativeObject.transform2.translation.x, design.rootComponent.allOccurrences.count];
    const manager = cw.fusion.TemporaryBRepManager.get();
    const bounds = core.OrientedBoundingBox3D.create(core.Point3D.create(),core.Vector3D.create(1,0,0),core.Vector3D.create(0,1,0),4,4,4);
    const block = manager.createBox(bounds);
    bounds.length = 2;
    bounds.width = 2;
    bounds.height = 2;
    const tool = manager.createBox(bounds);
    manager.booleanOperation(block,tool,cw.fusion.BooleanTypes.DifferenceBooleanType);
    const moved = manager.copy(block);
    manager.transform(moved,matrix);
    record.volume = [block.volume,tool.volume,moved.boundingBox.maxPoint.z,block.boundingBox.maxPoint.z];
    const root = design.rootComponent;
    const sketch = root.sketches.add(root.xYConstructionPlane);
    const lines = sketch.sketchCurves.sketchLines;
    lines.addTwoPointRectangle(core.Point3D.create(),core.Point3D.create(2,3,0));
    const extrude = root.features.extrudeFeatures.addSimple(sketch.profiles.item(0),core.ValueInput.createByString('40 mm'),cw.fusion.FeatureOperations.NewBodyFeatureOperation);
    record.solid = [lines.count,sketch.profiles.count,extrude.bodies.count,extrude.bodies.item(0).volume];
    const sim=cw.sim.Simulations.get(app.activeDocument);
    const us=sim.simulationUnitsManager;
    if (us.getForceUnitString(cw.sim.ForceUnits.NewtonForceUnit)!=="N" || Math.abs(us.convert(25.4,"mm","in")-1)>1e-6) throw Error("simulation unit conversion");
    const sm=sim.simulationModels.item(0);
    const stress=sm.studies.add(cw.sim.StudyTypes.LinearStaticStressStudyType,"Beam");
    const meshSetup=stress.settings;
    meshSetup.meshSettings.elementSizeDeterminationType=2;
    meshSetup.meshSettings.absoluteElementSize=0.5;
    stress.settings=meshSetup;
    const fixtures=stress.loadCases.item(0).constraints;
    const input=fixtures.createFixedConstraintInput([extrude.bodies.item(0).faces.item(0)]);
    const fixture=fixtures.add(input);
    fixture.name="Support";
    if (fixtures.count!==1 || fixtures.item(0).name!=="Support" || sim.studies.count!==1) throw Error("study definition");
    if (!stress.deleteMe() || fixture.isValid) throw Error("dangling fixture");
    const cam = cw.cam.CAM.cast(app.activeDocument.products.itemByProductType('CAMProductType'));
    const config = cam.setups.createInput(cw.cam.OperationTypes.MillingOperation);
    config.models = [root];
    const setup = cam.setups.add(config);
    const inputOp=setup.operations.createInput('face');
    inputOp.parameters.itemByName('stepover').expression='2.5 mm';
    inputOp.generationMode=cw.cam.AutomaticGenerationModes.ForceGeneration;
    const pass=setup.operations.add(inputOp);
    const widthParam=pass.parameters.itemByName('stepover');
    if (!pass.isToolpathValid || Math.abs(widthParam.value.value-0.25)>1e-9) throw new Error('operation input');
    widthParam.value.value=0.3;
    if (pass.isToolpathValid) throw new Error('old path is still valid');
    const future = cam.generateToolpath(pass);
    if (!future.isGenerationCompleted || future.numberOfOperations!==1 || !pass.isToolpathValid ||
        !cam.clearToolpath(pass) || pass.hasToolpath || !pass.deleteMe() || pass.isValid) {
        throw new Error('machining product');
    }
    const planes = root.constructionPlanes;
    const planeInput = planes.createInput();
    planeInput.setByOffset(root.xYConstructionPlane, core.ValueInput.createByReal(3));
    const upper = root.sketches.add(planes.add(planeInput));
    upper.sketchCurves.sketchLines.addTwoPointRectangle(core.Point3D.create(),core.Point3D.create(2,3,0));
    const lofts = root.features.loftFeatures;
    const spec = lofts.createInput(cw.fusion.FeatureOperations.JoinFeatureOperation);
    spec.operation = cw.fusion.FeatureOperations.NewBodyFeatureOperation;
    const sections = spec.loftSections;
    sections.add(sketch.profiles.item(0));
    const marker = design.timeline.markerPosition;
    const failed = attempt(() => lofts.add(spec));
    record.rejectedSection = [lofts.count, design.timeline.markerPosition === marker];
    sections.add(upper.profiles.item(0));
    const loft = lofts.add(spec);
    record.loft = [lofts.count, spec.operation, sections.count, loft.bodies.count, loft.bodies.item(0).volume];
    parent.activate();
    const inside = parent.component;
    const drawing = inside.sketches.add(inside.xYConstructionPlane);
    const circle = drawing.sketchCurves.sketchCircles.addByCenterRadius(core.Point3D.create(),1);
    circle.isConstruction = true;
    record.inside = [design.activeOccurrence.isActive,inside.sketches.count,root.sketches.count,drawing.profiles.count];
    circle.isConstruction = false;
    record.inside.push(drawing.profiles.count);
    design.activateRootComponent();
    record.objectType = app.objectType;
    record.sameDefault = cwDefault === cw && named === cw;
    record.classType = core.ObjectCollection.classType();
    record.ctor = attempt(() => new core.ObjectCollection());
    const oc = core.ObjectCollection.create();
    record.add = oc.add(app);
    record.count = oc.count;
    record.iterated = [...oc].length;
    record.same = oc.item(0).equals(app);
    record.cast = core.Scripts.cast(app) === null;
    record.badArg = attempt(() => oc.add(1));
    const url = new URL('../a?x=1&x=2', 'https://EXAMPLE.org:443/base/child');
    const params = url.searchParams;
    record.repeated = params.getAll('x');
    params.set('x', 'a b');
    params.append('code', '+');
    url.hash = 'fragment';
    record.url = url.href;
    url.search = '?q=%C2%B5';
    record.live = params.get('q');
    const encoder = new TextEncoder();
    const bytes = encoder.encode('π🌍');
    const decoder = new TextDecoder();
    record.streaming = [decoder.decode(bytes.subarray(0,4), {stream:true}),decoder.decode(bytes.subarray(4))];
    record.fatal = attempt(() => new TextDecoder('utf8',{fatal:true}).decode(new Uint8Array([255])));
    record.bom = new TextDecoder().decode(new Uint8Array([239,187,191,120]));
    record.legacy = new TextDecoder('windows-1252').decode(new Uint8Array([128]));
    record.twice = twice(21);
    record.enum = core.ProgrammingLanguages.TypeScriptProgrammingLanguage;
    record.autoBefore = cw.autoTerminate;
    record.autoBad = attempt(() => { cw.autoTerminate = 1; });
    record.btoa = cw.btoa('f', true);
    record.atob = cw.atob('Zm9v');
    record.globalAtob = attempt(() => atob('Zg'));
    record.process = [process.title, process.platform, process.versions.node];
    record.startup = context.IsApplicationStartup;
    const ev = app.registerCustomEvent('jsEvent');
    class Handler extends core.CustomEventHandler {
        notify(args) { cw.log('event ' + args.additionalInfo); }
    }
    globalThis.handler = new Handler();
    record.addHandler = ev.add(globalThis.handler);
    app.fireCustomEvent('jsEvent', 'payload');
    record.badTimer = attempt(() => setTimeout('invalid', 0));
    const gone = setTimeout(() => cw.log('timer canceled'), 0);
    clearInterval(gone);
    const interval = setInterval(() => {
        clearInterval(interval);
        cw.log('timer interval');
        setTimeout(() => cw.log('timer nested'), 0);
    }, -1);
    setTimeout(x => cw.log('timer ' + x), NaN, 'once');
    setTimeout(() => cw.log('timer late'), 60000);
    cw.result = JSON.stringify(record);
    cw.log(JSON.stringify(record));
    cw.autoTerminate = false;
}
"#,
            ),
            (
                "tsconfig.json",
                r#"{"compilerOptions":{"baseUrl":".","paths":{"helpers/*":["*"]}}}"#,
            ),
            (
                "util.ts",
                "export function twice(n: number): number { return n * 2; }\n",
            ),
        ],
    );
    let failing = write_program(
        &programs,
        "Failing",
        "script",
        &[(
            "Failing.ts",
            "interface Input {\n    name: string;\n}\nexport function run(context: Input) {\n    (null as any).x;\n}\n",
        )],
    );

    let scripts = Scripts::new(Rc::clone(&manager));
    let script = scripts
        .add_existing(Some(&probe.to_string_lossy()))
        .unwrap();
    assert!(
        ScriptManager::run_shared(&manager, script.entry()),
        "{:?}",
        manager.borrow().console().lines()
    );
    let timers = || {
        lines
            .borrow()
            .iter()
            .filter(|line| line.starts_with("timer "))
            .cloned()
            .collect::<Vec<_>>()
    };
    assert_eq!(
        javascript::next_timer_delay(&manager),
        Some(std::time::Duration::ZERO)
    );
    assert!(timers().is_empty());
    // Events fired with `fireCustomEvent` are delivered at the next idle turn.
    ScriptManager::process_idle_shared(&manager);
    assert_eq!(timers(), ["timer interval", "timer once"]);
    ScriptManager::process_idle_shared(&manager);
    assert_eq!(timers(), ["timer interval", "timer once", "timer nested"]);
    assert!(javascript::next_timer_delay(&manager).unwrap().as_secs() > 0);
    let record: serde_json::Value = serde_json::from_str(
        lines
            .borrow()
            .iter()
            .find(|line| line.starts_with('{'))
            .expect("the record was logged"),
    )
    .unwrap();
    assert_eq!(record["awaited"], "ready");
    assert_eq!(
        record["attrs"],
        serde_json::json!([1, "new", "sample", true, 0])
    );
    assert_eq!(record["inside"], serde_json::json!([true, 1, 2, 0, 1]));
    assert_eq!(record["rejectedSection"], serde_json::json!([0, true]));
    let loft: [f64; 5] = serde_json::from_value(record["loft"].clone()).unwrap();
    assert_eq!(&loft[..4], &[1., 3., 2., 1.]);
    assert!((loft[4] - 18.).abs() < 1e-6);
    let solid: [f64; 4] = serde_json::from_value(record["solid"].clone()).unwrap();
    assert_eq!(&solid[..3], &[4., 1., 1.]);
    assert!((solid[3] - 24.).abs() < 1e-6);
    let measured: [f64; 4] = serde_json::from_value(record["volume"].clone()).unwrap();
    for (v, want) in measured.into_iter().zip([56., 8., 8., 2.]) {
        assert!((v - want).abs() < 1e-6, "{measured:?}");
    }
    let coords: Vec<f64> = serde_json::from_value(record["placement"].clone()).unwrap();
    assert_eq!(coords, [5., 7., 9., 4., 2.]);
    let mut values = record["design"].as_array().unwrap().clone();
    assert!((values.remove(4).as_f64().unwrap() - 1.2).abs() < 1e-12);
    assert_eq!(
        serde_json::Value::Array(values),
        serde_json::json!(["cw::fusion::Design", 1, 0, 0, "part"])
    );
    {
        let guard = document.lock().unwrap();
        let d = guard.design();
        let bytes = cw_design::document::export_f3d_bytes(d).unwrap();
        let loaded = cw_design::document::import_f3d_bytes(&bytes).unwrap();
        let bodies = loaded.solid_bodies();
        assert_eq!(bodies.len(), 2);
        assert!((bodies[1].volume(1e-6).unwrap() - 18.).abs() < 1e-6);
        assert!((bodies[0].volume(1e-6).unwrap() - 24.).abs() < 1e-6);
        let param = d.user_parameter_by_name(Some("width")).unwrap().unwrap();
        assert!((d.parameter_value(param).unwrap() - 1.2).abs() < 1.0e-9);
    }

    assert_eq!(record["badTimer"][0], "TypeError");
    assert_eq!(record["objectType"], "cw::core::Application");
    assert_eq!(record["sameDefault"], true);
    assert_eq!(record["classType"], "cw::core::ObjectCollection");
    assert_eq!(record["ctor"][0], "TypeError");
    assert_eq!(record["add"], true);
    assert_eq!(record["count"], 1);
    assert_eq!(record["iterated"], 1);
    assert_eq!(record["same"], true);
    assert_eq!(record["cast"], true);
    assert_eq!(record["badArg"][0], "TypeError");
    assert_eq!(
        record["url"],
        "https://example.org/a?x=a+b&code=%2B#fragment"
    );
    assert_eq!(record["repeated"], serde_json::json!(["1", "2"]));
    assert_eq!(record["live"], "µ");
    assert_eq!(record["streaming"], serde_json::json!(["π", "🌍"]));
    assert_eq!(record["fatal"][0], "TypeError");
    assert_eq!(record["bom"], "x");
    assert_eq!(record["legacy"], "€");
    assert_eq!(record["twice"], 42);
    assert_eq!(record["autoBefore"], true);
    assert_eq!(record["autoBad"][0], "TypeError");
    assert_eq!(record["btoa"], "Zg");
    assert_eq!(record["atob"], "foo");
    assert_eq!(record["globalAtob"][0], "Error");
    assert_eq!(
        record["process"],
        serde_json::json!(["caddywompus TypeScript", "win32", "18.0.0"])
    );
    assert_eq!(record["startup"], false);
    assert_eq!(record["addHandler"], true);
    assert!(
        lines.borrow().iter().any(|line| line == "event payload"),
        "{:?}",
        lines.borrow()
    );
    assert!(manager.borrow().is_running(script.entry()));

    let files = write_program(
        &programs,
        "Files",
        "script",
        &[(
            "Files.ts",
            r#"
import fs from 'fs';
import {readFile, writeFile, rename, unlink, rmdir} from 'fs/promises';
export async function run(){
    const subtle = crypto.subtle;
    const hex = (buffer: ArrayBuffer) => Array.from(new Uint8Array(buffer), n=>n.toString(16).padStart(2,"0")).join("");
    const digest = await subtle.digest("SHA-256", new TextEncoder().encode("abc"));
    if (hex(digest)!=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad") throw Error("digest");
    const raw = new Uint8Array(18);
    const key = await subtle.importKey("raw",raw.subarray(1,17),"AES-GCM",true,["encrypt","decrypt"]);
    raw.fill(9);
    if (!(key instanceof CryptoKey) || hex(await subtle.exportKey("raw",key))!=="00".repeat(16)) throw Error("raw");
    const params = {name:"AES-GCM",iv:new Uint8Array(12)};
    const encrypted = await subtle.encrypt(params,key,new Uint8Array(16));
    if (hex(encrypted)!=="0388dace60b6a392f328c2b971b2fe78ab6e47d42cec13bdf53a67b21257bddf") throw Error("GCM");
    if (hex(await subtle.decrypt(params,key,encrypted))!=="00".repeat(16)) throw Error("decrypt");
    const privateKey = await subtle.generateKey({name:"AES-GCM",length:256},false,["encrypt","decrypt"]);
    try { await subtle.exportKey("raw",privateKey); throw Error("export"); }
    catch (e) { if (e.name!=="InvalidAccessError") throw e; }
    const random = crypto.getRandomValues(new Uint8Array(12));
    const extra = {...params,iv:random,additionalData:new Uint8Array([1]),tagLength:128};
    const seal = await subtle.encrypt(extra,privateKey,new Uint8Array());
    if ((await subtle.decrypt(extra,privateKey,seal)).byteLength!==0) throw Error("empty");
    extra.additionalData[0]=2;
    try { await subtle.decrypt(extra,privateKey,seal); throw Error("aad"); }
    catch (e) { if (e.name!=="OperationError") throw e; }
    if (!/^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$/.test(crypto.randomUUID())) throw Error("uuid");
    try { await cw.auth.authorize({grantType:"invalid"}); throw Error("accepted"); }
    catch (e) { if (typeof e !== "string") throw e; }
    const options = {grantType:"pkce", clientId:"test", scopes:"read", openBrowser:false,
        authorizationEndpoint:"https://login.example/auth", tokenEndpoint:"https://login.example/token"};
    const pending = cw.auth.authorize(options);
    try { await cw.auth.authorize(options); throw Error("concurrent flow"); }
    catch (e) { if (e !== "Authorization already in progress") throw e; }
    cw.auth.cancel();
    try { await pending; throw Error("not canceled"); }
    catch (e) { if (typeof e !== "string" || !e.includes("cancel")) throw e; }
    for (const op of [cw.secrets.get("blocked"), cw.secrets.set("blocked","x"), cw.secrets.delete("blocked")]) {
        try { await op; throw Error("unexpected access"); }
        catch (e) { if (e.message !== "Secret access denied") throw e; }
    }
    fs.mkdirSync('work/sub');
    await writeFile('work/sub/data', new Uint8Array([65,66]));
    fs.appendFileSync('work/sub/data', 'é');
    const data = await readFile('work/sub/data');
    if (!(data instanceof Uint8Array) || String(data)!=='65,66,195,169') throw Error('binary');
    fs.copyFileSync('work/sub/data','work/copy');
    await rename('work/copy','work/copy2');
    if (fs.readdirSync('work/sub').join() !== 'data') throw Error('listing');
    const content=await new Promise((resolve,reject) =>
        fs.readFile('work/copy2','utf-8',(err,text) => err ? reject(err) : resolve(text)));
    if (content !== 'ABé') throw Error('text');
    await unlink('work/sub/data');
    await rmdir('work/sub');
    try { await readFile('../outside'); } catch (e) { cw.log('files checked'); return; }
    throw Error('unexpected read');
}
"#,
        )],
    );
    std::fs::write(
        files.join(cw_addins::permissions::POLICY_FILE),
        r#"{"allowedHttpDomainPrefixes":["login.example"],"allowedHttpListenHosts":["127.0.0.1"]}"#,
    )
    .unwrap();
    let fs_script = scripts
        .add_existing(Some(&files.to_string_lossy()))
        .unwrap();
    assert!(
        ScriptManager::run_shared(&manager, fs_script.entry()),
        "{:?}",
        manager.borrow().console().lines()
    );
    assert!(lines.borrow().iter().any(|s| s == "files checked"));
    assert_eq!(
        std::fs::read(files.join("work/copy2")).unwrap(),
        "ABé".as_bytes()
    );

    let server = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let address = server.local_addr().unwrap();
    let responder = std::thread::spawn(move || {
        use std::io::{BufRead, Write};
        for (path, reply) in [
            (
                "/start",
                "302 Found\r\nLocation: /end\r\nContent-Length: 0\r\n\r\n",
            ),
            (
                "/end",
                "404 Not Found\r\nX-Probe: hello\r\nContent-Length: 7\r\n\r\n{\"a\":1}",
            ),
            (
                "/blocked",
                "307 Temporary Redirect\r\nLocation: http://unlisted.invalid/\r\nContent-Length: 0\r\n\r\n",
            ),
        ] {
            let (mut stream, _) = server.accept().unwrap();
            let mut reader = std::io::BufReader::new(&stream);
            let mut line = String::new();
            reader.read_line(&mut line).unwrap();
            assert!(line.starts_with(&format!("GET {path} ")));
            for header in reader.lines() {
                if header.unwrap().is_empty() {
                    break;
                }
            }
            write!(stream, "HTTP/1.1 {reply}").unwrap();
        }
        let (stream, _) = server.accept().unwrap();
        stream
            .set_read_timeout(Some(std::time::Duration::from_secs(3)))
            .unwrap();
        let mut ws = tungstenite::accept(stream).unwrap();
        for expected in [
            tungstenite::Message::text("hé"),
            tungstenite::Message::binary(vec![2, 3]),
        ] {
            assert_eq!(ws.read().unwrap(), expected);
            ws.send(expected).unwrap();
        }
        assert!(ws.read().unwrap().is_close());
        assert!(matches!(
            ws.flush(),
            Ok(()) | Err(tungstenite::Error::ConnectionClosed)
        ));
    });
    let source=r#"
const base = "http://ADDRESS";
const response = await fetch(base+"/start");
if (response.ok || !response.redirected || response.status!==404 || response.url!==base+"/end") throw Error("redirect");
if (response.headers.get("X-PROBE")!=="hello" || response.headers.get("missing")!==null) throw Error("headers");
if (response.bodyUsed || (await response.json()).a!==1 || !response.bodyUsed) throw Error("body");
try { await response.text(); throw Error("reused"); } catch (e) { if (!(e instanceof TypeError)) throw e; }
try { await fetch(base+"/blocked"); throw Error("allowed"); } catch (e) { if (!e.message.includes("denied")) throw e; }
try { await fetch(base,{method:"GET",body:"x"}); throw Error("accepted"); } catch (e) { if (!(e instanceof TypeError)) throw e; }
await new Promise<void>((resolve,reject) => {
    const socket = new WebSocket("ws://ADDRESS/echo");
    let received = 0;
    function expectClosed() {
        try { socket.send("unexpected"); reject(Error("send accepted")); } catch {}
    }
    expectClosed();
    socket.onerror = () => reject(Error("socket error"));
    socket.onopen = () => {
        if (socket.readyState !== WebSocket.OPEN) reject(Error("open"));
        socket.send("hé");
        socket.send(new Uint8Array([1,2,3,4]).subarray(1,3));
        if (socket.bufferedAmount !== 5) reject(Error("buffered"));
    };
    const removed = () => reject(Error("listener"));
    socket.addEventListener("message",removed);
    socket.removeEventListener("message",removed);
    socket.addEventListener("message",event => {
        if (++received === 1) {
            if (event.data !== "hé") reject(Error("text"));
        } else {
            if (!(event.data instanceof ArrayBuffer) || new Uint8Array(event.data).join()!=="2,3") reject(Error("bytes"));
            socket.close(3001,"done");
            expectClosed();
        }
    });
    socket.onclose = event => {
        expectClosed();
        if (socket.readyState !== socket.CLOSED || !event.wasClean || event.code !== 3001 ||
            event.reason !== "done" || received !== 2 || socket.bufferedAmount) reject(Error("close"));
        resolve();
    };
});
export function run() { cw.log("fetch checked"); }
"#.replace("ADDRESS",&address.to_string());
    let network = write_program(
        &programs,
        "Fetch",
        "script",
        &[
            ("Fetch.ts", &source),
            (
                cw_addins::permissions::POLICY_FILE,
                r#"{"allowedHttpDomainPrefixes":["127.0.0.1"]}"#,
            ),
        ],
    );
    let net_script = scripts
        .add_existing(Some(&network.to_string_lossy()))
        .unwrap();
    assert!(
        ScriptManager::run_shared(&manager, net_script.entry()),
        "{:?}",
        manager.borrow().console().lines()
    );
    assert!(lines.borrow().iter().any(|s| s == "fetch checked"));
    responder.join().unwrap();

    let workers = write_program(
        &programs,
        "Workers",
        "script",
        &[
            (
                "Workers.ts",
                r#"
for (const bad of ['../outside.ts','https://unlisted.invalid/script.js','data:text/plain,','file.txt']) {
    try { new Worker(bad); throw Error("accepted invalid path"); }
    catch(e) { if (!(e instanceof TypeError)) throw e; }
}
await new Promise<void>((resolve,reject) => {
    const worker = new Worker("echo.ts");
    worker.onerror = e => reject(Error(e.message));
    worker.onmessage = e => {
        if (e.data === "started") {
            const bytes = new Uint8Array([9,2,3,8]);
            worker.postMessage(bytes.subarray(1,3));
            bytes.fill(0);
        } else {
            if (!(e.data instanceof ArrayBuffer) || new Uint8Array(e.data).join() !== "3,2") reject(Error("copy"));
            resolve();
        }
    };
    worker.postMessage("start");
});
await new Promise<void>((resolve,reject) => {
    const worker = new Worker("bad.ts");
    worker.onmessage = () => reject(Error("worker evaluated"));
    worker.onerror = e => {
        if (!e.message.includes("standalone")) reject(Error(e.message));
        resolve();
    };
});
await new Promise<void>((resolve,reject) => {
    const worker = new Worker("busy.js");
    worker.onerror = e => reject(Error(e.message));
    worker.onmessage = () => {
        worker.terminate();
        worker.terminate();
        resolve();
    };
});
export function run(){cw.log("workers checked")}
"#,
            ),
            (
                "echo.ts",
                r#"
if (!self.location.href.endsWith("/echo.ts") || "cw" in self || "Worker" in self) throw Error("worker globals");
self.onmessage = event => {
    if (event.data === "start") setTimeout(()=>postMessage("started"),1);
    else {
        const bytes: Uint8Array = new Uint8Array(event.data);
        postMessage(bytes.reverse());
        close();
    }
};
"#,
            ),
            ("bad.ts", "import fs from 'fs'; postMessage('bad');"),
            ("busy.js", "postMessage('ready'); while (true) {}"),
        ],
    );
    let worker_script = scripts
        .add_existing(Some(&workers.to_string_lossy()))
        .unwrap();
    assert!(
        ScriptManager::run_shared(&manager, worker_script.entry()),
        "{:?}",
        manager.borrow().console().lines()
    );
    assert!(lines.borrow().iter().any(|s| s == "workers checked"));

    let invalid = write_program(
        &programs,
        "Invalid",
        "script",
        &[
            (
                "Invalid.ts",
                "import {value} from './bad'; cw.log('unexpected evaluation'); export function run() { cw.log(value); }",
            ),
            ("bad.ts", "export const value: number = 'wrong';"),
        ],
    );
    let invalid = scripts
        .add_existing(Some(&invalid.to_string_lossy()))
        .unwrap();
    assert!(!ScriptManager::run_shared(&manager, invalid.entry()));
    let diagnostics = manager.borrow().console().lines().join("\n");
    assert!(
        diagnostics.contains("bad.ts (1,") && diagnostics.contains("TS2322"),
        "{diagnostics}"
    );
    assert!(
        !lines
            .borrow()
            .iter()
            .any(|text| text == "unexpected evaluation")
    );

    let failing = scripts
        .add_existing(Some(&failing.to_string_lossy()))
        .unwrap();
    assert!(!ScriptManager::run_shared(&manager, failing.entry()));
    let console = manager.borrow().console().lines().join("\n");
    assert!(
        console.contains("Uncaught exception: TypeError"),
        "{console}"
    );
    assert!(
        console.contains("(Ln 5, Col") && console.contains("Failing.ts:5:"),
        "{console}"
    );

    assert!(ScriptManager::stop_shared(&manager, script.entry()));
    assert_eq!(javascript::next_timer_delay(&manager), None);
}
