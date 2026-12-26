//! Standalone local workers. V8 handles stay on their owning threads. A thread-safe
//! isolate handle lets the owner terminate a worker even during a busy script.
use super::*;
use std::sync::{
    Arc, Mutex,
    atomic::{AtomicBool, Ordering},
    mpsc,
};
use std::time::Duration;

enum Message {
    Text(String),
    Bytes(Vec<u8>),
}
impl Message {
    fn read(scope: &mut v8::PinScope, value: v8::Local<v8::Value>) -> Self {
        if let Ok(view) = v8::Local::<v8::Uint8Array>::try_from(value) {
            let mut bytes = vec![0; view.byte_length()];
            view.copy_contents(&mut bytes);
            Self::Bytes(bytes)
        } else {
            Self::Text(value.to_rust_string_lossy(scope))
        }
    }
    fn value<'s>(self, scope: &mut v8::PinScope<'s, '_>) -> v8::Local<'s, v8::Value> {
        match self {
            Self::Text(text) => v8::String::new(scope, &text).unwrap().into(),
            Self::Bytes(bytes) => {
                let store = v8::ArrayBuffer::new_backing_store_from_vec(bytes).make_shared();
                v8::ArrayBuffer::with_backing_store(scope, &store).into()
            }
        }
    }
}
type Event = Result<Message, String>;
#[derive(Default)]
struct Control {
    stopped: AtomicBool,
    isolate: Mutex<Option<v8::IsolateHandle>>,
}
struct Port {
    control: Arc<Control>,
    events: mpsc::SyncSender<Event>,
}
struct Worker {
    control: Arc<Control>,
    commands: mpsc::SyncSender<Message>,
    events: mpsc::Receiver<Event>,
    thread: Option<std::thread::JoinHandle<()>>,
}
impl Drop for Worker {
    fn drop(&mut self) {
        self.control.stopped.store(true, Ordering::Release);
        if let Some(handle) = self.control.isolate.lock().unwrap().take() {
            handle.terminate_execution();
        }
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn post(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    _rv: v8::ReturnValue<v8::Value>,
) {
    let value = (args.length() != 0).then(|| Message::read(scope, args.get(0)));
    let Some(port) = scope.get_slot::<Port>() else {
        return;
    };
    if let Some(message) = value {
        if port.events.try_send(Ok(message)).is_err() {
            throw_script(scope, &ScriptException::Type("Worker queue full".into()));
        }
    } else {
        port.control.stopped.store(true, Ordering::Release);
    }
}

fn run(
    entry: PathBuf,
    source: String,
    files: files::Files,
    port: Port,
    commands: mpsc::Receiver<Message>,
) -> Result<(), String> {
    let output = compiler::run(&entry, Some(&source))?;
    if !output.errors.is_empty() {
        return Err(output.errors.join("\n"));
    }
    let control = port.control.clone();
    let events = port.events.clone();
    set_report(Some(Rc::new(move |text| {
        let _ = events.try_send(Err(text.to_owned()));
    })));
    let mut isolate = v8::Isolate::new(v8::CreateParams::default());
    isolate.set_microtasks_policy(v8::MicrotasksPolicy::Explicit);
    *control.isolate.lock().unwrap() = Some(isolate.thread_safe_handle());
    if control.stopped.load(Ordering::Acquire) {
        return Ok(());
    }
    isolate.set_slot(port);
    let state = Rc::new(ProgramState {
        entry,
        files,
        output: Rc::new(output),
        ..Default::default()
    });
    let href = url::Url::from_file_path(&state.entry).map_err(|_| "invalid worker path")?;
    let text = state
        .output
        .sources
        .get(&state.entry)
        .ok_or("missing worker code")?;
    v8::scope!(let scope,&mut isolate);
    let context = v8::Context::new(scope, v8::ContextOptions::default());
    let scope = &mut v8::ContextScope::new(scope, context);
    let catch = std::pin::pin!(v8::TryCatch::new(scope));
    let scope = &mut catch.init();
    let native = v8::Object::new(scope);
    install_natives!(scope,native,
        "schedule"=>schedule,"cancel"=>cancel,"encode"=>encode,"decode"=>decode,"url"=>url,
        "globalBtoa"=>native_global_btoa,"globalAtob"=>native_global_atob,
        "crypto"=>crypto,"socket"=>socket,"fetch"=>fetch,"log"=>native_log,"post"=>post,
    );
    let bootstrap = v8::String::new(scope, web_prelude!(include_str!("worker_scope.js")))
        .ok_or("worker prelude")?;
    let init = v8::Script::compile(scope, bootstrap, None)
        .and_then(|s| s.run(scope))
        .and_then(|v| v8::Local::<v8::Function>::try_from(v).ok())
        .ok_or("worker setup failed")?;
    let receiver = v8::undefined(scope).into();
    let location = v8::String::new(scope, href.as_str()).ok_or("worker location")?;
    let notify = init
        .call(scope, receiver, &[native.into(), location.into()])
        .and_then(|v| v8::Local::<v8::Function>::try_from(v).ok())
        .ok_or("worker message setup failed")?;
    let code = v8::String::new(scope, text).ok_or("worker script too large")?;
    with_active(&state, || {
        if v8::Script::compile(scope, code, None)
            .and_then(|s| s.run(scope))
            .is_none()
        {
            return Err(describe_exception(scope, Some(&state.output)));
        }
        scope.perform_microtask_checkpoint();
        while !control.stopped.load(Ordering::Acquire) {
            let tick = Duration::from_millis(10);
            match commands.recv_timeout(state.timers.delay().unwrap_or(tick).min(tick)) {
                Ok(message) => {
                    let parent: &mut v8::PinScope = scope;
                    v8::scope!(let inner,parent);
                    let value = message.value(inner);
                    if notify.call(inner, receiver, &[value]).is_none() {
                        break;
                    }
                    inner.perform_microtask_checkpoint();
                }
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(_) => break,
            }
            if !control.stopped.load(Ordering::Acquire) {
                state.timers.batch(scope, &state);
            }
        }
        if scope.has_caught() {
            return Err(describe_exception(scope, Some(&state.output)));
        }
        Ok(())
    })
}

#[derive(Default)]
pub(super) struct Workers(RefCell<HashMap<u32, Worker>>);
impl Workers {
    fn start(&self, id: u32, files: &files::Files, name: &str) -> Result<(), String> {
        if self.0.borrow().len() >= 16 {
            return Err("Worker limit reached".into());
        }
        let (entry, source) = files.worker(name).map_err(|_| "Invalid worker script")?;
        let files = files.clone();
        let control = Arc::new(Control::default());
        let (commands, rx) = mpsc::sync_channel(256);
        let (tx, events) = mpsc::sync_channel(256);
        let port = Port {
            control: control.clone(),
            events: tx.clone(),
        };
        let thread = std::thread::Builder::new()
            .stack_size(8 * 1024 * 1024)
            .spawn(move || {
                if let Err(message) = run(entry, source, files, port, rx) {
                    let _ = tx.try_send(Err(message));
                }
            })
            .map_err(|e| e.to_string())?;
        self.0.borrow_mut().insert(
            id,
            Worker {
                control,
                commands,
                events,
                thread: Some(thread),
            },
        );
        Ok(())
    }
}
pub(super) fn worker(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(state) = active() else { return };
    let Some(id) = args.get(0).uint32_value(scope) else {
        return;
    };
    let workers = &state.workers;
    let result = match args.get(1).to_rust_string_lossy(scope).as_str() {
        "start" => workers.start(id, &state.files, &args.get(2).to_rust_string_lossy(scope)),
        "stop" => {
            workers.0.borrow_mut().remove(&id);
            Ok(())
        }
        "post" => {
            let message = Message::read(scope, args.get(2));
            if let Some(w) = workers.0.borrow().get(&id)
                && matches!(
                    w.commands.try_send(message),
                    Err(mpsc::TrySendError::Full(_))
                )
            {
                Err("Worker queue full".into())
            } else {
                Ok(())
            }
        }
        _ => {
            let workers = workers.0.borrow();
            let Some(w) = workers.get(&id) else {
                rv.set_null();
                return;
            };
            match w.events.try_recv() {
                Ok(Ok(message)) => {
                    rv.set(message.value(scope));
                    Ok(())
                }
                Ok(Err(error)) => Err(error),
                Err(mpsc::TryRecvError::Empty) => Ok(()),
                Err(_) => {
                    rv.set_null();
                    Ok(())
                }
            }
        }
    };
    if let Err(message) = result {
        throw_script(scope, &ScriptException::Type(message));
    }
}
