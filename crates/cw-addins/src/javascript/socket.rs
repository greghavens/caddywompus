//! Each socket runs its handshake and frame I/O off the isolate thread.
use crate::permissions::PermissionPolicy;
use serde_json::json;
use std::{
    cell::RefCell,
    collections::HashMap,
    io::ErrorKind,
    net::TcpStream,
    sync::mpsc,
    time::{Duration, Instant},
};
use tungstenite::{Message, client::IntoClientRequest, protocol::CloseFrame};
use url::Url;

type Result<T> = std::result::Result<T, &'static str>;
const FAILED: &str = "WebSocket connection failed";
const INVALID: &str = "Invalid WebSocket request";

enum Event {
    Open(String),
    Sent(usize),
    Text(String),
    Binary(Vec<u8>),
    Close(u16, String),
}
struct Socket {
    commands: mpsc::SyncSender<Message>,
    events: mpsc::Receiver<Event>,
}
#[derive(Default)]
pub(super) struct Sockets(RefCell<HashMap<u32, Socket>>);

fn connect(
    url: Url,
    rules: Vec<String>,
    protocols: Vec<String>,
    commands: mpsc::Receiver<Message>,
    events: mpsc::SyncSender<Event>,
) -> Result<()> {
    let mut request = url.as_str().into_client_request().map_err(|_| INVALID)?;
    if !protocols.is_empty() {
        request.headers_mut().insert(
            "sec-websocket-protocol",
            protocols.join(", ").parse().map_err(|_| INVALID)?,
        );
    }
    let timeout = Duration::from_secs(10);
    let stream = url
        .socket_addrs(|| None)
        .map_err(|_| FAILED)?
        .into_iter()
        .filter(|addr| !super::fetch::denied(addr.ip(), &rules))
        .find_map(|addr| TcpStream::connect_timeout(&addr, timeout).ok())
        .ok_or(FAILED)?;
    stream.set_read_timeout(Some(timeout)).map_err(|_| FAILED)?;
    stream
        .set_write_timeout(Some(timeout))
        .map_err(|_| FAILED)?;
    let control = stream.try_clone().map_err(|_| FAILED)?;
    let (mut socket, response) = tungstenite::client_tls(request, stream).map_err(|_| FAILED)?;
    control
        .set_read_timeout(Some(Duration::from_millis(10)))
        .map_err(|_| FAILED)?;
    let protocol = response
        .headers()
        .get("sec-websocket-protocol")
        .and_then(|v| v.to_str().ok())
        .unwrap_or_default();
    events
        .send(Event::Open(protocol.into()))
        .map_err(|_| FAILED)?;
    let mut closing = None;
    loop {
        if closing.is_some_and(|end| Instant::now() >= end) {
            return Err(FAILED);
        }
        match commands.try_recv() {
            Ok(message) => {
                let close = message.is_close();
                let size = message.len();
                socket.send(message).map_err(|_| FAILED)?;
                if close {
                    closing = Some(Instant::now() + timeout)
                } else {
                    events.send(Event::Sent(size)).map_err(|_| FAILED)?
                }
            }
            Err(mpsc::TryRecvError::Disconnected) => return Ok(()),
            Err(mpsc::TryRecvError::Empty) => {}
        }
        let event = match socket.read() {
            Ok(Message::Text(text)) => Event::Text(text.to_string()),
            Ok(Message::Binary(bytes)) => Event::Binary(bytes.to_vec()),
            Ok(Message::Close(frame)) => {
                let _ = socket.flush();
                let (code, reason) = frame.map_or((1005, String::new()), |frame| {
                    (u16::from(frame.code), frame.reason.to_string())
                });
                events
                    .send(Event::Close(code, reason))
                    .map_err(|_| FAILED)?;
                return Ok(());
            }
            Ok(_) => continue,
            Err(tungstenite::Error::Io(e))
                if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock) =>
            {
                continue;
            }
            Err(_) => return Err(FAILED),
        };
        events.send(event).map_err(|_| FAILED)?;
    }
}
impl Sockets {
    fn open(
        &self,
        id: u32,
        address: &str,
        protocols: &str,
        policy: &PermissionPolicy,
    ) -> Result<String> {
        let url = Url::parse(address).map_err(|_| INVALID)?;
        if !matches!(url.scheme(), "ws" | "wss") || url.fragment().is_some() {
            return Err(INVALID);
        }
        let rules = super::fetch::rules();
        super::fetch::check_destination(&url, policy, &rules)?;
        let protocols: Vec<String> = serde_json::from_str(protocols).map_err(|_| INVALID)?;
        let mut sockets = self.0.borrow_mut();
        if sockets.len() >= 32 || sockets.contains_key(&id) {
            return Err(FAILED);
        }
        let (commands, rx) = mpsc::sync_channel(256);
        let (tx, events) = mpsc::sync_channel(32);
        let canonical = url.to_string();
        std::thread::Builder::new()
            .spawn(move || {
                let _ = connect(url, rules, protocols, rx, tx);
            })
            .map_err(|_| FAILED)?;
        sockets.insert(id, Socket { commands, events });
        Ok(canonical)
    }
    fn send(&self, id: u32, message: Message) -> Result<()> {
        self.0
            .borrow()
            .get(&id)
            .ok_or(FAILED)?
            .commands
            .try_send(message)
            .map_err(|_| FAILED)
    }
    fn poll(&self, id: u32) -> Result<Option<Event>> {
        let mut sockets = self.0.borrow_mut();
        let event = sockets.get(&id).ok_or(FAILED)?.events.try_recv();
        if matches!(
            event,
            Ok(Event::Close(..)) | Err(mpsc::TryRecvError::Disconnected)
        ) {
            sockets.remove(&id);
        }
        match event {
            Ok(event) => Ok(Some(event)),
            Err(mpsc::TryRecvError::Empty) => Ok(None),
            Err(_) => Err(FAILED),
        }
    }
}

pub(super) fn socket(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(state) = super::active() else { return };
    let sockets = &state.sockets;
    let Some(id) = args.get(0).uint32_value(scope) else {
        return;
    };
    let value = args.get(2);
    let result = match args.get(1).to_rust_string_lossy(scope).as_str() {
        "open" => sockets
            .open(
                id,
                &value.to_rust_string_lossy(scope),
                &args.get(3).to_rust_string_lossy(scope),
                &state.files.policy,
            )
            .map(Some),
        "send" => {
            let msg = if let Ok(view) = v8::Local::<v8::Uint8Array>::try_from(value) {
                let mut data = vec![0; view.byte_length()];
                view.copy_contents(&mut data);
                Message::Binary(data.into())
            } else {
                Message::Text(value.to_rust_string_lossy(scope).into())
            };
            let size = msg.len();
            sockets.send(id, msg).map(|()| Some(size.to_string()))
        }
        "close" => {
            let code = value.uint32_value(scope).unwrap_or(1000) as u16;
            let reason = args.get(3).to_rust_string_lossy(scope).into();
            sockets
                .send(
                    id,
                    Message::Close(Some(CloseFrame {
                        code: code.into(),
                        reason,
                    })),
                )
                .map(|()| None)
        }
        _ => sockets.poll(id).map(|event| match event? {
            Event::Open(protocol) => Some(json!(["open", protocol]).to_string()),
            Event::Text(text) => Some(json!(["message", text]).to_string()),
            Event::Sent(count) => Some(json!(["sent", count]).to_string()),
            Event::Close(code, reason) => Some(json!(["close", code, reason]).to_string()),
            Event::Binary(data) => {
                let store = v8::ArrayBuffer::new_backing_store_from_vec(data).make_shared();
                rv.set(v8::ArrayBuffer::with_backing_store(scope, &store).into());
                None
            }
        }),
    };
    match result {
        Err(msg) => super::throw_script(scope, &super::ScriptException::Type(msg.into())),
        Ok(Some(s)) => {
            if let Some(text) = v8::String::new(scope, &s) {
                rv.set(text.into())
            }
        }
        Ok(None) => {}
    }
}
