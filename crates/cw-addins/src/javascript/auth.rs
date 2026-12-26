//! One PKCE authorization at a time. Only owned data crosses the worker boundary.
use crate::permissions::PermissionPolicy;
use crate::typescript::{BtoaInput, namespace_btoa};
use ring::{
    digest,
    rand::{SecureRandom, SystemRandom},
};
use serde_json::{Value, json};
use std::io::{Read, Write};
use std::net::TcpListener;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
    mpsc,
};
use std::time::{Duration, Instant};
use url::Url;

type Outcome<T> = Result<T, &'static str>;
const INVALID: &str = "Invalid authorization options";
const DENIED: &str = "Authorization access denied";
const FAILED: &str = "Authorization failed";
const CANCEL: &str = "Authorization was cancelled.";
const TIMEOUT: &str = "Authorization timed out";
static BUSY: AtomicBool = AtomicBool::new(false);

struct Lease;
impl Drop for Lease {
    fn drop(&mut self) {
        BUSY.store(false, Ordering::Release);
    }
}

#[derive(Default)]
pub(super) struct Auth(std::cell::RefCell<Option<Pending>>);
struct Pending {
    stop: Arc<AtomicBool>,
    result: mpsc::Receiver<Outcome<Value>>,
}
impl Drop for Pending {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
    }
}
struct Flow {
    browser: bool,
    authorize: Url,
    token: Url,
    params: Vec<(String, String)>,
    state: String,
    timeout: Duration,
}
fn random() -> Outcome<String> {
    let mut bytes = [0; 32];
    SystemRandom::new().fill(&mut bytes).map_err(|_| FAILED)?;
    Ok(namespace_btoa(BtoaInput::Bytes(&bytes), true))
}

fn extras(value: &Value) -> Outcome<Vec<(String, String)>> {
    if value.is_null() {
        return Ok(Vec::new());
    }
    value
        .as_object()
        .ok_or(INVALID)?
        .iter()
        .map(|(key, val)| {
            if matches!(
                key.as_str(),
                "client_id"
                    | "client_secret"
                    | "code"
                    | "grant_type"
                    | "redirect_uri"
                    | "response_type"
                    | "scope"
                    | "state"
                    | "code_challenge"
                    | "code_challenge_method"
                    | "code_verifier"
            ) {
                return Err(INVALID);
            }
            Ok((key.clone(), val.as_str().ok_or(INVALID)?.to_owned()))
        })
        .collect()
}
impl Flow {
    fn new(options: &Value, policy: &PermissionPolicy) -> Outcome<Self> {
        let text = |key: &str| {
            options[key]
                .as_str()
                .filter(|s| !s.trim().is_empty())
                .ok_or(INVALID)
        };
        if text("grantType")? != "pkce"
            || (!options["redirectMode"].is_null() && text("redirectMode")? != "loopback")
        {
            return Err(INVALID);
        }
        let client = text("clientId")?;
        let endpoint = |key: &str| -> Outcome<Url> {
            let url = Url::parse(text(key)?).map_err(|_| INVALID)?;
            if url.scheme() != "https"
                || !url.username().is_empty()
                || url.password().is_some()
                || url.fragment().is_some()
            {
                return Err(INVALID);
            }
            if policy.check_http_request(url.as_str()) != Ok(true) {
                return Err(DENIED);
            }
            Ok(url)
        };
        policy.check_oauth().map_err(|_| DENIED)?;
        let mut authorize = endpoint("authorizationEndpoint")?;
        let token = endpoint("tokenEndpoint")?;
        if policy.check_listen("127.0.0.1", 0) != Ok(true) {
            return Err(DENIED);
        }
        let scopes = match &options["scopes"] {
            Value::Array(items) => items
                .iter()
                .map(|v| v.as_str().ok_or(INVALID))
                .collect::<Result<Vec<_>, _>>()?
                .join(" "),
            _ => text("scopes")?.to_owned(),
        };
        if scopes.trim().is_empty() {
            return Err(INVALID);
        }
        let state = random()?;
        let verifier = random()?;
        let hash = digest::digest(&digest::SHA256, verifier.as_bytes());
        let challenge = namespace_btoa(BtoaInput::Bytes(hash.as_ref()), true);
        authorize
            .query_pairs_mut()
            .extend_pairs(extras(&options["extraAuthorizationParams"])?)
            .append_pair("response_type", "code")
            .append_pair("client_id", client)
            .append_pair("state", &state)
            .append_pair("scope", &scopes)
            .append_pair("code_challenge", &challenge)
            .append_pair("code_challenge_method", "S256");
        let mut params = extras(&options["extraTokenParams"])?;
        params.extend([
            ("client_id".into(), client.into()),
            ("grant_type".into(), "authorization_code".into()),
            ("code_verifier".into(), verifier),
        ]);
        if let Some(secret) = options["clientSecret"].as_str() {
            params.push(("client_secret".into(), secret.to_owned()));
        }
        let browser = match options.get("openBrowser") {
            None => true,
            Some(v) => v.as_bool().ok_or(INVALID)?,
        };
        let timeout = Duration::from_millis(options["timeoutMs"].as_u64().unwrap_or(120_000));
        Ok(Self {
            browser,
            authorize,
            token,
            params,
            state,
            timeout,
        })
    }
    fn listen(&mut self, policy: &PermissionPolicy) -> Outcome<TcpListener> {
        let listener = TcpListener::bind(("127.0.0.1", 0)).map_err(|_| FAILED)?;
        let addr = listener.local_addr().map_err(|_| FAILED)?;
        if policy.check_listen("127.0.0.1", addr.port()) != Ok(true) {
            return Err(DENIED);
        }
        listener.set_nonblocking(true).map_err(|_| FAILED)?;
        let redirect = format!("http://{addr}/callback");
        self.authorize
            .query_pairs_mut()
            .append_pair("redirect_uri", &redirect);
        self.params.push(("redirect_uri".into(), redirect));
        Ok(listener)
    }
    fn callback(&self, request: &str) -> Option<Outcome<String>> {
        let path = request
            .lines()
            .next()?
            .strip_prefix("GET ")?
            .split_once(' ')?
            .0;
        let query = path.strip_prefix("/callback?")?;
        let mut state = None;
        let mut code = None;
        let mut failed = false;
        for (k, v) in url::form_urlencoded::parse(query.as_bytes()) {
            match k.as_ref() {
                "state" if state.is_none() => state = Some(v),
                "code" if code.is_none() => code = Some(v),
                "state" | "code" => return None,
                "error" => failed = true,
                _ => {}
            }
        }
        if state.as_deref() != Some(self.state.as_str()) {
            return None;
        }
        Some(
            code.filter(|s| !failed && !s.is_empty())
                .map(|s| s.into_owned())
                .ok_or(FAILED),
        )
    }
    fn run(
        mut self,
        listener: TcpListener,
        stop: &AtomicBool,
        exchange: impl FnOnce(&Url, &[(String, String)], Duration) -> Outcome<Value>,
    ) -> Outcome<Value> {
        let start = Instant::now();
        if stop.load(Ordering::Acquire) {
            return Err(CANCEL);
        }
        if self.browser {
            let mut browser = std::process::Command::new("/usr/bin/xdg-open")
                .arg(self.authorize.as_str())
                .stdin(std::process::Stdio::null())
                .stdout(std::process::Stdio::null())
                .stderr(std::process::Stdio::null())
                .spawn()
                .map_err(|_| FAILED)?;
            std::thread::spawn(move || {
                let _ = browser.wait();
            });
        }
        let code = loop {
            if stop.load(Ordering::Acquire) {
                return Err(CANCEL);
            }
            if start.elapsed() >= self.timeout {
                return Err(TIMEOUT);
            }
            let mut stream = match listener.accept() {
                Ok((stream, _)) => stream,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(10));
                    continue;
                }
                Err(_) => return Err(FAILED),
            };
            stream
                .set_read_timeout(Some(Duration::from_millis(200)))
                .map_err(|_| FAILED)?;
            let mut data = Vec::new();
            let mut chunk = [0; 1024];
            while data.len() < 16384 && !data.windows(4).any(|w| w == b"\r\n\r\n") {
                if start.elapsed() >= self.timeout || stop.load(Ordering::Acquire) {
                    break;
                }
                let Ok(n) = stream.read(&mut chunk) else {
                    break;
                };
                if n == 0 {
                    break;
                }
                data.extend_from_slice(&chunk[..n]);
            }
            if !data.windows(4).any(|w| w == b"\r\n\r\n") {
                continue;
            }
            let Some(result) = self.callback(&String::from_utf8_lossy(&data)) else {
                let _ = stream.write_all(b"HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n");
                continue;
            };
            let _ = stream.write_all(b"HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n");
            break result?;
        };
        drop(listener);
        self.params.push(("code".into(), code));
        if stop.load(Ordering::Acquire) {
            return Err(CANCEL);
        }
        let remaining = self.timeout.checked_sub(start.elapsed()).ok_or(TIMEOUT)?;
        let raw = exchange(&self.token, &self.params, remaining)?;
        let access = raw["access_token"]
            .as_str()
            .filter(|v| !v.is_empty())
            .ok_or(FAILED)?;
        let mut result =
            json!({"accessToken":access,"tokenType":raw["token_type"].as_str().ok_or(FAILED)?});
        for (src, dst) in [
            ("expires_in", "expiresIn"),
            ("refresh_token", "refreshToken"),
            ("scope", "scope"),
        ] {
            if let Some(v) = raw.get(src) {
                result[dst] = v.clone();
            }
        }
        result["raw"] = raw;
        Ok(result)
    }
}

fn post(url: &Url, params: &[(String, String)], timeout: Duration) -> Outcome<Value> {
    let config = ureq::Agent::config_builder()
        .max_redirects(0)
        .timeout_global(Some(timeout))
        .build();
    let mut response = config
        .new_agent()
        .post(url.as_str())
        .send_form(params.iter().map(|(k, v)| (k, v)))
        .map_err(|_| FAILED)?;
    if !response.status().is_success() {
        return Err(FAILED);
    }
    let body = response
        .body_mut()
        .with_config()
        .limit(1024 * 1024)
        .read_to_vec()
        .map_err(|_| FAILED)?;
    serde_json::from_slice(&body).map_err(|_| FAILED)
}

impl Auth {
    fn start(&self, text: &str, policy: &PermissionPolicy) -> Outcome<()> {
        let mut flow = Flow::new(&serde_json::from_str(text).map_err(|_| INVALID)?, policy)?;
        if self.0.borrow().is_some() || BUSY.swap(true, Ordering::AcqRel) {
            return Err("Authorization already in progress");
        }
        let lease = Lease;
        let listener = flow.listen(policy)?;
        let (tx, result) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let worker = stop.clone();
        std::thread::Builder::new()
            .spawn(move || {
                let response = flow.run(listener, &worker, post);
                drop(lease);
                let _ = tx.send(response);
            })
            .map_err(|_| FAILED)?;
        self.0.replace(Some(Pending { stop, result }));
        Ok(())
    }
    fn poll(&self) -> Outcome<Option<Value>> {
        let mut slot = self.0.borrow_mut();
        let Some(pending) = slot.as_ref() else {
            return Err(CANCEL);
        };
        let result = match pending.result.try_recv() {
            Ok(response) => response,
            Err(mpsc::TryRecvError::Empty) => return Ok(None),
            Err(_) => Err(FAILED),
        };
        slot.take();
        result.map(Some)
    }
    pub(super) fn cancel(&self) {
        self.0.take();
    }
}

pub(super) fn auth(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(state) = super::active() else { return };
    let result = match args.get(0).to_rust_string_lossy(scope).as_str() {
        "start" => state
            .auth
            .start(
                &args.get(1).to_rust_string_lossy(scope),
                &state.files.policy,
            )
            .map(|()| None),
        "cancel" => {
            state.auth.cancel();
            Ok(Some(json!(CANCEL)))
        }
        _ => state.auth.poll(),
    };
    match result {
        Ok(None) => {}
        Ok(Some(value)) => {
            if let Some(s) = v8::String::new(scope, &value.to_string()) {
                rv.set(s.into())
            }
        }
        Err(msg) => {
            let message = v8::String::new(scope, msg).unwrap();
            scope.throw_exception(message.into());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> (Value, PermissionPolicy) {
        let policy = json!({"allowedHttpDomainPrefixes":["login.example"],"allowedHttpListenHosts":["127.0.0.1"]});
        (
            json!({"clientId":"test","grantType":"pkce","authorizationEndpoint":"https://login.example/login",
            "tokenEndpoint":"https://login.example/token","scopes":["read","write"],"timeoutMs":2000,"openBrowser":false}),
            PermissionPolicy::from_json(policy.as_object().unwrap()),
        )
    }
    #[test]
    fn loopback_and_token_exchange() {
        let (options, policy) = fixture();
        let mut flow = Flow::new(&options, &policy).unwrap();
        let listener = flow.listen(&policy).unwrap();
        let addr = listener.local_addr().unwrap();
        assert!(addr.ip().is_loopback());
        let query: std::collections::HashMap<_, _> =
            flow.authorize.query_pairs().into_owned().collect();
        assert!(!query.contains_key("code_verifier"));
        assert_eq!(query["code_challenge_method"], "S256");
        assert_eq!(query["scope"], "read write");
        let state = query["state"].clone();
        let client = std::thread::spawn(move || {
            for (nonce, status) in [("wrong", "400"), (state.as_str(), "204")] {
                let mut stream = std::net::TcpStream::connect(addr).unwrap();
                write!(
                    stream,
                    "GET /callback?state={nonce}&code=a%2Bb HTTP/1.1\r\nHost: {addr}\r\n\r\n"
                )
                .unwrap();
                let mut response = String::new();
                stream.read_to_string(&mut response).unwrap();
                assert!(response.starts_with(&format!("HTTP/1.1 {status}")));
            }
        });
        let result=flow.run(listener,&AtomicBool::new(false),|url,params,_|{
            assert_eq!(url.as_str(),"https://login.example/token");
            let fields:std::collections::HashMap<_,_>=params.iter().cloned().collect();
            assert_eq!(fields["code"],"a+b");
            assert_eq!(fields["redirect_uri"],query["redirect_uri"]);
            let hash=digest::digest(&digest::SHA256,fields["code_verifier"].as_bytes());
            assert_eq!(namespace_btoa(BtoaInput::Bytes(hash.as_ref()),true),query["code_challenge"]);
            Ok(json!({"access_token":"test","token_type":"Bearer","expires_in":300,"scope":"read","refresh_token":"example"}))
        }).unwrap();
        client.join().unwrap();
        assert_eq!(result["accessToken"], "test");
        assert_eq!(result["expiresIn"], 300);
        assert_eq!(result["refreshToken"], result["raw"]["refresh_token"]);
    }
    #[test]
    fn restrictions_and_cancellation() {
        let (mut options, mut policy) = fixture();
        let mut flow = Flow::new(&options, &policy).unwrap();
        let listener = flow.listen(&policy).unwrap();
        assert_eq!(
            flow.run(listener, &AtomicBool::new(true), |_, _, _| panic!()),
            Err(CANCEL)
        );
        policy.block_all_oauth = true;
        assert_eq!(Flow::new(&options, &policy).err(), Some(DENIED));
        policy.block_all_oauth = false;
        options["tokenEndpoint"] = json!("http://login.example/token");
        assert_eq!(Flow::new(&options, &policy).err(), Some(INVALID));
        options["tokenEndpoint"] = json!("https://unlisted.example/token");
        assert_eq!(Flow::new(&options, &policy).err(), Some(DENIED));
    }
}
