//! Permission-checked HTTP requests. Redirects are handled here so each destination
//! goes through the same checks before any request is sent.
use crate::permissions::PermissionPolicy;
use serde_json::{Value, json};
use std::{cell::RefCell, collections::HashMap, net::IpAddr, sync::mpsc, time::Duration};
use ureq::http::{HeaderMap, HeaderName, HeaderValue, Method, Request};
use url::{Host, Url};

const INVALID: &str = "Invalid fetch request";
const DENIED: &str = "HttpRequest access denied";
const FAILED: &str = "Network request failed";
type Answer<T> = Result<T, &'static str>;
struct Reply {
    meta: Value,
    data: Vec<u8>,
}
#[derive(Default)]
pub(super) struct Fetches(RefCell<HashMap<u32, mpsc::Receiver<Answer<Reply>>>>);

fn blocked(ip: IpAddr, rule: &str) -> bool {
    let Some((network, bits)) = rule.split_once('/') else {
        return false;
    };
    let (Ok(network), Ok(bits)) = (network.parse::<IpAddr>(), bits.parse::<u32>()) else {
        return false;
    };
    match (ip, network) {
        (IpAddr::V4(a), IpAddr::V4(b)) => (u32::from(a) ^ u32::from(b)).leading_zeros() >= bits,
        (IpAddr::V6(a), IpAddr::V6(b)) => (u128::from(a) ^ u128::from(b)).leading_zeros() >= bits,
        _ => false,
    }
}

pub(super) fn rules() -> Vec<String> {
    let Some(file) = std::env::current_exe()
        .ok()
        .map(|p| p.with_file_name("TypeScriptFetchPolicy.json"))
    else {
        return Vec::new();
    };
    let Some(value) = std::fs::read(file)
        .ok()
        .and_then(|data| serde_json::from_slice::<Value>(&data).ok())
    else {
        return Vec::new();
    };
    if value["version"] != 1 {
        return Vec::new();
    }
    serde_json::from_value(value["blockedCidrs"].clone()).unwrap_or_default()
}

fn check(url: &Url, policy: &PermissionPolicy, rules: &[String]) -> Answer<()> {
    if !matches!(url.scheme(), "http" | "https") {
        return Err(INVALID);
    }
    check_destination(url, policy, rules)
}

pub(super) fn check_destination(
    url: &Url,
    policy: &PermissionPolicy,
    rules: &[String],
) -> Answer<()> {
    if !url.username().is_empty() || url.password().is_some() {
        return Err(INVALID);
    }
    if policy.check_http_request(url.as_str()) != Ok(true) {
        return Err(DENIED);
    }
    let ip = match url.host().ok_or(INVALID)? {
        Host::Domain(_) => return Ok(()),
        Host::Ipv4(ip) => IpAddr::V4(ip),
        Host::Ipv6(ip) => IpAddr::V6(ip),
    };
    if rules
        .iter()
        .any(|rule| blocked(ip, rule) || blocked(ip.to_canonical(), rule))
    {
        return Err(DENIED);
    }
    Ok(())
}

struct Fetch {
    url: Url,
    method: Method,
    headers: HeaderMap,
    body: Option<Vec<u8>>,
}
impl Fetch {
    fn new(options: &str, body: Option<Vec<u8>>) -> Answer<Self> {
        let options: Value = serde_json::from_str(options).map_err(|_| INVALID)?;
        let mut url = Url::parse(options["url"].as_str().ok_or(INVALID)?).map_err(|_| INVALID)?;
        url.set_fragment(None);
        let method: Method = options["method"]
            .as_str()
            .ok_or(INVALID)?
            .to_ascii_uppercase()
            .parse()
            .map_err(|_| INVALID)?;
        if matches!(method, Method::CONNECT | Method::TRACE)
            || method.as_str() == "TRACK"
            || (body.is_some() && matches!(method, Method::GET | Method::HEAD))
        {
            return Err(INVALID);
        }
        let mut headers = HeaderMap::new();
        for (key, value) in options["headers"].as_object().ok_or(INVALID)? {
            let name = HeaderName::from_bytes(key.as_bytes()).map_err(|_| INVALID)?;
            if matches!(
                name.as_str(),
                "host"
                    | "content-length"
                    | "transfer-encoding"
                    | "connection"
                    | "upgrade"
                    | "te"
                    | "trailer"
                    | "expect"
            ) || name.as_str().starts_with("proxy-")
            {
                return Err(INVALID);
            }
            headers
                .try_insert(
                    name,
                    HeaderValue::from_str(value.as_str().ok_or(INVALID)?).map_err(|_| INVALID)?,
                )
                .map_err(|_| INVALID)?;
        }
        Ok(Self {
            url,
            method,
            headers,
            body,
        })
    }
    fn run(mut self, policy: &PermissionPolicy, blocked: &[String]) -> Answer<Reply> {
        let agent = ureq::Agent::config_builder()
            .proxy(None)
            .max_redirects(0)
            .http_status_as_error(false)
            .timeout_global(Some(Duration::from_secs(30)))
            .build()
            .new_agent();
        for hop in 0..=20 {
            check(&self.url, policy, blocked)?;
            let mut request = Request::builder()
                .method(self.method.clone())
                .uri(self.url.as_str());
            *request.headers_mut().ok_or(INVALID)? = self.headers.clone();
            let response = match &self.body {
                Some(body) => agent.run(request.body(body.as_slice()).map_err(|_| INVALID)?),
                None => agent.run(request.body(ureq::SendBody::none()).map_err(|_| INVALID)?),
            };
            let mut response = response.map_err(|_| FAILED)?;
            let status = response.status();
            if matches!(status.as_u16(), 301 | 302 | 303 | 307 | 308)
                && let Some(location) = response.headers().get("location")
            {
                let mut next = self
                    .url
                    .join(location.to_str().map_err(|_| FAILED)?)
                    .map_err(|_| FAILED)?;
                next.set_fragment(None);
                if self.url.scheme() == "https" && next.scheme() == "http" {
                    return Err(DENIED);
                }
                if self.url.origin() != next.origin() {
                    for name in ["authorization", "cookie", "cookie2"] {
                        self.headers.remove(name);
                    }
                }
                if (status.as_u16() == 303 && self.method != Method::HEAD)
                    || (matches!(status.as_u16(), 301 | 302) && self.method == Method::POST)
                {
                    self.method = Method::GET;
                    self.body = None;
                    for name in [
                        "content-type",
                        "content-encoding",
                        "content-language",
                        "content-location",
                    ] {
                        self.headers.remove(name);
                    }
                }
                self.url = next;
                continue;
            }
            let mut headers = std::collections::BTreeMap::<&str, String>::new();
            for (name, value) in response.headers() {
                let value = String::from_utf8_lossy(value.as_bytes());
                headers
                    .entry(name.as_str())
                    .and_modify(|s| {
                        s.push_str(", ");
                        s.push_str(&value)
                    })
                    .or_insert_with(|| value.into_owned());
            }
            let meta = json!({"url":self.url.as_str(),"status":status.as_u16(),"statusText":status.canonical_reason().unwrap_or_default(),"headers":headers,"redirected":hop>0,"ok":status.is_success(),"type":"basic"});
            let data = response
                .body_mut()
                .with_config()
                .limit(64 * 1024 * 1024)
                .read_to_vec()
                .map_err(|_| FAILED)?;
            return Ok(Reply { meta, data });
        }
        Err("Too many redirects")
    }
}

impl Fetches {
    fn start(&self, id: u32, request: Fetch, policy: PermissionPolicy) -> Answer<()> {
        let mut jobs = self.0.borrow_mut();
        if jobs.len() >= 32 || jobs.contains_key(&id) {
            return Err(FAILED);
        }
        let (sender, receiver) = mpsc::channel();
        std::thread::Builder::new()
            .spawn(move || {
                let _ = sender.send(request.run(&policy, &rules()));
            })
            .map_err(|_| FAILED)?;
        jobs.insert(id, receiver);
        Ok(())
    }
    fn poll(&self, id: u32) -> Answer<Option<Reply>> {
        let mut jobs = self.0.borrow_mut();
        let result = match jobs.get(&id).ok_or(FAILED)?.try_recv() {
            Err(mpsc::TryRecvError::Empty) => return Ok(None),
            Err(_) => Err(FAILED),
            Ok(result) => result,
        };
        jobs.remove(&id);
        result.map(Some)
    }
}

pub(super) fn fetch(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(state) = super::active() else { return };
    let Some(id) = args.get(0).uint32_value(scope) else {
        return;
    };
    let result = if args.length() > 1 {
        let body = v8::Local::<v8::Uint8Array>::try_from(args.get(2))
            .ok()
            .map(|view| {
                let mut data = vec![0; view.byte_length()];
                view.copy_contents(&mut data);
                data
            });
        Fetch::new(&args.get(1).to_rust_string_lossy(scope), body)
            .and_then(|request| state.fetches.start(id, request, state.files.policy.clone()))
            .map(|_| None)
    } else {
        state.fetches.poll(id)
    };
    match result {
        Ok(None) => {}
        Err(msg) => super::throw_script(scope, &super::ScriptException::Type(msg.into())),
        Ok(Some(reply)) => {
            let len = reply.data.len();
            let store = v8::ArrayBuffer::new_backing_store_from_vec(reply.data).make_shared();
            let data = v8::ArrayBuffer::with_backing_store(scope, &store);
            if let Some(meta) = v8::String::new(scope, &reply.meta.to_string())
                && let Some(view) = v8::Uint8Array::new(scope, data, 0, len)
            {
                rv.set(v8::Array::new_with_elements(scope, &[meta.into(), view.into()]).into());
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn literal_network_blocks() {
        let mut policy = PermissionPolicy::default();
        policy.http_domains.allowed =
            vec!["127.0.0.1".into(), "::1".into(), "::ffff:7f00:1".into()];
        let rules = vec!["127.0.0.0/8".into(), "::1/128".into()];
        for address in ["http://127.1", "http://[::1]", "http://[::ffff:127.0.0.1]"] {
            let url = Url::parse(address).unwrap();
            assert!(check(&url, &policy, &[]).is_ok());
            assert_eq!(check(&url, &policy, &rules), Err(DENIED));
        }
        assert!(!blocked("127.0.0.1".parse().unwrap(), "127.0.0.0/33"));
        assert!(!blocked("128.0.0.1".parse().unwrap(), "127.0.0.0/8"));
    }
}
