//! Native text codecs and URL operations used by each script context.

use super::{ScriptException, active, throw_script};
use encoding_rs::{Decoder, Encoding};
use url::{Url, form_urlencoded, quirks as q};

pub(super) fn encode(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let data = args.get(0).to_rust_string_lossy(scope).into_bytes();
    let len = data.len();
    let store = v8::ArrayBuffer::new_backing_store_from_vec(data).make_shared();
    let buffer = v8::ArrayBuffer::with_backing_store(scope, &store);
    if let Some(value) = v8::Uint8Array::new(scope, buffer, 0, len) {
        rv.set(value.into())
    }
}

fn decode_bytes(decoder: &mut Decoder, input: &[u8], last: bool, fatal: bool) -> Option<String> {
    let mut text = String::with_capacity(decoder.max_utf8_buffer_length(input.len())?);
    if fatal {
        let (status, _) = decoder.decode_to_string_without_replacement(input, &mut text, last);
        if status != encoding_rs::DecoderResult::InputEmpty {
            return None;
        }
    } else {
        let (status, _, _) = decoder.decode_to_string(input, &mut text, last);
        if status != encoding_rs::CoderResult::InputEmpty {
            return None;
        }
    }
    Some(text)
}

pub(super) fn decode(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let label = args.get(0).to_rust_string_lossy(scope);
    let Some(encoding) = Encoding::for_label_no_replacement(label.as_bytes()) else {
        let msg = v8::String::new(scope, "unknown text encoding").unwrap();
        let error = v8::Exception::range_error(scope, msg);
        scope.throw_exception(error);
        return;
    };
    let Ok(bytes) = v8::Local::<v8::Uint8Array>::try_from(args.get(1)) else {
        if let Some(s) = v8::String::new(scope, &encoding.name().to_ascii_lowercase()) {
            rv.set(s.into())
        }
        return;
    };
    let Some(state) = active() else { return };
    let id = args.get(2).uint32_value(scope).unwrap_or_default();
    let stream = args.get(3).is_true();
    let fatal = args.get(4).is_true();
    let ignore_bom = args.get(5).is_true();
    let mut input = vec![0; bytes.byte_length()];
    bytes.copy_contents(&mut input);
    let mut decoder = state.decoders.borrow_mut().remove(&id).unwrap_or_else(|| {
        if ignore_bom {
            encoding.new_decoder_without_bom_handling()
        } else {
            encoding.new_decoder_with_bom_removal()
        }
    });
    let Some(text) = decode_bytes(&mut decoder, &input, !stream, fatal) else {
        return throw_script(scope, &ScriptException::Type("invalid encoded text".into()));
    };
    if stream {
        state.decoders.borrow_mut().insert(id, decoder);
    }
    if let Some(s) = v8::String::new(scope, &text) {
        rv.set(s.into())
    }
}

fn url_operation(action: &str, input: &str, arg: &str) -> Option<String> {
    if action == "parseQuery" {
        let pairs: Vec<_> = form_urlencoded::parse(input.as_bytes()).collect();
        return serde_json::to_string(&pairs).ok();
    }
    if action == "query" {
        let pairs: Vec<(String, String)> = serde_json::from_str(input).ok()?;
        return Some(
            form_urlencoded::Serializer::new(String::new())
                .extend_pairs(pairs)
                .finish(),
        );
    }
    let mut url = if action == "relative" {
        Url::parse(arg).ok()?.join(input).ok()?
    } else {
        Url::parse(input).ok()?
    };
    match action {
        "parse" | "relative" => {}
        "protocol" => {
            let _ = q::set_protocol(&mut url, arg);
        }
        "username" => {
            let _ = q::set_username(&mut url, arg);
        }
        "password" => {
            let _ = q::set_password(&mut url, arg);
        }
        "host" => {
            let _ = q::set_host(&mut url, arg);
        }
        "hostname" => {
            let _ = q::set_hostname(&mut url, arg);
        }
        "port" => {
            let _ = q::set_port(&mut url, arg);
        }
        "pathname" => q::set_pathname(&mut url, arg),
        "search" => q::set_search(&mut url, arg),
        "hash" => q::set_hash(&mut url, arg),
        _ => return None,
    }
    Some(
        serde_json::json!({
            "href":q::href(&url),"origin":q::origin(&url),"protocol":q::protocol(&url),
            "username":q::username(&url),"password":q::password(&url),"host":q::host(&url),
            "hostname":q::hostname(&url),"port":q::port(&url),"pathname":q::pathname(&url),
            "search":q::search(&url),"hash":q::hash(&url),
        })
        .to_string(),
    )
}

pub(super) fn url(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let [action, input, arg] = [0, 1, 2].map(|i| args.get(i).to_rust_string_lossy(scope));
    if let Some(result) = url_operation(&action, &input, &arg)
        && let Some(text) = v8::String::new(scope, &result)
    {
        rv.set(text.into())
    } else {
        throw_script(scope, &ScriptException::Type("invalid URL".into()))
    }
}
