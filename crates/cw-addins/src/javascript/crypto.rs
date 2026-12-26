//! Web Crypto primitives provided by ring. GCM uses 96-bit nonces and full tags.
use ring::{
    aead, digest,
    rand::{SecureRandom, SystemRandom},
};

fn bytes(value: v8::Local<v8::Value>) -> Option<Vec<u8>> {
    let view = v8::Local::<v8::Uint8Array>::try_from(value).ok()?;
    let mut data = vec![0; view.byte_length()];
    (view.copy_contents(&mut data) == data.len()).then_some(data)
}

fn operate(scope: &mut v8::PinScope, args: &v8::FunctionCallbackArguments) -> Option<Vec<u8>> {
    match args.get(0).to_rust_string_lossy(scope).as_str() {
        "random" => {
            let count = args.get(1).uint32_value(scope)?;
            if count > 65536 {
                return None;
            }
            let mut data = vec![0; count as usize];
            SystemRandom::new().fill(&mut data).ok()?;
            Some(data)
        }
        "digest" => {
            let algorithm = match args.get(1).to_rust_string_lossy(scope).as_str() {
                "SHA-256" => &digest::SHA256,
                "SHA-384" => &digest::SHA384,
                "SHA-512" => &digest::SHA512,
                _ => return None,
            };
            Some(
                digest::digest(algorithm, &bytes(args.get(2))?)
                    .as_ref()
                    .to_vec(),
            )
        }
        op @ ("encrypt" | "decrypt") => {
            let key = bytes(args.get(1))?;
            let algorithm = match key.len() {
                16 => &aead::AES_128_GCM,
                32 => &aead::AES_256_GCM,
                _ => return None,
            };
            let key = aead::LessSafeKey::new(aead::UnboundKey::new(algorithm, &key).ok()?);
            let nonce = aead::Nonce::try_assume_unique_for_key(&bytes(args.get(2))?).ok()?;
            let aad = aead::Aad::from(bytes(args.get(3))?);
            let mut data = bytes(args.get(4))?;
            if op == "encrypt" {
                key.seal_in_place_append_tag(nonce, aad, &mut data).ok()?;
            } else {
                let len = key.open_in_place(nonce, aad, &mut data).ok()?.len();
                data.truncate(len);
            }
            Some(data)
        }
        _ => None,
    }
}

pub(super) fn crypto(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(data) = operate(scope, &args) else {
        super::throw_script(
            scope,
            &super::ScriptException::Named {
                name: "OperationError".into(),
                message: "Crypto operation failed".into(),
            },
        );
        return;
    };
    let len = data.len();
    let store = v8::ArrayBuffer::new_backing_store_from_vec(data).make_shared();
    let buffer = v8::ArrayBuffer::with_backing_store(scope, &store);
    if let Some(value) = v8::Uint8Array::new(scope, buffer, 0, len) {
        rv.set(value.into())
    }
}
