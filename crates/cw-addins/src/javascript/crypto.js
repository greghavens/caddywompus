(function(native) {
  'use strict';
  const Bytes = Uint8Array;
  const freeze = Object.freeze;
  const define = Object.defineProperties;
  const byteLength = Function.call.bind(Object.getOwnPropertyDescriptor(
    Object.getPrototypeOf(Bytes.prototype), 'byteLength').get);
  const material = new WeakMap();
  const store = material.set.bind(material), lookup = material.get.bind(material);
  const has = Function.call.bind(Array.prototype.includes);
  function fail(name) {
    const error = new Error(name);
    error.name = name;
    throw error;
  }
  function bytes(value) {
    if (value instanceof ArrayBuffer) return new Bytes(value);
    if (!ArrayBuffer.isView(value)) throw new TypeError('Expected a buffer');
    return new Bytes(value.buffer, value.byteOffset, value.byteLength);
  }
  function algorithmName(algorithm) {
    return String(typeof algorithm === 'string' ? algorithm : algorithm.name).toUpperCase();
  }
  const token = {};
  class CryptoKey {
    constructor(id, data, extractable, usages) {
      if (id !== token) throw new TypeError('Illegal constructor');
      const list = [...usages];
      if (!list.length || list.some(item => item !== 'encrypt' && item !== 'decrypt')) fail('SyntaxError');
      define(this, {
        type: {value:'secret'},
        algorithm: {value:freeze({name:'AES-GCM', length:byteLength(data) * 8})},
        extractable: {value:!!extractable},
        usages: {value:freeze(list)}
      });
      store(this, data);
      freeze(this);
    }
  }
  freeze(CryptoKey.prototype);
  function keyData(key, usage) {
    const data = lookup(key);
    if (!data || !(usage ? has(key.usages, usage) : key.extractable)) fail('InvalidAccessError');
    return data;
  }
  function cipher(op, algorithm, key, input) {
    if (algorithmName(algorithm) !== 'AES-GCM') fail('NotSupportedError');
    if ((algorithm.tagLength ?? 128) !== 128) fail('OperationError');
    const iv = bytes(algorithm.iv);
    const aad = bytes(algorithm.additionalData ?? new Bytes());
    return native.crypto(op, keyData(key, op), iv, aad, bytes(input)).buffer;
  }
  const subtle = freeze({
    async digest(algorithm, input) {
      const name = algorithmName(algorithm);
      if (!has(['SHA-256','SHA-384','SHA-512'], name)) fail('NotSupportedError');
      return native.crypto('digest', name, bytes(input)).buffer;
    },
    async generateKey(algorithm, extractable, usages) {
      if (algorithmName(algorithm) !== 'AES-GCM') fail('NotSupportedError');
      const length = algorithm.length;
      if (length !== 128 && length !== 256) fail('OperationError');
      return new CryptoKey(token, native.crypto('random', length / 8), extractable, usages);
    },
    async importKey(format, input, algorithm, extractable, usages) {
      if (format !== 'raw' || algorithmName(algorithm) !== 'AES-GCM') fail('NotSupportedError');
      const data = new Bytes(bytes(input));
      if (byteLength(data) !== 16 && byteLength(data) !== 32) fail('DataError');
      return new CryptoKey(token, data, extractable, usages);
    },
    async exportKey(format, key) {
      if (format !== 'raw') fail('NotSupportedError');
      return new Bytes(keyData(key)).buffer;
    },
    async encrypt(algorithm, key, input) { return cipher('encrypt', algorithm, key, input); },
    async decrypt(algorithm, key, input) { return cipher('decrypt', algorithm, key, input); }
  });
  globalThis.CryptoKey = CryptoKey;
  globalThis.crypto = freeze({
    subtle,
    getRandomValues(view) {
      if (!ArrayBuffer.isView(view) || view instanceof DataView ||
          (typeof Float16Array !== "undefined" && view instanceof Float16Array) ||
          view instanceof Float32Array || view instanceof Float64Array) fail('TypeMismatchError');
      const data = bytes(view);
      if (data.byteLength > 65536) fail('QuotaExceededError');
      data.set(native.crypto('random', data.byteLength));
      return view;
    },
    randomUUID() {
      const data = native.crypto('random', 16);
      data[6] = (data[6] & 15) | 64;
      data[8] = (data[8] & 63) | 128;
      return Array.from(data, (n,i) => (has([4,6,8,10],i) ? '-' : '') + n.toString(16).padStart(2,'0')).join('');
    }
  });
})
