(function(native) {
  'use strict';
  const timer = repeat => (callback, delay, ...args) =>
    native.schedule(typeof callback === 'function' ? () => callback(...args) : callback, delay, repeat);
  globalThis.setTimeout = timer(false);
  globalThis.setInterval = timer(true);
  globalThis.clearTimeout = globalThis.clearInterval = id => native.cancel(id);
  class TextEncoder {
    get encoding() { return 'utf-8'; }
    encode(text = '') { return native.encode(String(text)); }
  }
  let nextDecoder = 0;
  class TextDecoder {
    #id = ++nextDecoder;
    #encoding; #fatal; #ignore;
    constructor(label = 'utf-8', options = {}) {
      this.#encoding = native.decode(String(label));
      this.#fatal = !!options.fatal;
      this.#ignore = !!options.ignoreBOM;
    }
    get encoding() { return this.#encoding; }
    get fatal() { return this.#fatal; }
    get ignoreBOM() { return this.#ignore; }
    decode(input = new Uint8Array(), options = {}) {
      let bytes;
      if (ArrayBuffer.isView(input)) bytes = new Uint8Array(input.buffer, input.byteOffset, input.byteLength);
      else if (input instanceof ArrayBuffer) bytes = new Uint8Array(input);
      else throw new TypeError('expected a byte buffer');
      return native.decode(this.#encoding, bytes, this.#id, !!options.stream, this.#fatal, this.#ignore);
    }
  }

  const pairs = new WeakMap(), writers = new WeakMap(), parts = new WeakMap();
  const parseQuery = s => JSON.parse(native.url('parseQuery', String(s).replace(/^\?/, '')));
  function update(params) {
    const write = writers.get(params);
    if (write) write(params.toString());
  }
  class URLSearchParams {
    constructor(init = '') {
      if (typeof init !== 'object' || init === null) pairs.set(this, parseQuery(init));
      else {
        const items = init[Symbol.iterator] ? init : Object.entries(init);
        pairs.set(this, Array.from(items, item => {
          const data = Array.from(item, String);
          if (data.length !== 2) throw new TypeError('expected a name and a value');
          return data;
        }));
      }
    }
    get size() { return pairs.get(this).length; }
    append(name, value) { pairs.get(this).push([String(name), String(value)]); update(this); }
    delete(name, value) {
      const items = pairs.get(this);
      for (let i=items.length-1; i>=0; --i) {
        if (items[i][0] === String(name) && (value === undefined || items[i][1] === String(value))) items.splice(i,1);
      }
      update(this);
    }
    get(name) { return pairs.get(this).find(([k]) => k === String(name))?.[1] ?? null; }
    getAll(name) { return pairs.get(this).filter(([k]) => k === String(name)).map(p => p[1]); }
    has(name, value) { return value === undefined ? this.get(name) !== null : this.getAll(name).includes(String(value)); }
    set(name, value) {
      name = String(name); value = String(value);
      const items = pairs.get(this);
      const first = items.findIndex(p => p[0] === name);
      if (first < 0) return this.append(name, value);
      items[first][1] = value;
      for (let i=items.length-1; i>first; --i) if (items[i][0] === name) items.splice(i, 1);
      update(this);
    }
    sort() { pairs.get(this).sort(([a],[b]) => a < b ? -1 : a > b ? 1 : 0); update(this); }
    *entries() { for (const pair of pairs.get(this)) yield pair.slice(); }
    *keys() { for (const [key] of pairs.get(this)) yield key; }
    *values() { for (const [,value] of pairs.get(this)) yield value; }
    [Symbol.iterator]() { return this.entries(); }
    forEach(fn, receiver) { for (const [k,v] of this) fn.call(receiver,v,k,this); }
    toString() { return native.url('query',JSON.stringify(pairs.get(this))); }
  }
  class URL {
    #params;
    constructor(input, base) {
      const data = JSON.parse(native.url(base === undefined ? 'parse' : 'relative',String(input),String(base)));
      parts.set(this,data);
      this.#params = new URLSearchParams(data.search);
      writers.set(this.#params, value => {
        parts.set(this,JSON.parse(native.url('search',this.href,value ? '?' + value : '')));
      });
    }
    get searchParams() { return this.#params; }
    get origin() { return parts.get(this).origin; }
    toString() { return this.href; }
    toJSON() { return this.href; }
  }
  for (const name of ['href','protocol','username','password','host','hostname','port','pathname','search','hash']) {
    Object.defineProperty(URL.prototype,name,{
      enumerable:true, configurable:true,
      get() { return parts.get(this)[name]; },
      set(value) {
        const raw = name === 'href' ? native.url('parse',String(value)) : native.url(name,this.href,String(value));
        const data = JSON.parse(raw);
        parts.set(this,data);
        if (name === 'href' || name === 'search') pairs.set(this.searchParams,parseQuery(data.search));
      },
    });
  }
  Object.assign(globalThis,{TextEncoder,TextDecoder,URL,URLSearchParams});
})
