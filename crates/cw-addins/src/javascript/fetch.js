(function(native) {
  'use strict';
  class FetchHeaders {
    #headers;
    constructor(headers) { this.#headers = new Map(Object.entries(headers)); }
    get(key) { return this.#headers.get(String(key).toLowerCase()) ?? null; }
    has(key) { return this.#headers.has(String(key).toLowerCase()); }
    forEach(fn, self) { this.#headers.forEach((v,k) => fn.call(self,v,k,this)); }
    keys() { return this.#headers.keys(); }
    values() { return this.#headers.values(); }
    entries() { return this.#headers.entries(); }
    [Symbol.iterator]() { return this.entries(); }
  }
  class FetchResponse {
    #bytes;
    constructor(meta, bytes) {
      Object.assign(this, meta);
      this.headers = new FetchHeaders(meta.headers);
      this.#bytes = bytes;
    }
    get bodyUsed() { return this.#bytes === undefined; }
    #consume() {
      if (this.bodyUsed) throw new TypeError('Body already consumed');
      const data = this.#bytes;
      this.#bytes = undefined;
      return data;
    }
    async text() { return new TextDecoder().decode(this.#consume()); }
    async json() { return JSON.parse(await this.text()); }
    async arrayBuffer() { return this.#consume().buffer; }
  }
  let next = 0;
  globalThis.fetch = async function fetch(url, init = {}) {
    let {method = 'GET', headers = {}, body} = init;
    if (typeof body === 'string') body = new TextEncoder().encode(body);
    else if (body instanceof ArrayBuffer) body = new Uint8Array(body);
    else if (body != null && !(body instanceof Uint8Array)) throw new TypeError('Invalid body');
    const id = ++next;
    native.fetch(id, JSON.stringify({url:String(url),method,headers}), body);
    return new Promise((resolve, reject) => {
      const handle = native.schedule(() => {
        try {
          const response = native.fetch(id);
          if (response === undefined) return;
          resolve(new FetchResponse(JSON.parse(response[0]),response[1]));
        } catch (error) { reject(error); }
        native.cancel(handle);
      }, 10, true);
    });
  };
})
