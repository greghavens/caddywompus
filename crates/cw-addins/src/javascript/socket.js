(function(native) {
  'use strict';
  let next = 0;
  class WebSocket {
    #id = ++next;
    #state = 0;
    #amount = 0;
    #protocol = '';
    #url;
    #listeners = new Map();
    #timer;
    onopen = null; onmessage = null; onclose = null; onerror = null;
    binaryType = 'arraybuffer';
    constructor(url, protocols = []) {
      if (typeof protocols === 'string') protocols = [protocols];
      if (!Array.isArray(protocols) || new Set(protocols).size !== protocols.length ||
          protocols.some(p => typeof p !== 'string' || !/^[a-zA-Z0-9!#$%&'*+.^_|~\x60-]+$/.test(p)))
        throw new SyntaxError('Invalid WebSocket protocols');
      this.#url = native.socket(this.#id, 'open', String(url), JSON.stringify(protocols));
      this.#timer = native.schedule(() => this.#poll(), 10, true);
    }
    get readyState() { return this.#state; }
    get url() { return this.#url; }
    get bufferedAmount() { return this.#amount; }
    get protocol() { return this.#protocol; }
    get extensions() { return ''; }
    addEventListener(type, fn) {
      if (!this.#listeners.has(type)) this.#listeners.set(type, new Set());
      this.#listeners.get(type).add(fn);
    }
    removeEventListener(type, fn) { this.#listeners.get(type)?.delete(fn); }
    #emit(type, details) {
      const event = {type, target: this, ...details};
      const listeners = this.#listeners.get(type);
      const handlers = [this['on'+type], ...(listeners || [])];
      for (const fn of handlers) {
        try { if (typeof fn === 'function') fn.call(this, event); }
        catch (error) { native.log(String(error)); }
      }
    }
    #poll() {
      for (let i = 0; i < 32; ++i) {
        let event;
        try { event = native.socket(this.#id, 'poll'); }
        catch (error) {
          native.cancel(this.#timer);
          this.#state = 3;
          this.#emit('error', {message:error.message});
          this.#emit('close', {code:1006, reason:'', wasClean:false});
          return;
        }
        if (event === undefined) return;
        const [type, value, reason] = typeof event === 'string' ? JSON.parse(event) : ['message', event];
        if (type === 'sent') this.#amount -= value;
        if (type === 'open' && this.#state === 0) {
          this.#state = 1;
          this.#protocol = value;
          this.#emit('open');
        }
        if (type === 'message') this.#emit(type, {data:value});
        if (type === 'close') {
          native.cancel(this.#timer);
          this.#state = 3;
          this.#emit(type, {code:value, reason, wasClean:true});
          return;
        }
      }
    }
    send(data) {
      if (this.#state !== 1) throw new Error('WebSocket is not open');
      if (ArrayBuffer.isView(data)) data = new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
      else if (data instanceof ArrayBuffer) data = new Uint8Array(data);
      else if (typeof data !== 'string') throw new TypeError('Invalid message');
      this.#amount += Number(native.socket(this.#id, 'send', data));
    }
    close(code = 1000, reason = '') {
      if (!Number.isInteger(code) || (code !== 1000 && (code < 3000 || code > 4999))) throw new RangeError('Invalid close code');
      reason = String(reason);
      if (native.encode(reason).length > 123) throw new RangeError('Reason too long');
      if (this.#state >= 2) return;
      native.socket(this.#id, 'close', code, reason);
      this.#state = 2;
    }
  }
  for (const [value, name] of ['CONNECTING','OPEN','CLOSING','CLOSED'].entries()) {
    Object.defineProperty(WebSocket, name, {value});
    Object.defineProperty(WebSocket.prototype, name, {value});
  }
  globalThis.WebSocket = WebSocket;
})
