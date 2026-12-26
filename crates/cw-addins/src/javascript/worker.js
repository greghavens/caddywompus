(function(native) {
  'use strict';
  let next = 0;
  class Worker {
    #id = ++next;
    #timer;
    onmessage = null;
    onerror = null;
    constructor(source) {
      if (arguments.length !== 1) throw new TypeError('Expected one worker script');
      native.worker(this.#id, 'start', String(source));
      this.#timer = native.schedule(() => this.#poll(), 10, true);
    }
    postMessage(message) {
      if (this.#timer === undefined) return;
      if (ArrayBuffer.isView(message)) message = new Uint8Array(message.buffer, message.byteOffset, message.byteLength);
      else if (message instanceof ArrayBuffer) message = new Uint8Array(message);
      else if (typeof message !== 'string') throw new TypeError('Expected text or a buffer');
      native.worker(this.#id, 'post', message);
    }
    terminate() {
      if (this.#timer === undefined) return;
      native.cancel(this.#timer);
      this.#timer = undefined;
      native.worker(this.#id, 'stop');
    }
    #poll() {
      for (let i = 0; i < 32 && this.#timer !== undefined; ++i) {
        let data;
        try { data = native.worker(this.#id, 'poll'); }
        catch (error) { this.onerror?.({message:error.message}); continue; }
        if (data === undefined) return;
        if (data === null) { this.terminate(); return; }
        this.onmessage?.({data});
      }
    }
  }
  globalThis.Worker = Worker;
})
