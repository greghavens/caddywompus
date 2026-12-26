(function(native, href) {
  'use strict';
  globalThis.self = globalThis;
  globalThis.location = Object.freeze({href});
  globalThis.onmessage = null;
  globalThis.close = () => native.post();
  globalThis.postMessage = function(message) {
    if (ArrayBuffer.isView(message)) message = new Uint8Array(message.buffer, message.byteOffset, message.byteLength);
    else if (message instanceof ArrayBuffer) message = new Uint8Array(message);
    else if (typeof message !== 'string') throw new TypeError('Expected text or a buffer');
    native.post(message);
  };
  globalThis.atob = native.globalAtob;
  globalThis.btoa = native.globalBtoa;
  return data => globalThis.onmessage?.({data});
})
