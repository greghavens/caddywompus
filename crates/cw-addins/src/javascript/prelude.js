// Builds the global `cw` object of a JavaScript program's context from the host's class
// table, and the Node-compatibility `process` object.
//
// `native` holds the host functions: `schema(namespace)` (the class descriptors as JSON),
// `get`, `set`, `call` and `callStatic` (member access through the host's dispatch layer),
// `same` (object identity), `director(instance)` (the host side of an event handler), and
// the `cw` helpers (`terminate`, `getAutoTerminate`, `setAutoTerminate`, `doEvents`, `log`,
// `btoa`, `atob`, `scriptWorkingDirectory`, `getParameters`, `getResult`, `setResult`).
// The function returns the hooks the host keeps: `wrap` turns a native object handle into
// an instance of its class, and `notify` delivers an event to a handler instance.
(function (native, namespaces, processInfo) {
  'use strict';
  const HANDLE = Symbol('cw.handle');
  const DIRECTOR = Symbol('cw.director');
  const classes = new Map();

  function wrap(handle, objectType) {
    if (handle === null || handle === undefined) {
      return null;
    }
    const cls = classes.get(objectType) || classes.get('cw::core::Base');
    const instance = Object.create(cls.prototype);
    Object.defineProperty(instance, HANDLE, { value: handle });
    return instance;
  }

  function handleOf(value) {
    return value !== null && typeof value === 'object' ? value[HANDLE] : undefined;
  }

  function defineObjectClass(desc, base) {
    const cls = class {
      constructor() {
        throw new TypeError('No constructor defined');
      }
    };
    Object.defineProperty(cls, 'name', { value: desc.name });
    if (base) {
      Object.setPrototypeOf(cls, base);
      Object.setPrototypeOf(cls.prototype, base.prototype);
    }
    Object.defineProperty(cls, 'classType', {
      value: function classType() { return desc.classType; },
      writable: true, configurable: true,
    });
    Object.defineProperty(cls, 'cast', {
      value: function cast(arg) { return arg instanceof cls ? arg : null; },
      writable: true, configurable: true,
    });
    for (const member of desc.members) {
      if (member.kind === 'property') {
        const property = {
          get() { return native.get(this[HANDLE], member.name); },
          configurable: true,
          enumerable: true,
        };
        if (member.settable) {
          property.set = function (value) { native.set(this[HANDLE], member.name, value); };
        }
        Object.defineProperty(cls.prototype, member.name, property);
      } else if (member.kind === 'method') {
        Object.defineProperty(cls.prototype, member.name, {
          value: { [member.name](...args) { return native.call(this[HANDLE], member.name, args); } }[member.name],
          writable: true, configurable: true,
        });
      } else {
        Object.defineProperty(cls, member.name, {
          value: { [member.name](...args) { return native.callStatic(desc.classType, member.name, args); } }[member.name],
          writable: true, configurable: true,
        });
      }
    }
    if (desc.collection) {
      Object.defineProperty(cls.prototype, Symbol.iterator, {
        value: function* () {
          const count = native.get(this[HANDLE], 'count');
          for (let i = 0; i < count; i++) {
            yield native.call(this[HANDLE], 'item', [i]);
          }
        },
        writable: true, configurable: true,
      });
    }
    Object.defineProperty(cls.prototype, 'equals', {
      value: function equals(other) {
        const a = this[HANDLE];
        const b = handleOf(other);
        return b !== undefined && native.same(a, b);
      },
      writable: true, configurable: true,
    });
    return cls;
  }

  function defineEnum(desc) {
    const values = {};
    for (const [name, value] of desc.values) {
      values[name] = value;
      values[value] = name;
    }
    return Object.freeze(values);
  }

  function defineHandlerClass(desc) {
    const cls = class {
      constructor() {
        Object.defineProperty(this, DIRECTOR, { value: native.director(this) });
      }
      notify(args) {}
    };
    Object.defineProperty(cls, 'name', { value: desc.name });
    return cls;
  }

  const cw = {};
  for (const namespace of namespaces) {
    const target = {};
    for (const desc of JSON.parse(native.schema(namespace))) {
      let value;
      if (desc.kind === 'enum') {
        value = defineEnum(desc);
      } else if (desc.kind === 'handler') {
        value = defineHandlerClass(desc);
      } else {
        value = defineObjectClass(desc, desc.base ? classes.get(desc.base) : null);
        classes.set(desc.classType, value);
      }
      target[desc.name] = value;
    }
    cw[namespace] = target;
  }

  cw.terminate = function terminate() { native.terminate(); };
  Object.defineProperty(cw, 'autoTerminate', {
    get() { return native.getAutoTerminate(); },
    set(value) { native.setAutoTerminate(value); },
    enumerable: true,
  });
  cw.doEvents = function doEvents() { return native.doEvents(); };
  cw.log = function log(message) { native.log(String(message)); };
  cw.btoa = function btoa(...args) { return native.btoa(...args); };
  cw.atob = function atob(...args) { return native.atob(...args); };
  cw.scriptWorkingDirectory = function scriptWorkingDirectory() {
    return native.scriptWorkingDirectory();
  };
  Object.defineProperty(cw, 'parameters', {
    get() { return native.getParameters(); },
    enumerable: true,
  });
  Object.defineProperty(cw, 'result', {
    get() { return native.getResult(); },
    set(value) { native.setResult(value); },
    enumerable: true,
  });

  // All three forms share the same native permission and path checks.
  const files = {}, promises = {};
  for (const method of ['readFile', 'writeFile', 'appendFile', 'rename', 'copyFile',
                        'unlink', 'mkdir', 'rmdir', 'readdir']) {
    const sync = (path, argument) => {
      if (typeof path !== 'string') throw new TypeError('expected a file path');
      if (method === 'writeFile') {
        if (typeof argument !== 'string' && !(argument instanceof Uint8Array))
          throw new TypeError('expected text or bytes');
      } else if (method === 'appendFile' || method === 'rename' || method === 'copyFile') {
        if (typeof argument !== 'string') throw new TypeError('expected a string');
      } else if (method !== 'readFile' || typeof argument !== 'string') {
        argument = undefined;
      }
      return native.file(method, path, argument);
    };
    files[method + 'Sync'] = sync;
    promises[method] = async (...args) => sync(...args);
    files[method] = (...args) => {
      const done = args.pop();
      if (typeof done !== 'function') throw new TypeError('expected a callback');
      promises[method](...args).then(result => done(null, result), error => done(error));
    };
  }
  cw.fsPromises = Object.freeze(promises);
  files.promises = cw.fsPromises;
  cw.fs = Object.freeze(files);
  const secret = (op, key, value = "") => {
    if (typeof key !== "string" || typeof value !== "string") throw new TypeError("Expected a string");
    return native.secret(op, key, value);
  };
  let authPending;
  cw.auth = Object.freeze({
    authorize(options) {
      return new Promise((resolve, reject) => {
        native.auth("start", JSON.stringify(options));
        const timer = native.schedule(() => {
          try {
            const result = native.auth("poll");
            if (result === undefined) return;
            resolve(JSON.parse(result));
          } catch (error) { reject(error); }
          native.cancel(timer);
          authPending = undefined;
        }, 25, true);
        authPending = { timer, reject };
      });
    },
    cancel() {
      if (!authPending) return;
      native.cancel(authPending.timer);
      native.auth("cancel");
      try { native.auth("poll"); } catch (error) { authPending.reject(error); }
      authPending = undefined;
    }
  });
  cw.secrets = Object.freeze({
    async get(key) { return secret("get", key); },
    async set(key, value) {
      if (typeof value !== "string") throw new TypeError("Expected a string");
      return secret("set", key, value);
    },
    async delete(key) { return secret("delete", key); }
  });

  globalThis.cw = cw;
  globalThis.process = Object.freeze({
    title: processInfo.title,
    platform: processInfo.platform,
    version: 'v' + processInfo.node,
    versions: Object.freeze({ node: processInfo.node }),
    env: Object.freeze({}),
  });
  globalThis.btoa = function btoa(...args) { return native.globalBtoa(...args); };
  globalThis.atob = function atob(...args) { return native.globalAtob(...args); };

  return {
    wrap,
    handleOf,
    directorOf(value) {
      return value !== null && typeof value === 'object' ? value[DIRECTOR] : undefined;
    },
    notify(instance, args) { instance.notify(args); },
  };
})
