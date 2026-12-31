import { describe, expect, it } from 'vitest';

import {
  EXCHANGE_HEADER,
  type Fetch,
  httpChannel,
  KERNEL_ENDPOINT,
  RELEASE_ENDPOINT,
  SESSION_HEADER,
  STOP_ENDPOINT,
} from './http-transport';
import { EXCHANGE_COMMAND, type Invoke, ipcChannel, STOP_COMMAND } from './ipc-transport';
import { KernelAbiError, KernelDied, KernelInstance, kernelExports, PanicRecorder } from './kernel-instance';
import { abortable, randomSessionId, SessionTransport } from './session-transport';
import { TransportError } from './transport';
import type { FromWorker, ToWorker } from './worker-messages';
import { decodeUtf8, unsigned, unsignedFunction } from './wasm-exports';
import { type WorkerPort, WorkerTransport } from './worker-transport';

const REQUEST = new TextEncoder().encode('{"id":1}');

/** The transport over HTTP with `fetch`, as the web app creates it. */
function httpTransport(fetch: Fetch, newSession: () => string): SessionTransport {
  return new SessionTransport(httpChannel(fetch), newSession);
}

describe('randomSessionId', () => {
  it('draws 128 bits as 32 lowercase hexadecimal digits', () => {
    expect(randomSessionId()).toMatch(/^[0-9a-f]{32}$/);
  });

  it('draws a different id each time', () => {
    const ids = new Set(Array.from({ length: 100 }, () => randomSessionId()));
    expect(ids.size).toBe(100);
  });
});

describe('SessionTransport over HTTP', () => {
  it('posts the request with the session header', async () => {
    const calls: { url: string; init: RequestInit }[] = [];
    const transport = httpTransport(
      (url, init) => {
        calls.push({ url, init });
        return Promise.resolve(new Response(new Uint8Array([1, 2, 3])));
      },
      () => 'session-1',
    );
    const reply = await transport.exchange(REQUEST);
    expect(new Uint8Array(reply)).toEqual(new Uint8Array([1, 2, 3]));
    expect(calls[0]?.url).toBe(KERNEL_ENDPOINT);
    expect(calls[0]?.init.method).toBe('POST');
    expect(new Headers(calls[0]?.init.headers).get(SESSION_HEADER)).toBe('session-1');
  });

  it('retires old sessions on renewal and disposal even if the release does not reach the server', async () => {
    const calls: { url: string; init: RequestInit }[] = [];
    let next = 0;
    const transport = httpTransport(
      (url, init) => {
        calls.push({ url, init });
        if (url === RELEASE_ENDPOINT) return Promise.reject(new TypeError('offline'));
        return Promise.resolve(new Response(new Uint8Array(0)));
      },
      () => `session-${next++}`,
    );
    await transport.exchange(REQUEST);
    transport.renewSession();
    await transport.exchange(REQUEST);
    transport.dispose();
    transport.dispose();
    expect(
      calls.map(({ url, init }) => {
        const headers = new Headers(init.headers);
        return [url, headers.get(SESSION_HEADER), headers.get(EXCHANGE_HEADER), init.keepalive];
      }),
    ).toEqual([
      [KERNEL_ENDPOINT, 'session-0', '1', undefined],
      [RELEASE_ENDPOINT, 'session-0', '1', true],
      [KERNEL_ENDPOINT, 'session-1', '2', undefined],
      [RELEASE_ENDPOINT, 'session-1', '2', true],
    ]);
  });

  it('numbers its exchanges and stops the pending one', async () => {
    const calls: { url: string; headers: Headers }[] = [];
    const replies: ((response: Response) => void)[] = [];
    const transport = httpTransport(
      (url, init) => {
        calls.push({ url, headers: new Headers(init.headers) });
        if (url === STOP_ENDPOINT) {
          return Promise.resolve(new Response(null, { status: 204 }));
        }
        return new Promise((resolve) => {
          replies.push(resolve);
        });
      },
      () => 'session-1',
    );
    transport.cancel();
    expect(calls).toEqual([]);
    const first = transport.exchange(REQUEST);
    replies[0]?.(new Response(new Uint8Array(0)));
    await first;
    const second = transport.exchange(REQUEST);
    transport.cancel();
    replies[1]?.(new Response(new Uint8Array([7])));
    expect(new Uint8Array(await second)).toEqual(new Uint8Array([7]));
    expect(calls.map((call) => [call.url, call.headers.get(EXCHANGE_HEADER)])).toEqual([
      [KERNEL_ENDPOINT, '1'],
      [KERNEL_ENDPOINT, '2'],
      [STOP_ENDPOINT, '2'],
    ]);
    expect(calls[2]?.headers.get(SESSION_HEADER)).toBe('session-1');
    transport.cancel();
    expect(calls).toHaveLength(3);
  });

  it('lets the exchange end by itself when the stop does not arrive', async () => {
    const replies: ((response: Response) => void)[] = [];
    const transport = httpTransport(
      (url) =>
        url === STOP_ENDPOINT
          ? Promise.reject(new TypeError('offline'))
          : new Promise((resolve) => {
              replies.push(resolve);
            }),
      () => 's',
    );
    const pending = transport.exchange(REQUEST);
    transport.cancel();
    replies[0]?.(new Response(new Uint8Array([1])));
    expect(new Uint8Array(await pending)).toEqual(new Uint8Array([1]));
  });

  it('turns an error status into an unreachable kernel', async () => {
    const transport = httpTransport(
      () => Promise.resolve(new Response(null, { status: 502 })),
      () => 's',
    );
    await expect(transport.exchange(REQUEST)).rejects.toMatchObject({ failure: 'unreachable' });
  });

  it('turns a network error into an unreachable kernel', async () => {
    const transport = httpTransport(
      () => Promise.reject(new TypeError('offline')),
      () => 's',
    );
    await expect(transport.exchange(REQUEST)).rejects.toBeInstanceOf(TransportError);
  });
});

describe('SessionTransport over IPC', () => {
  /** A call of a command as the double recorded it. */
  interface Call {
    readonly command: string;
    readonly args: Uint8Array<ArrayBuffer> | Record<string, unknown>;
    readonly headers: Record<string, string> | undefined;
  }

  /** An `invoke` that records its calls and answers each by `answer`. */
  function recording(answer: (call: Call) => Promise<unknown>): { invoke: Invoke; calls: Call[] } {
    const calls: Call[] = [];
    const invoke: Invoke = (command, args, options) => {
      const call = { command, args, headers: options?.headers };
      calls.push(call);
      return answer(call);
    };
    return { invoke, calls };
  }

  it('sends the request as raw body with the session and the number of the exchange as headers', async () => {
    const { invoke, calls } = recording(() => Promise.resolve(new Uint8Array([4, 5]).buffer));
    const transport = new SessionTransport(ipcChannel(invoke), () => 'session-1');
    const reply = await transport.exchange(REQUEST);
    expect(new Uint8Array(reply)).toEqual(new Uint8Array([4, 5]));
    expect(calls).toEqual([
      { command: EXCHANGE_COMMAND, args: REQUEST, headers: { [SESSION_HEADER]: 'session-1', [EXCHANGE_HEADER]: '1' } },
    ]);
  });

  it('stops the pending exchange with a command of its own', async () => {
    const replies: ((reply: ArrayBuffer) => void)[] = [];
    const { invoke, calls } = recording((call) =>
      call.command === STOP_COMMAND
        ? Promise.resolve(null)
        : new Promise((resolve) => {
            replies.push(resolve);
          }),
    );
    const transport = new SessionTransport(ipcChannel(invoke), () => 'session-1');
    const pending = transport.exchange(REQUEST);
    transport.cancel();
    replies[0]?.(new Uint8Array([9]).buffer);
    expect(new Uint8Array(await pending)).toEqual(new Uint8Array([9]));
    expect(calls[1]).toEqual({
      command: STOP_COMMAND,
      args: { session: 'session-1', exchange: 1 },
      headers: undefined,
    });
  });

  it('turns an error of the command into an unreachable kernel', async () => {
    const { invoke } = recording(() => Promise.reject(new Error('no such command')));
    const transport = new SessionTransport(ipcChannel(invoke), () => 's');
    await expect(transport.exchange(REQUEST)).rejects.toMatchObject({ failure: 'unreachable' });
  });

  it('turns a reply that is no bytes into an unreachable kernel', async () => {
    const { invoke } = recording(() => Promise.resolve('text'));
    const transport = new SessionTransport(ipcChannel(invoke), () => 's');
    await expect(transport.exchange(REQUEST)).rejects.toMatchObject({ failure: 'unreachable' });
  });

  it('rejects the pending exchange as unreachable when disposed, though the command cannot be aborted', async () => {
    const { invoke } = recording(() => new Promise(() => {}));
    const transport = new SessionTransport(ipcChannel(invoke), () => 's');
    const pending = transport.exchange(REQUEST);
    transport.dispose();
    await expect(pending).rejects.toMatchObject({ failure: 'unreachable' });
  });
});

describe('abortable', () => {
  it('resolves and rejects as the promise does while the signal holds', async () => {
    const signal = new AbortController().signal;
    expect(await abortable(Promise.resolve(3), signal)).toBe(3);
    await expect(abortable(Promise.reject(new Error('e')), signal)).rejects.toThrow('e');
  });

  it('rejects as unreachable at once with a signal that aborted before', async () => {
    const controller = new AbortController();
    controller.abort();
    await expect(abortable(Promise.resolve(3), controller.signal)).rejects.toBeInstanceOf(TransportError);
  });
});

/** A worker double that answers by a handler and records what it was sent. */
class FakeWorker implements WorkerPort {
  readonly received: ToWorker[] = [];
  terminated = false;
  #listener: ((event: MessageEvent<FromWorker>) => void) | null = null;

  constructor(readonly respond: (message: ToWorker, worker: FakeWorker) => void) {}

  postMessage(message: ToWorker): void {
    this.received.push(message);
    queueMicrotask(() => this.respond(message, this));
  }

  addEventListener(type: 'message' | 'error', listener: (event: MessageEvent<FromWorker>) => void): void {
    if (type === 'message') {
      this.#listener = listener;
    }
  }

  send(message: FromWorker): void {
    this.#listener?.(new MessageEvent('message', { data: message }));
  }

  terminate(): void {
    this.terminated = true;
  }
}

/** A worker that starts and echoes every request, or dies on the given number of requests. */
function echoWorker(dieOn: ReadonlySet<number> = new Set()) {
  let requests = 0;
  return (message: ToWorker, worker: FakeWorker) => {
    if (message.type === 'start') {
      worker.send({ type: 'ready', build: 'b1' });
      return;
    }
    requests++;
    worker.send(dieOn.has(requests) ? { type: 'died', detail: 'panic' } : { type: 'reply', bytes: message.bytes });
  };
}

describe('WorkerTransport', () => {
  it('starts a worker on the first exchange and passes the request', async () => {
    const workers: FakeWorker[] = [];
    const transport = new WorkerTransport(() => {
      const worker = new FakeWorker(echoWorker());
      workers.push(worker);
      return worker;
    }, '/kernel.wasm');
    const reply = await transport.exchange(REQUEST);
    expect(new Uint8Array(reply)).toEqual(REQUEST);
    expect(workers).toHaveLength(1);
    expect(workers[0]?.received[0]).toEqual({ type: 'start', wasmUrl: '/kernel.wasm' });
    expect(transport.build).toBe('b1');
  });

  it('reports a panic as a lost session and starts a new worker afterwards', async () => {
    const workers: FakeWorker[] = [];
    const transport = new WorkerTransport(() => {
      const worker = new FakeWorker(echoWorker(workers.length === 0 ? new Set([1]) : new Set()));
      workers.push(worker);
      return worker;
    }, '/kernel.wasm');
    await expect(transport.exchange(REQUEST)).rejects.toMatchObject({ failure: 'sessionLost', detail: 'panic' });
    expect(workers[0]?.terminated).toBe(true);
    await transport.exchange(REQUEST);
    expect(workers).toHaveLength(2);
  });

  it('ends the worker when cancelled', async () => {
    const workers: FakeWorker[] = [];
    const transport = new WorkerTransport(() => {
      const worker = new FakeWorker((message, self) => {
        if (message.type === 'start') {
          self.send({ type: 'ready', build: 'b' });
        }
      });
      workers.push(worker);
      return worker;
    }, '/kernel.wasm');
    const pending = transport.exchange(REQUEST);
    await new Promise((resolve) => setTimeout(resolve, 0));
    transport.cancel();
    await expect(pending).rejects.toMatchObject({ failure: 'cancelled' });
    expect(workers[0]?.terminated).toBe(true);
  });

  it('reports a module that does not load as unreachable', async () => {
    const transport = new WorkerTransport(
      () => new FakeWorker((message, self) => self.send({ type: 'failed', detail: `no ${message.type}` })),
      '/missing.wasm',
    );
    await expect(transport.exchange(REQUEST)).rejects.toMatchObject({ failure: 'unreachable', detail: 'no start' });
  });
});

/** Exports of a module double: requests are echoed with a prefix byte; a request of length 0 traps. */
function fakeExports(memory: WebAssembly.Memory, panics: PanicRecorder) {
  const REQUEST_AT = 64;
  const REPLY_AT = 1024;
  const BUILD_AT = 2048;
  const build = new TextEncoder().encode('commit-1');
  new Uint8Array(memory.buffer, BUILD_AT, build.length).set(build);
  let replyLength = 0;
  const exports: WebAssembly.Exports = {
    memory,
    pm_alloc: () => REQUEST_AT,
    pm_request: (ptr: number, len: number) => {
      if (len === 0) {
        const message = new TextEncoder().encode('empty request');
        new Uint8Array(memory.buffer, 0, message.length).set(message);
        panics.record(0, message.length);
        throw new WebAssembly.RuntimeError('unreachable');
      }
      const bytes = new Uint8Array(memory.buffer);
      bytes[REPLY_AT] = 0xff;
      bytes.copyWithin(REPLY_AT + 1, ptr, ptr + len);
      replyLength = len + 1;
      return replyLength;
    },
    pm_reply: () => REPLY_AT,
    pm_build: () => BUILD_AT,
    pm_build_len: () => build.length,
  };
  return exports;
}

/** A kernel instance on the module double. */
function instance(): KernelInstance {
  const memory = new WebAssembly.Memory({ initial: 1 });
  const panics = new PanicRecorder();
  panics.attach(memory);
  return new KernelInstance(kernelExports(fakeExports(memory, panics)), panics);
}

describe('KernelInstance', () => {
  it('supplies a monotonic millisecond clock to the solver', () => {
    const clock = new PanicRecorder().imports().env?.pm_now;
    if (typeof clock !== 'function') throw new Error('Missing clock import');
    const before = performance.now();
    const reading: unknown = clock();
    expect(reading).toBeGreaterThanOrEqual(before);
    expect(reading).toBeLessThanOrEqual(performance.now());
  });

  it('copies the request in and the reply out', () => {
    const kernel = instance();
    expect(Array.from(new Uint8Array(kernel.request(new Uint8Array([1, 2]))))).toEqual([0xff, 1, 2]);
    expect(kernel.build).toBe('commit-1');
  });

  it('dies with the message of a panic and stays dead', () => {
    const kernel = instance();
    expect(() => kernel.request(new Uint8Array(0))).toThrow(new KernelDied('empty request'));
    expect(() => kernel.request(new Uint8Array([1]))).toThrow(KernelDied);
  });

  it('rejects a module without the ABI', () => {
    expect(() => kernelExports({ memory: new WebAssembly.Memory({ initial: 1 }) })).toThrow(KernelAbiError);
    expect(() => kernelExports({})).toThrow(KernelAbiError);
  });
});

/**
 * A module with one exported function `address` that returns the i32 with the bits of 0x80000010, an address just above
 * 2 GiB: the magic number and version, a type () -> i32, one function of it, its export, and its body `i32.const`.
 */
const HIGH_ADDRESS_MODULE = new Uint8Array(
  [
    [0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00],
    [0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7f],
    [0x03, 0x02, 0x01, 0x00],
    [0x07, 0x0b, 0x01, 0x07, ...new TextEncoder().encode('address'), 0x00, 0x00],
    [0x0a, 0x0a, 0x01, 0x08, 0x00, 0x41, 0x90, 0x80, 0x80, 0x80, 0x78, 0x0b],
  ].flat(),
);

describe('the exports of a WebAssembly module', () => {
  it('give an address above 2 GiB as the module means it', async () => {
    const { instance: module } = await WebAssembly.instantiate(HIGH_ADDRESS_MODULE);
    expect(unsignedFunction(module.exports, 'address')?.()).toBe(0x80000010);
  });

  it('are none where the module exports no function of the name', () => {
    expect(unsignedFunction({}, 'address')).toBeNull();
    expect(unsignedFunction({ address: new WebAssembly.Memory({ initial: 1 }) }, 'address')).toBeNull();
  });

  it('keep what is unsigned already', () => {
    expect([0, 1, 0x7fffffff, 0x80000000, -1].map(unsigned)).toEqual([0, 1, 0x7fffffff, 0x80000000, 0xffffffff]);
  });

  it('hold texts in UTF-8', () => {
    const memory = new WebAssembly.Memory({ initial: 1 });
    const text = new TextEncoder().encode('Größe');
    new Uint8Array(memory.buffer, 8, text.length).set(text);
    expect(decodeUtf8(memory, 8, text.length)).toBe('Größe');
  });

  it('reach the instance of the kernel', () => {
    const memory = new WebAssembly.Memory({ initial: 1 });
    const exports = kernelExports({ ...fakeExports(memory, new PanicRecorder()), pm_reply: () => -0x7ffffff0 });
    expect(exports.pm_reply()).toBe(0x80000010);
  });
});
