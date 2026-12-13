import { describe, expect, it } from 'vitest';

import { isUnlocated } from '../kernel-client';
import {
  EarlierAbiError,
  earlierAnswer,
  EarlierDied,
  type EarlierExports,
  earlierExports,
  EarlierInstance,
} from './earlier-instance';
import { EarlierKernel, type EarlierWorkerPort } from './earlier-kernel';
import type { FromEarlierWorker, ToEarlierWorker } from './earlier-messages';
import { locateWith } from './locate';

/** The address the fake module puts a request and its reply at. */
const AT = 64;

/**
 * The exports of a module that answers every request with the envelope of `header`, traps where `header` is none,
 * and records the requests it was given.
 */
function fakeExports(header: string | null, requests: string[]): EarlierExports {
  const memory = new WebAssembly.Memory({ initial: 1 });
  let replyLength = 0;
  return {
    memory,
    fw_alloc: () => AT,
    fw_request: (ptr, len) => {
      requests.push(new TextDecoder().decode(new Uint8Array(memory.buffer, ptr, len)));
      if (header === null) {
        throw new WebAssembly.RuntimeError('unreachable');
      }
      const bytes = new TextEncoder().encode(header);
      new DataView(memory.buffer, AT).setUint32(0, bytes.length, true);
      new Uint8Array(memory.buffer, AT + 4, bytes.length).set(bytes);
      replyLength = 4 + bytes.length;
      return replyLength;
    },
    fw_reply: () => AT,
    fw_commit: () => {
      new Uint8Array(memory.buffer, 0, 3).set(new TextEncoder().encode('abc'));
      return 0;
    },
    fw_commit_len: () => 3,
  };
}

describe('EarlierInstance', () => {
  it('sends a message as the request of the earlier kernel and reads the answer from the envelope', () => {
    const requests: string[] = [];
    const header = '{"ok":true,"result":{"kind":"part"},"ms":3}';
    const instance = new EarlierInstance(fakeExports(header, requests), () => null);
    expect(instance.request({ type: 'locate', part: { features: [] } })).toEqual({
      ok: true,
      result: { kind: 'part' },
    });
    expect(JSON.parse(requests[0] ?? '')).toEqual({ id: 1, msg: { type: 'locate', part: { features: [] } } });
    expect(instance.commit).toBe('abc');
  });

  it('gives the error of the earlier kernel as its answer', () => {
    const instance = new EarlierInstance(fakeExports('{"ok":false,"error":"no part","ms":0}', []), () => null);
    expect(instance.request({ type: 'locate' })).toEqual({ ok: false, error: 'no part' });
  });

  it('dies with the message of the panic when the module traps, and stays dead', () => {
    const instance = new EarlierInstance(fakeExports(null, []), () => 'index out of bounds');
    expect(() => instance.request({ type: 'locate' })).toThrow(new EarlierDied('index out of bounds'));
    expect(() => instance.request({ type: 'locate' })).toThrow(EarlierDied);
  });

  it('refuses a module without the ABI and a reply that is no envelope', () => {
    expect(() => earlierExports({ memory: new WebAssembly.Memory({ initial: 1 }) })).toThrow(EarlierAbiError);
    expect(() => earlierExports({})).toThrow(EarlierAbiError);
    for (const header of ['not json', '[]', '{"ok":true', '{"ok":false}', '{}']) {
      expect(() => earlierAnswer(header)).toThrow(EarlierAbiError);
    }
    expect(earlierAnswer('{"ok":true}')).toEqual({ ok: true, result: undefined });
  });
});

describe('locateWith', () => {
  it('asks the earlier kernel to locate the document and gives the located file as text', () => {
    const requests: string[] = [];
    const located = { format: 'formwerk-part', kind: 'part', located: { version: 1 }, features: [] };
    const header = JSON.stringify({ ok: true, result: located });
    const instance = new EarlierInstance(fakeExports(header, requests), () => null);
    const outcome = locateWith(instance, '{"format":"formwerk-part","features":[]}');
    expect(outcome).toEqual({ type: 'located', content: JSON.stringify(located), commit: 'abc' });
    expect(JSON.parse(requests[0] ?? '')).toEqual({
      id: 1,
      msg: { type: 'locate', part: { format: 'formwerk-part', features: [] } },
    });
  });

  it('reports a file the earlier kernel refuses, one that is no JSON, and an instance that dies', () => {
    const refusing = new EarlierInstance(fakeExports('{"ok":false,"error":"no part document"}', []), () => null);
    expect(locateWith(refusing, '{}')).toEqual({ type: 'refused', detail: 'no part document' });
    expect(locateWith(refusing, 'no json')).toEqual({ type: 'refused', detail: 'the file is no JSON' });
    const dying = new EarlierInstance(fakeExports(null, []), () => 'out of memory');
    expect(locateWith(dying, '{}')).toEqual({ type: 'failed', detail: 'out of memory' });
  });
});

/** A worker that records what it is sent and lets the test answer. */
class FakeWorker implements EarlierWorkerPort {
  readonly received: ToEarlierWorker[] = [];
  terminated = false;
  #onMessage: ((event: MessageEvent<FromEarlierWorker>) => void) | null = null;
  #onError: ((event: Event) => void) | null = null;

  postMessage(message: ToEarlierWorker, _transfer: Transferable[]): void {
    this.received.push(message);
  }

  addEventListener(type: 'message' | 'error', listener: (event: never) => void): void {
    if (type === 'message') {
      // oxlint-disable-next-line typescript/no-unsafe-type-assertion
      this.#onMessage = listener as (event: MessageEvent<FromEarlierWorker>) => void;
    } else {
      // oxlint-disable-next-line typescript/no-unsafe-type-assertion
      this.#onError = listener as (event: Event) => void;
    }
  }

  terminate(): void {
    this.terminated = true;
  }

  /** Reports `message` to the main thread. */
  answer(message: FromEarlierWorker): void {
    this.#onMessage?.(new MessageEvent('message', { data: message }));
  }

  /** Fails as a worker whose script does not load. */
  fail(): void {
    this.#onError?.(new Event('error'));
  }
}

/** A kernel on fake workers, which it creates one per file. */
function kernel(): { earlier: EarlierKernel; workers: FakeWorker[] } {
  const workers: FakeWorker[] = [];
  const earlier = new EarlierKernel(() => {
    const worker = new FakeWorker();
    workers.push(worker);
    return worker;
  }, '/earlier/kernel.wasm');
  return { earlier, workers };
}

describe('EarlierKernel', () => {
  it('locates a file in a worker of its own and ends the worker with it', async () => {
    const { earlier, workers } = kernel();
    expect(workers).toHaveLength(0);
    const located = earlier.locate('an old file');
    expect(workers[0]?.received).toEqual([{ type: 'locate', wasmUrl: '/earlier/kernel.wasm', content: 'an old file' }]);
    workers[0]?.answer({ type: 'located', content: 'the located file', commit: 'abc' });
    expect(await located).toEqual({ kind: 'located', content: 'the located file' });
    expect(workers[0]?.terminated).toBe(true);
    // The next file starts a new worker.
    const next = earlier.locate('another file');
    expect(workers).toHaveLength(2);
    workers[1]?.answer({ type: 'refused', detail: 'no part document' });
    expect(await next).toEqual({ kind: 'refused', detail: 'no part document' });
  });

  it('reports a module that does not load and a worker that fails', async () => {
    const { earlier, workers } = kernel();
    const missing = earlier.locate('a file');
    workers[0]?.answer({ type: 'failed', detail: 'HTTP 404 for /earlier/kernel.wasm' });
    expect(await missing).toEqual({ kind: 'failed', detail: 'HTTP 404 for /earlier/kernel.wasm' });
    const broken = earlier.locate('a file');
    workers[1]?.fail();
    expect(await broken).toEqual({ kind: 'failed', detail: 'the worker of the earlier kernel failed to load' });
    expect(workers[1]?.terminated).toBe(true);
  });

  it('ends the running worker on cancel, and a late answer changes nothing', async () => {
    const { earlier, workers } = kernel();
    earlier.cancel();
    const located = earlier.locate('a slow file');
    earlier.cancel();
    expect(await located).toEqual({ kind: 'cancelled' });
    expect(workers[0]?.terminated).toBe(true);
    workers[0]?.answer({ type: 'located', content: 'too late', commit: 'abc' });
    expect(await located).toEqual({ kind: 'cancelled' });
  });
});

describe('isUnlocated', () => {
  it('is true for a file of the earlier application without the marker of its kernel', () => {
    expect(isUnlocated('{"format":"formwerk-part","features":[]}')).toBe(true);
    expect(isUnlocated('{"format":"formwerk-part","located":null}')).toBe(true);
    expect(isUnlocated('{"format":"formwerk-part","located":{"version":1}}')).toBe(false);
    // A file of this application, and what is no file at all, the kernel judges.
    expect(isUnlocated('{"format":"purrametric-part"}')).toBe(false);
    expect(isUnlocated('{"features":[]}')).toBe(false);
    expect(isUnlocated('no json')).toBe(false);
    expect(isUnlocated('[]')).toBe(false);
  });
});
