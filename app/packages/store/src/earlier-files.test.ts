// A file of the earlier application on its way to the kernel: the earlier kernel locates it first.
import type { EarlierFiles, Located } from '@purrametric/kernel-client';
import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import { PROTOCOL_VERSION, type Request } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { createApp } from './app-store';
import { memoryFonts } from './fonts';
import { REGION_NAMES } from './held.fixture';
import { memoryLibrary } from './part-library';

/** A file as the earlier application saved it, and the same file located by its kernel. */
const SAVED = '{"format":"formwerk-part","features":[]}';
const LOCATED = '{"format":"formwerk-part","kind":"part","located":{"version":1},"features":[]}';

/** A kernel that opens every part as an empty one. */
function kernel(request: Request): ScriptedAnswer {
  if (request.body.type === 'hello') {
    return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'fake', basePlanes: [] } };
  }
  const part = {
    features: [],
    rollback: 0,
    canUndo: false,
    canRedo: false,
    variables: [],
    appearance: { part: null, features: [], faces: [] },
  };
  return { kind: 'ok', body: { type: 'part', part, views: [], around: null, translated: null } };
}

/** An earlier kernel that records the files it is given and lets the test end each. */
class FakeEarlier implements EarlierFiles {
  readonly files: string[] = [];
  cancelled = 0;
  #waiting: ((outcome: Located) => void)[] = [];

  locate(content: string): Promise<Located> {
    this.files.push(content);
    return new Promise((resolve) => {
      this.#waiting.push(resolve);
    });
  }

  cancel(): void {
    this.cancelled += 1;
    this.end({ kind: 'cancelled' });
  }

  /** Ends the files that wait with `outcome`. */
  end(outcome: Located): void {
    for (const resolve of this.#waiting.splice(0)) {
      resolve(outcome);
    }
  }
}

/** A started application on the empty kernel, with `earlier` as its earlier kernel and a clock that counts its reads. */
async function started(earlier: EarlierFiles | null) {
  const transport = new ScriptedTransport(kernel);
  let clock = 100;
  const app = createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => clock++,
    specNames: REGION_NAMES,
    specNumbers: () => [],
    earlier,
  });
  await app.actions.start();
  return { app, transport };
}

/** The messages of the notices of the application. */
function messages(app: Awaited<ReturnType<typeof started>>['app']) {
  return app.store.getState().notices.map((notice) => notice.message);
}

describe('a file of the earlier application', () => {
  it('is located by the earlier kernel before the kernel opens it, and the state says so meanwhile', async () => {
    const earlier = new FakeEarlier();
    const { app, transport } = await started(earlier);
    const opening = app.actions.openPart(SAVED, 'Bracket');
    expect(earlier.files).toEqual([SAVED]);
    expect(app.store.getState().locating).not.toBeNull();
    expect(transport.requestsOf('openPart')).toEqual([]);
    earlier.end({ kind: 'located', content: LOCATED });
    await opening;
    expect(app.store.getState().locating).toBeNull();
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: LOCATED, quality: null }]);
    expect(app.store.getState().document).toEqual({ name: 'Bracket', stored: false });
    expect(messages(app)).toEqual([{ kind: 'opened' }]);
  });

  it('goes to the kernel as it is when it is located already, as every other file does', async () => {
    const earlier = new FakeEarlier();
    const { app, transport } = await started(earlier);
    await app.actions.openPart(LOCATED, null);
    await app.actions.openPart('a part of this application', null);
    expect(earlier.files).toEqual([]);
    expect(transport.requestsOf('openPart').map((request) => request.content)).toEqual([
      LOCATED,
      'a part of this application',
    ]);
    expect(await app.actions.takeFile('{"format":"purrametric-part"}')).toBe('{"format":"purrametric-part"}');
  });

  it('is not opened when the earlier kernel does not locate it, and the user is told why', async () => {
    const earlier = new FakeEarlier();
    const { app, transport } = await started(earlier);
    const refused = app.actions.openPart(SAVED, 'Bracket');
    earlier.end({ kind: 'refused', detail: 'no part document' });
    await refused;
    const failed = app.actions.takeFile(SAVED);
    earlier.end({ kind: 'failed', detail: 'HTTP 404 for /earlier/kernel.wasm' });
    expect(await failed).toBeNull();
    expect(transport.requestsOf('openPart')).toEqual([]);
    expect(app.store.getState().document.name).toBeNull();
    expect(app.store.getState().locating).toBeNull();
    expect(messages(app)).toEqual([
      { kind: 'notLocated', cause: 'refused', detail: 'no part document' },
      { kind: 'notLocated', cause: 'failed', detail: 'HTTP 404 for /earlier/kernel.wasm' },
    ]);
  });

  it('is not opened when the user cancels the locating, without a notice', async () => {
    const earlier = new FakeEarlier();
    const { app, transport } = await started(earlier);
    const opening = app.actions.openPart(SAVED, 'Bracket');
    app.actions.cancel();
    await opening;
    expect(earlier.cancelled).toBe(1);
    expect(transport.requestsOf('openPart')).toEqual([]);
    expect(app.store.getState().locating).toBeNull();
    expect(messages(app)).toEqual([]);
  });

  it('says since the first file that it locates while several files are located', async () => {
    const earlier = new FakeEarlier();
    const { app } = await started(earlier);
    const first = app.actions.takeFile(SAVED);
    const since = app.store.getState().locating;
    const second = app.actions.takeFile(SAVED);
    expect(app.store.getState().locating).toBe(since);
    earlier.end({ kind: 'located', content: LOCATED });
    expect(await first).toBe(LOCATED);
    expect(await second).toBe(LOCATED);
    expect(app.store.getState().locating).toBeNull();
  });

  it('goes to the kernel as it is where the page has no earlier kernel', async () => {
    const { app, transport } = await started(null);
    await app.actions.openPart(SAVED, null);
    expect(transport.requestsOf('openPart').map((request) => request.content)).toEqual([SAVED]);
  });
});
