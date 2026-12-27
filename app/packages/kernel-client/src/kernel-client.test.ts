import {
  type AssemblyView,
  type MeshQualityView,
  PROTOCOL_VERSION,
  type PartView,
  type ReplyBody,
  type Request,
} from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import type { AutosaveStorage, KeptPart } from './autosave';
import {
  ASSEMBLY_FORMAT,
  AUTOSAVE_TAG,
  type BusyState,
  changedPart,
  changesDocument,
  type ClientEvent,
  documentKind,
  EARLIER_FORMAT,
  type FontFile,
  KernelClient,
  REQUEST_ROLES,
  replacedDocument,
} from './kernel-client';
import { type ScriptedAnswer, ScriptedTransport, settle } from './testing';
import type { Transport } from './transport';

const EMPTY_PART: PartView = {
  features: [],
  rollback: 0,
  canUndo: false,
  canRedo: false,
  variables: [],
  appearance: { part: null, features: [], faces: [] },
};
const PART_BODY: ReplyBody = { type: 'part', part: EMPTY_PART, views: [], around: null, translated: null };
/** An assembly without components. */
const ASSEMBLY: AssemblyView = {
  root: 0,
  definitions: [],
  occurrences: [],
  patterns: [],
  mirrors: [],
  mates: [],
  explodes: [],
  exploded: null,
  problems: [],
  editing: null,
  canUndo: false,
  canRedo: false,
};
const HELLO: ScriptedAnswer = {
  kind: 'ok',
  body: { type: 'hello', version: PROTOCOL_VERSION, build: 'test', basePlanes: [] },
};

/** A kernel that answers every request successfully: hello, part files and parts. */
function answer(request: Request): ScriptedAnswer {
  if (request.body.type === 'hello') {
    return HELLO;
  }
  if (request.body.type === 'savePart') {
    return { kind: 'ok', body: { type: 'partFile', content: `file after ${request.id}` } };
  }
  return { kind: 'ok', body: PART_BODY };
}

/** Storage in memory, with the content and the label of the kept part as fields; none stored while `content` is none. */
class MemoryStorage implements AutosaveStorage {
  content: string | null = null;
  label: string | null = null;
  /** How many parts were saved. */
  saves = 0;
  load(): KeptPart | null {
    return this.content === null ? null : { content: this.content, label: this.label };
  }
  save(kept: KeptPart): boolean {
    this.content = kept.content;
    this.label = kept.label;
    this.saves += 1;
    return true;
  }
}

/** A storage that keeps `content`. */
function keeping(content: string): MemoryStorage {
  const storage = new MemoryStorage();
  storage.content = content;
  return storage;
}

/** Lets restarts run, many more than a client allows. */
async function restarts(): Promise<void> {
  for (let i = 0; i < 20; i++) {
    // oxlint-disable-next-line no-await-in-loop -- each restart follows on the one before.
    await settle();
  }
}

/** A client on a scripted transport, with its events. */
function setup(
  script = answer,
  storage: AutosaveStorage | null = null,
  quality: () => MeshQualityView | null = () => null,
  fonts: readonly FontFile[] = [],
) {
  const transport = new ScriptedTransport(script);
  const events: ClientEvent[] = [];
  let clock = 0;
  const client = new KernelClient(
    transport,
    storage,
    (event) => events.push(event),
    () => clock++,
    quality,
    () => fonts,
  );
  return { transport, events, client, types: () => events.map((event) => event.type).filter((t) => t !== 'log') };
}

/** What the client last told its listener to be busy with, or null. */
function busy(events: readonly ClientEvent[]): BusyState | null {
  return events.findLast((event) => event.type === 'busy')?.busy ?? null;
}

/** A client whose kept part is open, on a kernel that answers as `script` once `cut` was called. */
async function opened(script: (request: Request) => ScriptedAnswer) {
  const storage = new MemoryStorage();
  storage.content = 'kept';
  const context = setup(answer, storage);
  await context.client.connect();
  await context.client.openKept();
  const cut = () => context.transport.setScript(script);
  return { ...context, storage, cut };
}

/** The parts opened after the kept one. */
const reopened = (transport: ScriptedTransport) => transport.requestsOf('openPart').slice(1);

describe('KernelClient', () => {
  it('opens a session with the handshake', async () => {
    const { client, transport, events } = setup();
    const outcome = await client.connect();
    expect(outcome.kind).toBe('ok');
    expect(transport.requestsOf('hello')).toEqual([{ type: 'hello', version: PROTOCOL_VERSION }]);
    expect(events).toContainEqual({ type: 'connected', build: 'test', basePlanes: [] });
  });

  it('refuses every request after a kernel of another version', async () => {
    const { client, events } = setup(() => ({
      kind: 'ok',
      body: { type: 'hello', version: PROTOCOL_VERSION + 1, build: 'x', basePlanes: [] },
    }));
    expect((await client.connect()).kind).toBe('unavailable');
    expect(events).toContainEqual({ type: 'incompatible', kernelVersion: PROTOCOL_VERSION + 1 });
    expect((await client.request({ type: 'undo', quality: null })).kind).toBe('unavailable');
  });

  it('refuses every request after a kernel refused the handshake for another version', async () => {
    const { client, events } = setup(() => ({
      kind: 'failed',
      error: { type: 'protocolVersion', kernel: PROTOCOL_VERSION + 1 },
    }));
    expect((await client.connect()).kind).toBe('unavailable');
    expect(events).toContainEqual({ type: 'incompatible', kernelVersion: PROTOCOL_VERSION + 1 });
    expect((await client.request({ type: 'undo', quality: null })).kind).toBe('unavailable');
  });

  it('sends one request at a time, in order', async () => {
    const { client, transport } = setup((request) =>
      request.body.type === 'endPreview' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    await client.connect();
    const first = client.request({ type: 'endPreview' });
    const second = client.request({ type: 'endSketchPreview' });
    await settle();
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'endPreview']);
    transport.release();
    expect((await first).kind).toBe('ok');
    expect((await second).kind).toBe('ok');
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'endPreview', 'endSketchPreview']);
  });

  it('supersedes a waiting request with the same replace tag', async () => {
    const { client, transport } = setup((request) =>
      request.body.type === 'endPreview' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    await client.connect();
    const running = client.request({ type: 'endPreview' });
    const old = client.request({ type: 'endPreview' }, { replace: 'preview' });
    const newer = client.request({ type: 'endSketchPreview' }, { replace: 'preview' });
    expect((await old).kind).toBe('superseded');
    transport.release();
    await running;
    expect((await newer).kind).toBe('ok');
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'endPreview', 'endSketchPreview']);
  });

  it('discards only a tagged waiting request without sending or cancelling anything', async () => {
    const { client, transport } = setup((request) =>
      request.body.type === 'endPreview' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    await client.connect();
    expect(client.discardPending('preview')).toBe(false);
    const running = client.request({ type: 'endPreview' });
    const dropped = client.request({ type: 'endPreview' }, { replace: 'preview' });
    const kept = client.request({ type: 'endSketchPreview' });
    expect(client.discardPending('preview')).toBe(true);
    expect(await dropped).toEqual({ kind: 'superseded' });
    expect(client.discardPending('preview')).toBe(false);
    expect(client.discardPending('not-waiting')).toBe(false);
    transport.release();
    await running;
    await kept;
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'endPreview', 'endSketchPreview']);
  });

  it('reports the names of a reply before the reply itself', async () => {
    const names = [{ id: 7, body: { type: 'numbered' as const, owner: null, kind: 'Sketch', number: 1 } }];
    const { client, events } = setup((request) =>
      request.body.type === 'newPart' ? { kind: 'ok', body: PART_BODY, names } : answer(request),
    );
    await client.connect();
    const outcome = client.request({ type: 'newPart', quality: null });
    let seen = false;
    void outcome.then(() => {
      seen = events.some((event) => event.type === 'names');
    });
    await outcome;
    await settle();
    expect(seen).toBe(true);
    expect(events).toContainEqual({ type: 'names', nodes: names });
  });

  it('autosaves after a change of the part, into the storage', async () => {
    const storage = new MemoryStorage();
    const { client, transport } = setup(answer, storage);
    await client.connect();
    await client.request({ type: 'edit', edit: { type: 'setRollback', position: 0 }, quality: null });
    await settle();
    expect(transport.requestsOf('savePart')).toHaveLength(1);
    expect(client.autosave).toBe('file after 3');
    expect(storage.content).toBe('file after 3');
  });

  it('does not autosave after a preview', async () => {
    const { client, transport } = setup();
    await client.connect();
    await client.request({ type: 'preview', edit: { type: 'setRollback', position: 0 }, quality: null });
    await settle();
    expect(transport.requestsOf('savePart')).toHaveLength(0);
  });

  it('keeps one autosave waiting when several changes follow each other', async () => {
    const { client, transport } = setup((request) =>
      request.body.type === 'savePart' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    await client.connect();
    await client.request({ type: 'undo', quality: null });
    await settle();
    const redo = client.request({ type: 'redo', quality: null });
    const undo = client.request({ type: 'undo', quality: null });
    transport.release();
    await redo;
    await undo;
    await settle();
    transport.release();
    await settle();
    expect(transport.requestsOf('savePart')).toHaveLength(2);
    expect(client.log.filter((entry) => entry.tag === AUTOSAVE_TAG && entry.status === 'superseded')).toHaveLength(1);
  });

  it('starts with the content of the storage', () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    expect(setup(answer, storage).client.autosave).toBe('kept');
  });

  it('restores the autosaved part after the session died', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    const { client, transport, types, events } = setup(
      (request) => (request.body.type === 'undo' ? { kind: 'transport', failure: 'sessionLost' } : answer(request)),
      storage,
    );
    await client.connect();
    const lost = client.request({ type: 'undo', quality: null });
    const queued = client.request({ type: 'redo', quality: null });
    expect((await lost).kind).toBe('lost');
    expect((await queued).kind).toBe('lost');
    await settle();
    expect(types().filter((type) => type !== 'busy')).toEqual(['connected', 'sessionLost', 'connected', 'restored']);
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'undo', 'hello', 'openPart']);
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'kept', quality: null }]);
    expect(events).toContainEqual({
      type: 'restored',
      request: 'openPart',
      body: PART_BODY,
      unopened: null,
      label: null,
      quality: null,
    });
  });

  it('restores an empty part when nothing was saved', async () => {
    const { client, transport } = setup((request) =>
      request.body.type === 'undo' ? { kind: 'transport', failure: 'sessionLost' } : answer(request),
    );
    await client.connect();
    await client.request({ type: 'undo', quality: null });
    await settle();
    expect(transport.requestsOf('newPart')).toHaveLength(1);
  });

  it('falls back to an empty part when the autosave does not open', async () => {
    const storage = new MemoryStorage();
    storage.content = 'broken';
    const { client, transport, events } = setup((request) => {
      if (request.body.type === 'undo') {
        return { kind: 'transport', failure: 'sessionLost' };
      }
      if (request.body.type === 'openPart') {
        return { kind: 'failed', error: { type: 'badRequest', detail: 'unreadable' } };
      }
      return answer(request);
    }, storage);
    await client.connect();
    await client.request({ type: 'undo', quality: null });
    await settle();
    expect(transport.requestsOf('newPart')).toHaveLength(1);
    expect(events.filter((event) => event.type === 'restored')).toEqual([
      { type: 'restored', request: 'newPart', body: PART_BODY, unopened: 'broken', label: null, quality: null },
    ]);
    // The empty part does not overwrite the kept part, which stays for the next session until the part changes.
    expect(transport.requestsOf('savePart')).toEqual([]);
    expect(storage.content).toBe('broken');
    expect(client.autosave).toBe('broken');
    await client.request({ type: 'edit', edit: { type: 'remove', feature: 1 }, quality: null });
    await settle();
    expect(storage.content).not.toBe('broken');
  });

  it('opens the kept part in the session and resolves once it is open', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    const { client, transport, events } = setup(answer, storage);
    await client.connect();
    await client.openKept();
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'openPart']);
    expect(events).toContainEqual({
      type: 'restored',
      request: 'openPart',
      body: PART_BODY,
      unopened: null,
      label: null,
      quality: null,
    });
    expect(client.log.at(-1)).toMatchObject({ type: 'openPart', status: 'ok', purpose: 'restore' });
  });

  it('opens the kept part at the quality the application asks for when it opens it, and tells it', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    let quality: MeshQualityView | null = null;
    const { client, transport, events } = setup(answer, storage, () => quality);
    await client.connect();
    quality = { chord: 0.125, angle: 0.2 };
    await client.openKept();
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'kept', quality }]);
    expect(events).toContainEqual({
      type: 'restored',
      request: 'openPart',
      body: PART_BODY,
      unopened: null,
      label: null,
      quality,
    });
  });

  it('opens an empty part when nothing is kept', async () => {
    const { client, transport, events } = setup();
    await client.connect();
    await client.openKept();
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'newPart']);
    expect(events).toContainEqual({
      type: 'restored',
      request: 'newPart',
      body: PART_BODY,
      unopened: null,
      label: null,
      quality: null,
    });
  });

  it('opens an empty part in the same session when the kept part does not open, and keeps it', async () => {
    const storage = new MemoryStorage();
    storage.content = 'broken';
    const { client, transport, events } = setup(
      (request) =>
        request.body.type === 'openPart'
          ? { kind: 'failed', error: { type: 'badRequest', detail: 'unreadable' } }
          : answer(request),
      storage,
    );
    await client.connect();
    await client.openKept();
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'openPart', 'newPart']);
    expect(events.filter((event) => event.type === 'restored')).toEqual([
      { type: 'restored', request: 'newPart', body: PART_BODY, unopened: 'broken', label: null, quality: null },
    ]);
    expect(storage.content).toBe('broken');
  });

  it('starts with the label stored with the kept part, and restores the part with it', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    storage.label = 'bracket';
    const { client, events } = setup(answer, storage);
    expect(client.label).toBe('bracket');
    await client.connect();
    await client.openKept();
    expect(events).toContainEqual({
      type: 'restored',
      request: 'openPart',
      body: PART_BODY,
      unopened: null,
      label: 'bracket',
      quality: null,
    });
  });

  it('keeps a part the user opens with its label from the reply on, before its autosave', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    storage.label = 'bracket';
    const { client, transport } = setup(
      (request) => (request.body.type === 'savePart' ? { kind: 'hold', answer: answer(request) } : answer(request)),
      storage,
    );
    await client.connect();
    await client.request({ type: 'openPart', content: 'gear', quality: null }, { label: 'gear' });
    expect(client.autosave).toBe('gear');
    expect(client.label).toBe('gear');
    // Not stored yet: the storage holds the previous part with its own label.
    expect(storage.load()).toEqual({ content: 'kept', label: 'bracket' });
    client.relabel('gear 2');
    expect(storage.load()).toEqual({ content: 'gear', label: 'gear 2' });
    transport.release();
    await settle();
    expect(storage.load()).toEqual({ content: 'file after 3', label: 'gear 2' });
  });

  it('keeps nothing of a new part before its autosave, and stores its label with it', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    storage.label = 'bracket';
    const { client, transport } = setup(
      (request) => (request.body.type === 'savePart' ? { kind: 'hold', answer: answer(request) } : answer(request)),
      storage,
    );
    await client.connect();
    await client.request({ type: 'newPart', quality: null }, { label: 'unnamed' });
    expect(client.autosave).toBeNull();
    client.relabel('named');
    expect(storage.saves).toBe(0);
    transport.release();
    await settle();
    expect(storage.load()).toEqual({ content: 'file after 3', label: 'named' });
  });

  it('asks for an autosave to keep a label with when nothing is kept', async () => {
    const storage = new MemoryStorage();
    const { client, transport } = setup(answer, storage);
    await client.connect();
    await client.openKept();
    expect(transport.requestsOf('savePart')).toEqual([]);
    client.relabel('named');
    await settle();
    expect(transport.requestsOf('savePart')).toHaveLength(1);
    expect(storage.load()).toEqual({ content: 'file after 3', label: 'named' });
  });

  it('keeps a label in memory only without a storage', async () => {
    const { client, transport } = setup();
    await client.connect();
    await client.openKept();
    client.relabel('named');
    await settle();
    expect(client.label).toBe('named');
    expect(transport.requestsOf('savePart')).toEqual([]);
  });

  it('restores the part the user opened when the session dies before its autosave', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    const { client, transport, events } = setup(
      (request) => (request.body.type === 'savePart' ? { kind: 'transport', failure: 'sessionLost' } : answer(request)),
      storage,
    );
    await client.connect();
    await client.request({ type: 'openPart', content: 'gear', quality: null }, { label: 'gear' });
    await settle();
    expect(transport.requestsOf('openPart').map((body) => body.content)).toEqual(['gear', 'gear']);
    expect(events.filter((event) => event.type === 'restored').map((event) => event.label)).toEqual(['gear']);
  });

  it('stores no label with a kept part that did not open, and drops its label', async () => {
    const storage = new MemoryStorage();
    storage.content = 'broken';
    storage.label = 'bracket';
    const { client, events } = setup(
      (request) =>
        request.body.type === 'openPart'
          ? { kind: 'failed', error: { type: 'badRequest', detail: 'unreadable' } }
          : answer(request),
      storage,
    );
    await client.connect();
    await client.openKept();
    expect(events.filter((event) => event.type === 'restored').map((event) => event.label)).toEqual([null]);
    expect(client.label).toBeNull();
    client.relabel('unnamed');
    expect(storage.load()).toEqual({ content: 'broken', label: 'bracket' });
    await client.request({ type: 'edit', edit: { type: 'remove', feature: 1 }, quality: null });
    await settle();
    expect(storage.load()).toEqual({ content: 'file after 5', label: 'unnamed' });
  });

  it('takes a label only with a request that replaces the part', async () => {
    const { client } = setup();
    await client.connect();
    expect(() => client.request({ type: 'undo', quality: null }, { label: 'part' })).toThrow(/takes no label/);
  });

  it('opens an empty part when the kept part kills the kernel', async () => {
    const storage = new MemoryStorage();
    storage.content = 'deadly';
    const { client, transport, events } = setup(
      (request) => (request.body.type === 'openPart' ? { kind: 'transport', failure: 'sessionLost' } : answer(request)),
      storage,
    );
    await client.connect();
    await client.openKept();
    expect(transport.requests.map((request) => request.body.type)).toEqual(['hello', 'openPart', 'hello', 'newPart']);
    expect(events.filter((event) => event.type === 'restored')).toEqual([
      { type: 'restored', request: 'newPart', body: PART_BODY, unopened: 'deadly', label: null, quality: null },
    ]);
  });

  it('gives up opening the kept part when the kernel is unreachable', async () => {
    let reachable = true;
    const { client, events } = setup((request) =>
      reachable || request.body.type === 'hello' ? answer(request) : { kind: 'transport', failure: 'unreachable' },
    );
    await client.connect();
    reachable = false;
    await client.openKept();
    expect(events.some((event) => event.type === 'unreachable')).toBe(true);
    expect(events.some((event) => event.type === 'restored')).toBe(false);
  });

  it('cancels the running request and the waiting ones, then restores', async () => {
    const { client, transport, events } = setup((request) =>
      request.body.type === 'undo' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    await client.connect();
    const running = client.request({ type: 'undo', quality: null });
    const waiting = client.request({ type: 'redo', quality: null });
    await settle();
    expect(client.cancel()).toBe(true);
    expect((await running).kind).toBe('cancelled');
    expect((await waiting).kind).toBe('cancelled');
    await settle();
    expect(events).toContainEqual({ type: 'sessionLost', cause: 'cancelled', endedOn: 'undo' });
    expect(transport.requestsOf('newPart')).toHaveLength(1);
  });

  it('lets a kernel that stops in place keep the session and the waiting requests', async () => {
    const { client, transport, events } = setup((request) =>
      request.body.type === 'undo' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    transport.stopsInPlace = true;
    await client.connect();
    const running = client.request({ type: 'undo', quality: null });
    const waiting = client.request({ type: 'redo', quality: null });
    await settle();
    expect(client.cancel()).toBe(true);
    expect((await running).kind).toBe('cancelled');
    expect((await waiting).kind).toBe('ok');
    expect(events).toContainEqual({ type: 'stopped' });
    expect(events.some((event) => event.type === 'sessionLost')).toBe(false);
    expect(transport.renewals).toBe(0);
    expect(transport.requestsOf('newPart')).toHaveLength(0);
    expect(client.log.find((entry) => entry.type === 'undo')?.status).toBe('cancelled');
  });

  it('drops the waiting requests that only compute what is shown, and runs the waiting commands', async () => {
    const { client, transport } = setup((request) =>
      request.body.type === 'featureInput' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    transport.stopsInPlace = true;
    await client.connect();
    const running = client.request({ type: 'featureInput', feature: 1, quality: null });
    const preview = client.request({ type: 'refresh', quality: { chord: 1, angle: 1 } });
    const command = client.request({ type: 'undo', quality: null });
    await settle();
    expect(client.cancel()).toBe(true);
    expect((await running).kind).toBe('cancelled');
    expect((await preview).kind).toBe('cancelled');
    expect((await command).kind).toBe('ok');
    expect(transport.requestsOf('refresh')).toHaveLength(0);
    expect(client.log.find((entry) => entry.type === 'refresh')).toMatchObject({
      status: 'cancelled',
      sentAt: null,
      detail: 'dropped by cancel',
    });
  });

  it('gives up a running request that only shows something at once, however long its reply takes', async () => {
    const { client, transport, events } = setup((request) =>
      request.body.type === 'refresh' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    transport.stopsInPlace = true;
    transport.stopArrives = false;
    await client.connect();
    const running = client.request({ type: 'refresh', quality: { chord: 1, angle: 1 } });
    const command = client.request({ type: 'undo', quality: null });
    await settle();
    expect(client.cancel()).toBe(true);
    // The reply is still on its way: the request has ended for the user, and the command that waits is what runs now.
    expect((await running).kind).toBe('cancelled');
    expect(transport.holding).toBe(true);
    expect(events.at(-1)).toEqual({ type: 'stopped' });
    expect(busy(events)).toMatchObject({ type: 'undo', cancellable: true });
    // The kernel takes one request of a session at a time: the command is sent once the reply is there.
    expect(transport.requestsOf('undo')).toHaveLength(0);
    transport.release();
    expect((await command).kind).toBe('ok');
    expect(client.log.find((entry) => entry.type === 'refresh')).toMatchObject({
      status: 'cancelled',
      detail: 'given up',
    });
    expect(events.filter((event) => event.type === 'stopped')).toHaveLength(1);
    // The part changed, so it is saved; after that nothing is left.
    await settle();
    expect(busy(events)).toBeNull();
  });

  it('tells nothing to wait for after a request was given up, and the next one from when it waits', async () => {
    const { client, transport, events } = setup((request) =>
      request.body.type === 'refresh' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    transport.stopsInPlace = true;
    transport.stopArrives = false;
    await client.connect();
    void client.request({ type: 'refresh', quality: { chord: 1, angle: 1 } });
    await settle();
    expect(client.cancel()).toBe(true);
    expect(busy(events)).toBeNull();
    const next = client.request({ type: 'featureInput', feature: 1, quality: null }, { replace: 'input' });
    expect(busy(events)).toMatchObject({ type: 'featureInput' });
    expect(client.discardPending('input')).toBe(true);
    expect((await next).kind).toBe('superseded');
    expect(busy(events)).toBeNull();
    transport.release();
    await settle();
    expect(busy(events)).toBeNull();
  });

  it('waits for the reply of a command it stops: the reply decides whether the session changed', async () => {
    const { client, transport, events } = setup((request) =>
      request.body.type === 'undo' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    transport.stopsInPlace = true;
    transport.stopArrives = false;
    await client.connect();
    const running = client.request({ type: 'undo', quality: null });
    await settle();
    expect(client.cancel()).toBe(true);
    expect(busy(events)).toMatchObject({ type: 'undo' });
    transport.release();
    expect((await running).kind).toBe('ok');
    expect(events).not.toContainEqual({ type: 'stopped' });
  });

  it('gives up the running request of a tag without a word, and leaves the others', async () => {
    const { client, transport, events } = setup((request) =>
      request.body.type === 'refresh' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    transport.stopsInPlace = true;
    await client.connect();
    const running = client.request({ type: 'refresh', quality: { chord: 1, angle: 1 } }, { replace: 'shown' });
    const waiting = client.request({ type: 'featureInput', feature: 1, quality: null });
    await settle();
    expect(client.giveUp('other')).toBe(false);
    expect(client.giveUp('shown')).toBe(true);
    expect((await running).kind).toBe('cancelled');
    expect((await waiting).kind).toBe('ok');
    expect(events).not.toContainEqual({ type: 'stopped' });
    expect(client.giveUp('shown')).toBe(false);
  });

  it.each([
    ['a command', { type: 'undo', quality: null }, true],
    ['a request whose stop would end the session', { type: 'refresh', quality: { chord: 1, angle: 1 } }, false],
  ] as const)('does not give up %s', async (_, body, stopsInPlace) => {
    const { client, transport, events } = setup((request) =>
      request.body.type === body.type ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    transport.stopsInPlace = stopsInPlace;
    await client.connect();
    const running = client.request(body, { replace: 'tag' });
    await settle();
    expect(client.giveUp('tag')).toBe(false);
    transport.release();
    expect((await running).kind).toBe('ok');
    expect(events.some((event) => event.type === 'sessionLost')).toBe(false);
  });

  it('drops nothing when it cannot cancel', async () => {
    const { client, transport } = setup((request) =>
      request.body.type === 'hello' ? { kind: 'hold', answer: HELLO } : answer(request),
    );
    const connecting = client.connect();
    const waiting = client.request({ type: 'refresh', quality: { chord: 1, angle: 1 } });
    await settle();
    expect(client.cancel()).toBe(false);
    transport.release();
    await connecting;
    expect((await waiting).kind).toBe('ok');
  });

  it('gives every request a role, commands for every request the client sends on its own', () => {
    for (const type of ['hello', 'addFont', 'openPart', 'newPart', 'savePart', 'assembly'] as const) {
      expect(REQUEST_ROLES[type]).toBe('command');
    }
    expect(REQUEST_ROLES.preview).toBe('display');
    expect(REQUEST_ROLES.endPreview).toBe('command');
  });

  it('does not cancel a request of its own', async () => {
    const { client, transport, events } = setup((request) =>
      request.body.type === 'hello' ? { kind: 'hold', answer: HELLO } : answer(request),
    );
    const connecting = client.connect();
    await settle();
    expect(client.cancel()).toBe(false);
    expect(events).toContainEqual({
      type: 'busy',
      busy: expect.objectContaining({ type: 'hello', cancellable: false }),
    });
    transport.release();
    expect((await connecting).kind).toBe('ok');
    transport.setScript((request) =>
      request.body.type === 'undo' ? { kind: 'hold', answer: answer(request) } : answer(request),
    );
    void client.request({ type: 'undo', quality: null });
    await settle();
    expect(events).toContainEqual({ type: 'busy', busy: expect.objectContaining({ type: 'undo', cancellable: true }) });
    transport.release();
  });

  it('starts a new session and restores the part when the kernel no longer knows the session', async () => {
    const storage = new MemoryStorage();
    storage.content = 'kept';
    const { client, transport, events } = setup(
      (request) =>
        request.body.type === 'undo' ? { kind: 'failed', error: { type: 'sessionLost' } } : answer(request),
      storage,
    );
    await client.connect();
    expect((await client.request({ type: 'undo', quality: null })).kind).toBe('lost');
    await settle();
    expect(transport.renewals).toBe(1);
    expect(events).toContainEqual({ type: 'sessionLost', cause: 'expired', endedOn: null });
    expect(transport.requestsOf('openPart')).toEqual([{ type: 'openPart', content: 'kept', quality: null }]);
  });

  describe('connecting again after the kernel could not be reached', () => {
    it('opens the part as the kernel still holds it in a new session', async () => {
      const { client, transport, events, storage, cut } = await opened((request) =>
        request.body.type === 'undo' ? { kind: 'transport', failure: 'unreachable' } : answer(request),
      );
      cut();
      expect((await client.request({ type: 'undo', quality: null })).kind).toBe('unavailable');
      await client.reconnect();
      expect(transport.renewals).toBe(1);
      expect(events).toContainEqual({ type: 'sessionLost', cause: 'disconnected', endedOn: null });
      expect(reopened(transport)).toEqual([{ type: 'openPart', content: storage.content, quality: null }]);
      expect(storage.content).toMatch(/^file after/);
    });

    it('opens the kept part when the kernel started anew', async () => {
      const { client, transport, events, cut } = await opened((request) => {
        if (transport.renewals === 0) {
          return request.body.type === 'undo'
            ? { kind: 'transport', failure: 'unreachable' }
            : { kind: 'failed', error: { type: 'sessionLost' } };
        }
        return answer(request);
      });
      cut();
      await client.request({ type: 'undo', quality: null });
      await client.reconnect();
      expect(transport.renewals).toBe(1);
      expect(events).toContainEqual({ type: 'sessionLost', cause: 'expired', endedOn: 'undo' });
      expect(reopened(transport)).toEqual([{ type: 'openPart', content: 'kept', quality: null }]);
    });

    it('changes nothing while the kernel still cannot be reached', async () => {
      const { client, transport, events, cut } = await opened(() => ({ kind: 'transport', failure: 'unreachable' }));
      cut();
      await client.request({ type: 'undo', quality: null });
      await client.reconnect();
      expect(events.filter((event) => event.type === 'unreachable')).toHaveLength(2);
      expect(events.some((event) => event.type === 'sessionLost')).toBe(false);
      expect(reopened(transport)).toEqual([]);
    });

    it('opens the kept part when the reply lost was that of a request for another part', async () => {
      const { client, transport, cut } = await opened((request) =>
        request.body.type === 'newPart' ? { kind: 'transport', failure: 'unreachable' } : answer(request),
      );
      cut();
      await client.request({ type: 'newPart', quality: null });
      await client.reconnect();
      expect(transport.requestsOf('savePart')).toEqual([]);
      expect(reopened(transport)).toEqual([{ type: 'openPart', content: 'kept', quality: null }]);
    });
  });

  describe('a request that ended a session', () => {
    const QUALITY: MeshQualityView = { chord: 0.01, angle: 0.1 };
    const DEAD: ScriptedAnswer = { kind: 'transport', failure: 'sessionLost' };

    it('is not sent again before the user acts, nor another of its kind; others are', async () => {
      const { client, transport } = setup((request) => (request.body.type === 'refresh' ? DEAD : answer(request)));
      await client.connect();
      await client.openKept();
      expect((await client.request({ type: 'refresh', quality: QUALITY })).kind).toBe('lost');
      await settle();
      expect((await client.request({ type: 'refresh', quality: QUALITY })).kind).toBe('withheld');
      expect((await client.request({ type: 'refresh', quality: { chord: 1, angle: 1 } })).kind).toBe('withheld');
      expect(client.log.at(-1)).toMatchObject({ type: 'refresh', status: 'withheld', sentAt: null });
      expect((await client.request({ type: 'endPreview' })).kind).toBe('ok');
      expect(transport.requestsOf('refresh')).toHaveLength(1);
      client.acted();
      expect((await client.request({ type: 'refresh', quality: QUALITY })).kind).toBe('lost');
      expect(transport.requestsOf('refresh')).toHaveLength(2);
    });

    it('tells the kinds of requests of an assembly apart', async () => {
      const { client } = setup((request) =>
        request.body.type === 'assembly' && request.body.request.type === 'saveAssembly' ? DEAD : answer(request),
      );
      await client.connect();
      await client.openKept();
      await client.request({ type: 'assembly', request: { type: 'saveAssembly' } });
      await settle();
      expect((await client.request({ type: 'assembly', request: { type: 'saveAssembly' } })).kind).toBe('withheld');
      expect((await client.request({ type: 'assembly', request: { type: 'bom', structure: 'topLevel' } })).kind).toBe(
        'ok',
      );
    });

    it('is withheld from the start where the application remembers it, until the user acts', async () => {
      const { client, transport } = setup();
      await client.connect();
      client.withhold('refresh');
      expect((await client.request({ type: 'refresh', quality: QUALITY })).kind).toBe('withheld');
      client.acted();
      expect((await client.request({ type: 'refresh', quality: QUALITY })).kind).toBe('ok');
      expect(transport.requestsOf('refresh')).toHaveLength(1);
    });

    it('silences everything but what brings back what was open once a second session ended', async () => {
      const { client } = setup((request) =>
        request.body.type === 'refresh' || request.body.type === 'undo' ? DEAD : answer(request),
      );
      await client.connect();
      await client.openKept();
      await client.request({ type: 'refresh', quality: QUALITY });
      await settle();
      expect((await client.request({ type: 'endPreview' })).kind).toBe('ok');
      await client.request({ type: 'undo', quality: null });
      await settle();
      expect((await client.request({ type: 'endPreview' })).kind).toBe('withheld');
      expect((await client.request({ type: 'resync', nodes: [], names: [] })).kind).toBe('ok');
      client.acted();
      expect((await client.request({ type: 'endPreview' })).kind).toBe('ok');
    });

    it.each(['sessionLost', 'expired'] as const)(
      'ends a bounded number of sessions where the kernel dies on everything the application asks (%s)',
      async (how) => {
        const bodies: Request['body'][] = [
          { type: 'resync', nodes: [], names: [] },
          { type: 'openSketch', feature: 1, quality: null },
          { type: 'openSubd', feature: 1, quality: null },
          { type: 'refresh', quality: QUALITY },
          { type: 'endPreview' },
          { type: 'undo', quality: null },
          { type: 'redo', quality: null },
        ];
        const own = new Set(['hello', 'openPart', 'newPart']);
        const transport = new ScriptedTransport((request) => {
          if (own.has(request.body.type)) {
            return answer(request);
          }
          return how === 'expired' ? { kind: 'failed', error: { type: 'sessionLost' } } : DEAD;
        });
        // An application that asks for all of it in every session, in every order.
        let turn = 0;
        const client: KernelClient = new KernelClient(
          transport,
          keeping('part'),
          (event) => {
            if (event.type === 'restored') {
              turn += 1;
              bodies.forEach(
                (_, i) => void client.request(bodies[(i + turn) % bodies.length] ?? { type: 'endPreview' }),
              );
            }
          },
          () => 0,
          () => null,
          () => [],
        );
        await client.connect();
        await client.openKept();
        await restarts();
        // The first session, one after each of the two before the silence (one more where the first ended by itself), and
        // one after each of the three that bring back what was open.
        expect(transport.requestsOf('hello').length).toBeLessThanOrEqual(7);
        const sent = transport.requests.length;
        await settle();
        expect(transport.requests).toHaveLength(sent);
      },
    );

    it('opens the kept part with coarser meshes, then not at all, and never again as it was', async () => {
      const { client, transport, events } = setup(
        (request) => (request.body.type === 'openPart' || request.body.type === 'undo' ? DEAD : answer(request)),
        keeping('deadly'),
        () => QUALITY,
      );
      await client.connect();
      await client.openKept();
      expect(transport.requestsOf('openPart').map(({ quality }) => quality)).toEqual([QUALITY, null]);
      expect(events.filter((event) => event.type === 'restored')).toMatchObject([
        { request: 'newPart', unopened: 'deadly' },
      ]);
      client.acted();
      await client.request({ type: 'undo', quality: null });
      await settle();
      expect(transport.requestsOf('openPart')).toHaveLength(2);
      expect(events.filter((event) => event.type === 'restored')).toHaveLength(2);
    });

    it('opens the part with coarser meshes after the kernel died on finer ones, and as asked once it changed', async () => {
      const { client, transport } = setup(
        (request) => (request.body.type === 'refresh' || request.body.type === 'undo' ? DEAD : answer(request)),
        keeping('part'),
        () => QUALITY,
      );
      await client.connect();
      await client.openKept();
      await client.request({ type: 'refresh', quality: QUALITY });
      await settle();
      expect(transport.requestsOf('openPart').map(({ quality }) => quality)).toEqual([QUALITY, null]);
      client.acted();
      await client.request({ type: 'edit', edit: { type: 'remove', feature: 1 }, quality: null });
      await settle();
      await client.request({ type: 'undo', quality: null });
      await settle();
      expect(transport.requestsOf('openPart').at(-1)?.quality).toEqual(QUALITY);
    });

    it('leaves out a font the kernel dies on and opens the part', async () => {
      const { client, transport, events } = setup(
        (request) => {
          if (request.body.type === 'addFont') {
            return request.body.name === 'B.ttf' ? DEAD : { kind: 'ok', body: { type: 'fontAdded' } };
          }
          return answer(request);
        },
        keeping('part'),
        () => null,
        [
          { name: 'A.ttf', data: 'QQ==' },
          { name: 'B.ttf', data: 'Qg==' },
        ],
      );
      await client.connect();
      await client.openKept();
      expect(transport.requestsOf('addFont').map(({ name }) => name)).toEqual(['A.ttf', 'B.ttf', 'A.ttf']);
      expect(events.filter((event) => event.type === 'restored')).toMatchObject([
        { request: 'openPart', unopened: null },
      ]);
    });

    it.each(['hello', 'newPart'])('gives up where the kernel dies on %s after a restart', async (deadly) => {
      let died = false;
      const { client, transport, events } = setup((request) => {
        died ||= request.body.type === 'undo';
        return request.body.type === 'undo' || (died && request.body.type === deadly) ? DEAD : answer(request);
      });
      await client.connect();
      await client.openKept();
      await client.request({ type: 'undo', quality: null });
      await settle();
      expect(events.filter((event) => event.type === 'unreachable')).toHaveLength(1);
      expect(transport.requestsOf('hello')).toHaveLength(2);
    });

    it('is withheld as well where only the connection told that the kernel is gone', async () => {
      const { client, transport, cut } = await opened((request) => {
        if (request.body.type === 'refresh') {
          return { kind: 'transport', failure: 'unreachable' };
        }
        return transport.renewals === 0 ? { kind: 'failed', error: { type: 'sessionLost' } } : answer(request);
      });
      cut();
      await client.request({ type: 'refresh', quality: QUALITY });
      client.acted();
      await client.reconnect();
      expect((await client.request({ type: 'refresh', quality: QUALITY })).kind).toBe('withheld');
      expect(transport.requestsOf('refresh')).toHaveLength(1);
    });

    it('is withheld as well where a request that waited behind it told that the session is gone', async () => {
      const { client, transport, events, cut } = await opened((request) => {
        if (request.body.type === 'refresh') {
          return { kind: 'transport', failure: 'unreachable' };
        }
        return transport.renewals === 0 ? { kind: 'failed', error: { type: 'sessionLost' } } : answer(request);
      });
      cut();
      const deadly = client.request({ type: 'refresh', quality: QUALITY });
      const waiting = client.request({ type: 'endPreview' });
      expect((await deadly).kind).toBe('unavailable');
      expect((await waiting).kind).toBe('lost');
      await settle();
      // The part is back without `reconnect`.
      expect(events).toContainEqual({ type: 'sessionLost', cause: 'expired', endedOn: 'refresh' });
      expect(reopened(transport)).toHaveLength(1);
      expect((await client.request({ type: 'refresh', quality: QUALITY })).kind).toBe('withheld');
      expect(transport.requestsOf('refresh')).toHaveLength(1);
    });

    it('does not ask a kernel for the part again that did not answer the autosave', async () => {
      const { client, transport, cut } = await opened((request) =>
        request.body.type === 'savePart' ? { kind: 'transport', failure: 'unreachable' } : answer(request),
      );
      cut();
      await client.request({ type: 'undo', quality: null });
      await settle();
      expect(transport.requestsOf('savePart')).toHaveLength(1);
      await client.reconnect();
      expect(transport.requestsOf('savePart')).toHaveLength(1);
      expect(reopened(transport)).toHaveLength(1);
    });

    it('opens an empty part once the kernel left opening the kept one unanswered twice', async () => {
      const { client, transport, events } = setup(
        (request) =>
          request.body.type === 'openPart' ? { kind: 'transport', failure: 'unreachable' } : answer(request),
        keeping('deadly'),
      );
      const start = async () => {
        client.acted();
        await client.connect();
        await client.openKept();
      };
      await start();
      await start();
      await start();
      expect(transport.requestsOf('openPart')).toHaveLength(2);
      expect(events.filter((event) => event.type === 'restored')).toMatchObject([
        { request: 'newPart', unopened: 'deadly' },
      ]);
    });
  });

  it('cannot cancel when nothing runs', async () => {
    const { client } = setup();
    await client.connect();
    expect(client.cancel()).toBe(false);
  });

  it('reports an unreachable kernel', async () => {
    const { client, events } = setup(() => ({ kind: 'transport', failure: 'unreachable' }));
    expect((await client.connect()).kind).toBe('unavailable');
    expect(events.some((event) => event.type === 'unreachable')).toBe(true);
  });

  it('passes a refused request on', async () => {
    const { client } = setup((request) =>
      request.body.type === 'undo'
        ? { kind: 'failed', error: { type: 'wrongState', code: 'NothingToUndo' } }
        : answer(request),
    );
    await client.connect();
    expect(await client.request({ type: 'undo', quality: null })).toEqual({
      kind: 'failed',
      error: { type: 'wrongState', code: 'NothingToUndo' },
    });
  });

  it('logs the error of a refused request with its data', async () => {
    const { client } = setup((request) =>
      request.body.type === 'undo'
        ? { kind: 'failed', error: { type: 'badRequest', detail: 'no part' } }
        : answer(request),
    );
    await client.connect();
    await client.request({ type: 'undo', quality: null });
    expect(client.log.at(-1)).toMatchObject({
      type: 'undo',
      status: 'failed',
      detail: JSON.stringify({ type: 'badRequest', detail: 'no part' }),
    });
  });

  it('logs every request with its end', async () => {
    const { client } = setup();
    await client.connect();
    await client.request({ type: 'endSketchPreview' });
    expect(client.log.map((entry) => [entry.type, entry.status, entry.purpose])).toEqual([
      ['hello', 'ok', 'handshake'],
      ['endSketchPreview', 'ok', 'user'],
    ]);
  });

  it('rejects the request with a bug of the listener instead of reporting the kernel unavailable', async () => {
    const names = [{ id: 7, body: { type: 'numbered' as const, owner: null, kind: 'Sketch', number: 1 } }];
    const transport = new ScriptedTransport((request) =>
      request.body.type === 'newPart' ? { kind: 'ok', body: PART_BODY, names } : answer(request),
    );
    const bug = new Error('a bug of the listener');
    const events: ClientEvent[] = [];
    const client = new KernelClient(
      transport,
      null,
      (event) => {
        if (event.type === 'names') {
          throw bug;
        }
        events.push(event);
      },
      () => 0,
      () => null,
      () => [],
    );
    await client.connect();
    await expect(client.request({ type: 'newPart', quality: null })).rejects.toBe(bug);
    expect(events.some((event) => event.type === 'unreachable')).toBe(false);
    // The queue keeps running after the bug.
    expect((await client.request({ type: 'endSketchPreview' })).kind).toBe('ok');
  });

  it('reports a reply that is no valid envelope as unavailable', async () => {
    const transport: Transport = {
      exchange: () => Promise.resolve(new ArrayBuffer(1)),
      renewSession: () => {},
      dispose: () => {},
    };
    const client = new KernelClient(
      transport,
      null,
      () => {},
      () => 0,
      () => null,
      () => [],
    );
    expect((await client.connect()).kind).toBe('unavailable');
    expect(client.log.at(-1)?.status).toBe('unavailable');
  });

  it('gives every session the fonts before it opens the kept part, and no part that replaces one', async () => {
    const storage = new MemoryStorage();
    storage.content = 'broken';
    const fonts = [
      { name: 'A.ttf', data: 'QQ==' },
      { name: 'B.ttf', data: 'Qg==' },
    ];
    let crash = false;
    const { client, transport } = setup(
      (request): ScriptedAnswer => {
        if (request.body.type === 'addFont') {
          return { kind: 'ok', body: { type: 'fontAdded' } };
        }
        if (crash && request.body.type === 'undo') {
          crash = false;
          return { kind: 'transport', failure: 'sessionLost' };
        }
        return request.body.type === 'openPart'
          ? { kind: 'failed', error: { type: 'badRequest', detail: 'unreadable' } }
          : answer(request);
      },
      storage,
      () => null,
      fonts,
    );
    await client.connect();
    await client.openKept();
    const sent = () => transport.requests.map(({ body }) => (body.type === 'addFont' ? body.name : body.type));
    expect(sent()).toEqual(['hello', 'A.ttf', 'B.ttf', 'openPart', 'newPart']);
    crash = true;
    await client.request({ type: 'undo', quality: null });
    await client.request({ type: 'endSketchPreview' });
    expect(sent().slice(5)).toEqual(['undo', 'hello', 'A.ttf', 'B.ttf', 'newPart', 'endSketchPreview']);
  });

  it('autosaves an assembly as an assembly after a change of it, and restores it by its format', async () => {
    const storage = new MemoryStorage();
    const kept = JSON.stringify({ format: ASSEMBLY_FORMAT, version: 1 });
    const { client, transport, events } = setup((request) => {
      const { body } = request;
      if (body.type === 'assembly' && body.request.type === 'saveAssembly') {
        return { kind: 'ok', body: { type: 'assemblyFile', content: kept } };
      }
      if (body.type === 'assembly' || body.type === 'undo') {
        return body.type === 'undo'
          ? { kind: 'transport', failure: 'sessionLost' }
          : { kind: 'ok', body: { type: 'assembly', assembly: ASSEMBLY, meshes: [], translated: null } };
      }
      return answer(request);
    }, storage);
    await client.connect();
    await client.request(
      { type: 'assembly', request: { type: 'newAssembly', label: 'Frame', quality: null } },
      { label: 'frame' },
    );
    await settle();
    await client.request({ type: 'assembly', request: { type: 'bom', structure: 'topLevel' } });
    await settle();
    expect(transport.requestsOf('assembly').filter((body) => body.request.type === 'saveAssembly')).toHaveLength(1);
    await client.request({
      type: 'assembly',
      request: { type: 'insertComponent', source: { type: 'existing', definition: 1 }, at: [0, 0, 0], quality: null },
    });
    await settle();
    expect(transport.requestsOf('savePart')).toEqual([]);
    expect(transport.requestsOf('assembly').filter((body) => body.request.type === 'saveAssembly')).toHaveLength(2);
    expect(storage.content).toBe(kept);
    expect(storage.label).toBe('frame');
    // A new session opens the kept assembly as an assembly.
    await client.request({ type: 'undo', quality: null });
    await settle();
    expect(transport.requestsOf('assembly').at(-1)).toEqual({
      type: 'assembly',
      request: { type: 'openAssembly', content: kept, quality: null },
    });
    expect(events.filter((event) => event.type === 'restored').map((event) => event.request)).toEqual(['assembly']);
  });

  it('tells the kind of a document by the format of its file', () => {
    expect(documentKind(JSON.stringify({ format: ASSEMBLY_FORMAT }))).toBe('assembly');
    expect(documentKind(JSON.stringify({ format: 'purrametric-part' }))).toBe('part');
    expect(documentKind('no JSON')).toBe('part');
    // A located file of the earlier application says its kind; one that says none, or another, opens as a part.
    expect(documentKind(JSON.stringify({ format: EARLIER_FORMAT, kind: 'assembly' }))).toBe('assembly');
    expect(documentKind(JSON.stringify({ format: EARLIER_FORMAT, kind: 'part' }))).toBe('part');
    expect(documentKind(JSON.stringify({ format: EARLIER_FORMAT }))).toBe('part');
    expect(documentKind(JSON.stringify({ format: 'purrametric-part', kind: 'assembly' }))).toBe('part');
    expect(replacedDocument({ type: 'newPart', quality: null })).toBe('part');
    expect(replacedDocument({ type: 'assembly', request: { type: 'openAssembly', content: '', quality: null } })).toBe(
      'assembly',
    );
    expect(replacedDocument({ type: 'assembly', request: { type: 'saveAssembly' } })).toBeNull();
    expect(replacedDocument({ type: 'undo', quality: null })).toBeNull();
  });

  it('autosaves after a reply that changed the part or the assembly, not after one that only reads it', () => {
    const assembly = { type: 'assembly' as const, assembly: ASSEMBLY, meshes: [], translated: null };
    const part = { type: 'part' as const, part: EMPTY_PART, views: [], around: null, translated: null };
    expect(changesDocument({ type: 'edit', edit: { type: 'setRollback', position: 0 }, quality: null }, part)).toBe(
      true,
    );
    expect(
      changesDocument(
        {
          type: 'assembly',
          request: {
            type: 'setComponent',
            component: 1,
            fixed: true,
            suppressed: null,
            hidden: null,
            look: null,
            quality: null,
          },
        },
        assembly,
      ),
    ).toBe(true);
    expect(
      changesDocument({ type: 'assembly', request: { type: 'showExploded', view: null, quality: null } }, assembly),
    ).toBe(false);
    const placed: ReplyBody = { type: 'placed', occurrences: [], mates: [] };
    const ray = { path: [1], grab: [0, 0, 0], origin: [0, 0, 9], direction: [0, 0, -1] } as const;
    expect(changesDocument({ type: 'assembly', request: { type: 'drag', ...ray } }, placed)).toBe(false);
    expect(changesDocument({ type: 'assembly', request: { type: 'endDrag', quality: null } }, assembly)).toBe(true);
    expect(changesDocument({ type: 'undo', quality: null }, assembly)).toBe(true);
    expect(changesDocument({ type: 'refresh', quality: { chord: 1, angle: 1 } }, assembly)).toBe(false);
  });

  it('autosaves after what changes the open sketch or cage or drops its changes, not after a drag or a preview', () => {
    const closed = { type: 'sketchClosed' as const, part: null, views: [], around: null };
    expect(changesDocument({ type: 'editSketch', ops: [] }, closed)).toBe(true);
    expect(changesDocument({ type: 'undoSketch' }, closed)).toBe(true);
    expect(changesDocument({ type: 'cancelSketch' }, closed)).toBe(true);
    expect(changesDocument({ type: 'editSubd', ops: [], quality: null }, closed)).toBe(true);
    expect(changesDocument({ type: 'previewSketch', ops: [] }, closed)).toBe(false);
    expect(changesDocument({ type: 'openSketch', feature: 1, quality: null }, closed)).toBe(false);
  });

  it('names the part of a reply only when its request changed the part', () => {
    const part = { type: 'part' as const, part: EMPTY_PART, views: [], around: null, translated: null };
    expect(changedPart('edit', part)).toBe(EMPTY_PART);
    expect(changedPart('preview', part)).toBeNull();
    expect(changedPart('finishSketch', { type: 'sketchClosed', part: EMPTY_PART, views: [], around: null })).toBe(
      EMPTY_PART,
    );
    expect(changedPart('cancelSketch', { type: 'sketchClosed', part: null, views: [], around: null })).toBeNull();
    expect(changedPart('savePart', { type: 'partFile', content: '' })).toBeNull();
    expect(changedPart('finishSubd', { type: 'subdClosed', part: EMPTY_PART, views: [], around: null })).toBe(
      EMPTY_PART,
    );
    expect(changedPart('cancelSubd', { type: 'subdClosed', part: EMPTY_PART, views: [], around: null })).toBe(
      EMPTY_PART,
    );
    expect(changedPart('cancelSubd', { type: 'subdClosed', part: null, views: [], around: null })).toBeNull();
    expect(changedPart('editSubd', { type: 'subdSelection', elements: [] })).toBeNull();
  });
});
