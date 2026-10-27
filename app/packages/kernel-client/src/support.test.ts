import { describe, expect, it } from 'vitest';

import { AUTOSAVE_KEY, type KeyValueStorage, keyValueAutosave } from './autosave';
import { deferred } from './deferred';
import { LOG_LIMIT, RequestLog, type RequestLogEntry } from './request-log';

/** A storage in memory that throws on read or on write when told to. */
function storage(throwsOn: 'read' | 'write' | null = null): KeyValueStorage & { readonly items: Map<string, string> } {
  const items = new Map<string, string>();
  return {
    items,
    getItem: (key) => {
      if (throwsOn === 'read') {
        throw new Error('storage disabled');
      }
      return items.get(key) ?? null;
    },
    setItem: (key, value) => {
      if (throwsOn === 'write') {
        throw new Error('quota exceeded');
      }
      items.set(key, value);
    },
  };
}

describe('keyValueAutosave', () => {
  it('saves the content under its key and loads it again', () => {
    const kept = storage();
    const autosave = keyValueAutosave(kept);
    expect(autosave.load()).toBeNull();
    expect(autosave.save('part')).toBe(true);
    expect(kept.items.get(AUTOSAVE_KEY)).toBe('part');
    expect(autosave.load()).toBe('part');
  });

  it('loads nothing from a storage that throws on read', () => {
    expect(keyValueAutosave(storage('read')).load()).toBeNull();
  });

  it('reports a write the storage refused by throwing', () => {
    expect(keyValueAutosave(storage('write')).save('part')).toBe(false);
  });
});

/** An entry of the log, queued and not sent. */
function entry(id: number): RequestLogEntry {
  return {
    id,
    type: 'undo',
    tag: null,
    purpose: 'user',
    status: 'queued',
    queuedAt: id,
    sentAt: null,
    doneAt: null,
    requestBytes: null,
    replyBytes: null,
    detail: null,
  };
}

describe('RequestLog', () => {
  it('keeps the newest entries up to the limit, oldest first', () => {
    const log = new RequestLog();
    for (let id = 1; id <= LOG_LIMIT + 2; id++) {
      log.add(entry(id));
    }
    expect(log.entries).toHaveLength(LOG_LIMIT);
    expect(log.entries[0]?.id).toBe(3);
    expect(log.entries.at(-1)?.id).toBe(LOG_LIMIT + 2);
  });

  it('replaces a changed entry by a copy and leaves the others as they are', () => {
    const log = new RequestLog();
    log.add(entry(1));
    log.add(entry(2));
    const [first, second] = log.entries;
    log.update(2, { status: 'ok', doneAt: 9 });
    expect(log.entries[0]).toBe(first);
    expect(log.entries[1]).not.toBe(second);
    expect(log.entries[1]).toMatchObject({ id: 2, status: 'ok', doneAt: 9 });
  });

  it('leaves an entry already dropped dropped', () => {
    const log = new RequestLog();
    for (let id = 1; id <= LOG_LIMIT + 1; id++) {
      log.add(entry(id));
    }
    const before = log.entries.map((e) => e.status);
    log.update(1, { status: 'ok' });
    expect(log.entries.some((e) => e.id === 1)).toBe(false);
    expect(log.entries.map((e) => e.status)).toEqual(before);
  });
});

describe('deferred', () => {
  it('resolves its promise from outside', async () => {
    const pending = deferred<number>();
    pending.resolve(7);
    await expect(pending.promise).resolves.toBe(7);
  });

  it('rejects its promise from outside, and settling again has no effect', async () => {
    const pending = deferred<number>();
    const reason = new Error('refused');
    pending.reject(reason);
    pending.resolve(7);
    await expect(pending.promise).rejects.toBe(reason);
  });
});
