import { afterEach, describe, expect, it, vi } from 'vitest';

import { AUTOSAVE_KEY, type KeyValueStorage, keyValueAutosave, safeStorage } from './autosave';
import { deferred } from './deferred';
import { type ExchangeTimes, exchangeTimes, observeExchanges } from './exchange-times';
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

describe('safeStorage', () => {
  it('reads and writes the storage it opens', () => {
    const kept = storage();
    const safe = safeStorage(() => kept);
    expect(safe.read('a')).toBeNull();
    expect(safe.write('a', 'b')).toBe(true);
    expect(kept.items.get('a')).toBe('b');
    expect(safe.read('a')).toBe('b');
  });

  it('reads nothing from a storage that throws on read', () => {
    expect(safeStorage(() => storage('read')).read('a')).toBeNull();
  });

  it('reports a write the storage refused by throwing', () => {
    expect(safeStorage(() => storage('write')).write('a', 'b')).toBe(false);
  });

  it('keeps nothing where opening the storage throws', () => {
    const disabled = safeStorage(() => {
      throw new Error('storage disabled');
    });
    expect(disabled.read('a')).toBeNull();
    expect(disabled.write('a', 'b')).toBe(false);
  });
});

describe('keyValueAutosave', () => {
  it('saves the content with its label under its key and loads both again', () => {
    const kept = storage();
    const autosave = keyValueAutosave(safeStorage(() => kept));
    expect(autosave.load()).toBeNull();
    expect(autosave.save({ content: '{"format":"part"}', label: 'bracket' })).toBe(true);
    expect(kept.items.get(AUTOSAVE_KEY)).toBe('{"label":"bracket","content":"{\\"format\\":\\"part\\"}"}');
    expect(autosave.load()).toEqual({ content: '{"format":"part"}', label: 'bracket' });
    expect(autosave.save({ content: 'part', label: null })).toBe(true);
    expect(autosave.load()).toEqual({ content: 'part', label: null });
  });

  it('loads a value that is no part with its label as the bare content of a part', () => {
    const kept = storage();
    const autosave = keyValueAutosave(safeStorage(() => kept));
    for (const value of ['{"format":"purrametric-part","version":1}', 'not json', '{"content":1,"label":null}']) {
      kept.items.set(AUTOSAVE_KEY, value);
      expect(autosave.load()).toEqual({ content: value, label: null });
    }
  });

  it('loads nothing from a storage that cannot be read, and reports a refused save', () => {
    expect(keyValueAutosave(safeStorage(() => storage('read'))).load()).toBeNull();
    expect(keyValueAutosave(safeStorage(() => storage('write'))).save({ content: 'part', label: null })).toBe(false);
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
    network: null,
    requestBytes: null,
    replyBytes: null,
    detail: null,
  };
}

/** The times of an exchange the browser started at `startedAt`. */
const timesFrom = (startedAt: number): ExchangeTimes => ({
  startedAt,
  requestedAt: startedAt + 1,
  answeredAt: startedAt + 5,
  receivedAt: startedAt + 6,
});

describe('exchangeTimes', () => {
  it('reads the times of an exchange from the entry of the browser', () => {
    const timing = { name: '/api/kernel', startTime: 10, requestStart: 11, responseStart: 15, responseEnd: 16 };
    expect(exchangeTimes(timing)).toEqual(timesFrom(10));
  });
});

/** An entry of the browser's record: the request to `name` with the times `times`. */
class Timing implements PerformanceEntry {
  readonly entryType = 'resource';
  readonly startTime: number;
  readonly duration: number;
  readonly requestStart: number;
  readonly responseStart: number;
  readonly responseEnd: number;
  constructor(
    readonly name: string,
    times: ExchangeTimes,
  ) {
    this.startTime = times.startedAt;
    this.duration = times.receivedAt - times.startedAt;
    this.requestStart = times.requestedAt;
    this.responseStart = times.answeredAt;
    this.responseEnd = times.receivedAt;
  }
  toJSON(): unknown {
    return { name: this.name, startTime: this.startTime, duration: this.duration };
  }
}

describe('observeExchanges', () => {
  /** An observer nothing is reported to: what the browser passes to a callback beside the entries. */
  const idle = new PerformanceObserver(() => undefined);
  /** What the page observes with the observer it made last, none while it observes nothing. */
  let observed: PerformanceObserverInit | null = null;
  /** Hands the observer the page made last the entries of the browser's record. */
  let hand: ((entries: readonly PerformanceEntry[]) => void) | null = null;

  /** The browser's observer, whose entries the test hands over. */
  class Observer {
    constructor(callback: PerformanceObserverCallback) {
      hand = (entries) => {
        const list = {
          getEntries: () => [...entries],
          getEntriesByType: (type: string) => entries.filter((timing) => timing.entryType === type),
          getEntriesByName: (name: string) => entries.filter((timing) => timing.name === name),
        };
        callback(list, idle);
      };
    }
    observe(what: PerformanceObserverInit): void {
      observed = what;
    }
    disconnect(): void {
      observed = null;
    }
  }

  afterEach(() => {
    vi.unstubAllGlobals();
  });

  it('reports the exchanges with the endpoint alone, until it is ended', () => {
    vi.stubGlobal('window', { location: { href: 'http://host:1/?kernel=http' } });
    vi.stubGlobal('PerformanceObserver', Observer);
    vi.stubGlobal('PerformanceResourceTiming', Timing);
    const reported: ExchangeTimes[] = [];
    const end = observeExchanges('/api/kernel', (times) => reported.push(times));
    expect(observed).toEqual({ type: 'resource' });
    const names = ['http://host:1/api/kernel', 'http://host:1/api/kernel/stop', 'http://host:1/font.woff2'];
    hand?.(names.map((name, i) => new Timing(name, timesFrom(i))));
    expect(reported).toEqual([timesFrom(0)]);
    end();
    expect(observed).toBeNull();
  });
});

describe('RequestLog', () => {
  it('puts the times of an exchange into the last entry sent before it, and drops those of none', () => {
    const log = new RequestLog();
    for (const id of [1, 2, 3]) log.add(entry(id));
    log.update(1, { sentAt: 10 });
    log.update(2, { sentAt: 20 });
    log.time(timesFrom(9));
    expect(log.entries.map(({ network }) => network)).toEqual([null, null, null]);
    log.time(timesFrom(20));
    log.time(timesFrom(11));
    expect(log.entries.map(({ network }) => network)).toEqual([timesFrom(11), timesFrom(20), null]);
  });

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
