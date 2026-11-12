// The library of parts in the browser's IndexedDB: the entries (name and time) in one object store and the contents in
// another, so that listing the library reads no content. Every change is one transaction over both, so that an entry
// and its content are written, moved and removed together or not at all.
import { newestFirst, type PartLibrary, type StoredPart } from '@purrametric/store';

/** The name of the database. */
export const LIBRARY_DATABASE = 'purrametric.parts';

/** The version of the database's layout; a new layout raises it and moves the parts over in its upgrade. */
const LIBRARY_VERSION = 1;

/** The object store of the entries, keyed by their name. */
const ENTRIES = 'entries';

/** The object store of the contents, keyed by the name of their entry. */
const CONTENTS = 'contents';

/** The object stores of a transaction. */
interface Stores {
  readonly entries: IDBObjectStore;
  readonly contents: IDBObjectStore;
}

/** Whether a stored value is an entry; anything else (e.g. written by a later layout) is no entry. */
function isEntry(value: unknown): value is StoredPart {
  return (
    typeof value === 'object' &&
    value !== null &&
    'name' in value &&
    typeof value.name === 'string' &&
    'saved' in value &&
    typeof value.saved === 'number'
  );
}

/**
 * The library in the IndexedDB `open` gives, e.g. `() => window.indexedDB`, its parts stamped by `now` in milliseconds
 * since 1970. A browser without IndexedDB, or one that refuses it (e.g. a private window of some browsers), gives a
 * library whose every read and write fails; the database is opened again at the next use.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * `list` reads every entry, O(n log n) for n parts, and no content; `load`, `store`, `rename` and `remove` touch one or
 * two entries and their contents. Each is one transaction.
 */
export function indexedDbLibrary(open: () => IDBFactory, now: () => number): PartLibrary {
  /** The open database, or the opening of it, once asked for; none after it failed or another tab upgraded it. */
  let opened: Promise<IDBDatabase | null> | null = null;

  const database = (): Promise<IDBDatabase | null> => {
    if (opened !== null) {
      return opened;
    }
    const opening = new Promise<IDBDatabase | null>((resolve) => {
      let request: IDBOpenDBRequest;
      try {
        request = open().open(LIBRARY_DATABASE, LIBRARY_VERSION);
      } catch {
        resolve(null);
        return;
      }
      request.addEventListener('upgradeneeded', () => {
        request.result.createObjectStore(ENTRIES, { keyPath: 'name' });
        request.result.createObjectStore(CONTENTS);
      });
      request.addEventListener('success', () => {
        const db = request.result;
        // A tab with a later layout asks for the database: this one gives it up and opens it again when it needs it.
        db.addEventListener('versionchange', () => {
          db.close();
          opened = null;
        });
        resolve(db);
      });
      request.addEventListener('error', () => resolve(null));
      request.addEventListener('blocked', () => resolve(null));
    }).then((db) => {
      if (db === null) {
        opened = null;
      }
      return db;
    });
    opened = opening;
    return opening;
  };

  /**
   * Runs `work` in one transaction over both stores and resolves with what it gave once the transaction committed;
   * none if the database cannot be opened or the transaction failed, which then changed nothing.
   */
  const transact = async <T>(
    mode: IDBTransactionMode,
    work: (stores: Stores, give: (value: T) => void) => void,
  ): Promise<T | null> => {
    const db = await database();
    if (db === null) {
      return null;
    }
    return new Promise((resolve) => {
      let given: { readonly value: T } | null = null;
      try {
        const transaction = db.transaction([ENTRIES, CONTENTS], mode);
        transaction.addEventListener('complete', () => resolve(given === null ? null : given.value));
        transaction.addEventListener('abort', () => resolve(null));
        work({ entries: transaction.objectStore(ENTRIES), contents: transaction.objectStore(CONTENTS) }, (value) => {
          given = { value };
        });
      } catch {
        resolve(null);
      }
    });
  };

  return {
    list: () =>
      transact<readonly StoredPart[]>('readonly', ({ entries }, give) => {
        const all = entries.getAll();
        all.addEventListener('success', () => {
          const values: readonly unknown[] = all.result;
          give(newestFirst(values.filter(isEntry)));
        });
      }),

    load: (name) =>
      transact<string | null>('readonly', ({ contents }, give) => {
        const content = contents.get(name);
        content.addEventListener('success', () => {
          const value: unknown = content.result;
          give(typeof value === 'string' ? value : null);
        });
      }),

    async store(name, content, replace) {
      const result = await transact<'stored' | 'taken'>('readwrite', ({ entries, contents }, give) => {
        const existing = entries.getKey(name);
        existing.addEventListener('success', () => {
          if (existing.result !== undefined && !replace) {
            give('taken');
            return;
          }
          entries.put({ name, saved: now() });
          contents.put(content, name);
          give('stored');
        });
      });
      return result ?? 'failed';
    },

    async rename(from, to, replace) {
      const result = await transact<'renamed' | 'taken' | 'missing'>('readwrite', ({ entries, contents }, give) => {
        const source = entries.get(from);
        source.addEventListener('success', () => {
          const entry: unknown = source.result;
          if (!isEntry(entry)) {
            give('missing');
            return;
          }
          const target = entries.getKey(to);
          target.addEventListener('success', () => {
            if (target.result !== undefined && !replace) {
              give('taken');
              return;
            }
            const content = contents.get(from);
            content.addEventListener('success', () => {
              const value: unknown = content.result;
              if (typeof value !== 'string') {
                give('missing');
                return;
              }
              entries.delete(from);
              contents.delete(from);
              entries.put({ name: to, saved: entry.saved });
              contents.put(value, to);
              give('renamed');
            });
          });
        });
      });
      return result ?? 'failed';
    },

    async remove(name) {
      const result = await transact<true>('readwrite', ({ entries, contents }, give) => {
        entries.delete(name);
        contents.delete(name);
        give(true);
      });
      return result ?? false;
    },
  };
}
