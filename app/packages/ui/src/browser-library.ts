// The library of parts in the browser's IndexedDB: the entries (name and time) in one object store and the contents in
// another, so that listing the library reads no content. Every change is one transaction over both, so that an entry
// and its content are written, moved and removed together or not at all.
import { newestFirst, type PartLibrary, type StoredPart } from '@purrametric/store';

import { browserDatabase } from './browser-database';

/** The name of the database. */
export const LIBRARY_DATABASE = 'purrametric.parts';

/** The version of the database's layout; a new layout raises it and moves the parts over in its upgrade. */
const LIBRARY_VERSION = 1;

/** The object store of the entries, keyed by their name. */
const ENTRIES = 'entries';

/** The object store of the contents, keyed by the name of their entry. */
const CONTENTS = 'contents';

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
  const transact = browserDatabase(open, LIBRARY_DATABASE, LIBRARY_VERSION, (db) => {
    db.createObjectStore(ENTRIES, { keyPath: 'name' });
    db.createObjectStore(CONTENTS);
  });

  return {
    list: () =>
      transact<readonly StoredPart[]>([ENTRIES, CONTENTS], 'readonly', (store, give) => {
        const entries = store(ENTRIES);
        const all = entries.getAll();
        all.addEventListener('success', () => {
          const values: readonly unknown[] = all.result;
          give(newestFirst(values.filter(isEntry)));
        });
      }),

    load: (name) =>
      transact<string | null>([ENTRIES, CONTENTS], 'readonly', (store, give) => {
        const contents = store(CONTENTS);
        const content = contents.get(name);
        content.addEventListener('success', () => {
          const value: unknown = content.result;
          give(typeof value === 'string' ? value : null);
        });
      }),

    async store(name, content, replace) {
      const result = await transact<'stored' | 'taken'>([ENTRIES, CONTENTS], 'readwrite', (store, give) => {
        const entries = store(ENTRIES);
        const contents = store(CONTENTS);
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
      const result = await transact<'renamed' | 'taken' | 'missing'>(
        [ENTRIES, CONTENTS],
        'readwrite',
        (store, give) => {
          const entries = store(ENTRIES);
          const contents = store(CONTENTS);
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
        },
      );
      return result ?? 'failed';
    },

    async remove(name) {
      const result = await transact<true>([ENTRIES, CONTENTS], 'readwrite', (store, give) => {
        const entries = store(ENTRIES);
        const contents = store(CONTENTS);
        entries.delete(name);
        contents.delete(name);
        give(true);
      });
      return result ?? false;
    },
  };
}
