// A database in the browser's IndexedDB, whose every transaction either gives its result or nothing.

/** Writes or reads in one transaction over the object stores it names; see `browserDatabase`. */
export type Transact = <T>(
  stores: readonly string[],
  mode: IDBTransactionMode,
  work: (store: (name: string) => IDBObjectStore, give: (value: T) => void) => void,
) => Promise<T | null>;

/**
 * The database `name` of the layout `version` in the IndexedDB `open` gives, e.g. `() => window.indexedDB`; `create`
 * makes the object stores of a database that is new. What is returned runs `work` in one transaction over object stores
 * and resolves with what it gave once the transaction committed; none if the database cannot be opened or the
 * transaction failed, which then changed nothing. A browser without IndexedDB, or one that refuses it (e.g. a private
 * window of some browsers), gives a database whose every transaction fails; it is opened again at the next use.
 *
 * # Preconditions
 * `version` rises with every change of the layout.
 */
export function browserDatabase(
  open: () => IDBFactory,
  name: string,
  version: number,
  create: (db: IDBDatabase) => void,
): Transact {
  /** The open database, or the opening of it, once asked for; none after it failed or another tab upgraded it. */
  let opened: Promise<IDBDatabase | null> | null = null;

  const database = (): Promise<IDBDatabase | null> => {
    if (opened !== null) {
      return opened;
    }
    const opening = new Promise<IDBDatabase | null>((resolve) => {
      let request: IDBOpenDBRequest;
      try {
        request = open().open(name, version);
      } catch {
        resolve(null);
        return;
      }
      request.addEventListener('upgradeneeded', () => create(request.result));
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

  return async <T>(
    stores: readonly string[],
    mode: IDBTransactionMode,
    work: (store: (name: string) => IDBObjectStore, give: (value: T) => void) => void,
  ): Promise<T | null> => {
    const db = await database();
    if (db === null) {
      return null;
    }
    return new Promise((resolve) => {
      let given: { readonly value: T } | null = null;
      try {
        const transaction = db.transaction([...stores], mode);
        transaction.addEventListener('complete', () => resolve(given === null ? null : given.value));
        transaction.addEventListener('abort', () => resolve(null));
        work(
          (store) => transaction.objectStore(store),
          (value) => {
            given = { value };
          },
        );
      } catch {
        resolve(null);
      }
    });
  };
}
