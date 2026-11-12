// The library of parts the browser keeps for the user: parts stored by name, in the kernel's file format, which the
// store saves into and opens from. The store defines what it needs; the application chooses where the parts live (the
// browser's IndexedDB, or memory in tests).

/** An entry of the library, without its content. */
export interface StoredPart {
  /** Its name, a part name (see `partName`); unique in the library. */
  readonly name: string;
  /** When it was last stored, in milliseconds since 1970 (UTC). */
  readonly saved: number;
}

/** What came of storing a part. */
export type StoreResult =
  | 'stored'
  /** Another part has the name, and it was not to be replaced. */
  | 'taken'
  /** The library could not be written, e.g. because the browser's storage is full or disabled. */
  | 'failed';

/** What came of renaming an entry. */
export type RenameResult =
  | 'renamed'
  /** Another part has the new name, and it was not to be replaced. */
  | 'taken'
  /** The library holds no part under the old name (e.g. another tab removed it). */
  | 'missing'
  /** The library could not be read or written. */
  | 'failed';

/** Parts stored by name. Every method resolves; none rejects. */
export interface PartLibrary {
  /**
   * The entries, the most recently stored first (see `newestFirst`).
   *
   * # Errors
   * None if the library cannot be read.
   */
  list(): Promise<readonly StoredPart[] | null>;
  /**
   * The content of the part stored under `name`.
   *
   * # Errors
   * None if no part has the name or the library cannot be read.
   */
  load(name: string): Promise<string | null>;
  /**
   * Stores `content` under `name`, stamped with the time now; an entry of that name is replaced if `replace`, else the
   * library stays as it was.
   *
   * # Preconditions
   * `name` is a part name.
   */
  store(name: string, content: string, replace: boolean): Promise<StoreResult>;
  /**
   * Moves the entry `from` to the name `to`, with its content and time, in one step: either both or neither change. An
   * entry of the name `to` is replaced if `replace`, else the library stays as it was.
   *
   * # Preconditions
   * `from` and `to` are part names and differ.
   */
  rename(from: string, to: string, replace: boolean): Promise<RenameResult>;
  /**
   * Removes the entry `name`, if there is one.
   *
   * # Errors
   * False if the library could not be written.
   */
  remove(name: string): Promise<boolean>;
}

/**
 * The entries in the order `PartLibrary.list` gives: the most recently stored first, those stored at the same time by
 * name; copies with the name and the time only.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(n log n) for n entries; two arrays of n.
 */
export function newestFirst(entries: readonly StoredPart[]): StoredPart[] {
  return entries
    .toSorted((a, b) => b.saved - a.saved || (a.name < b.name ? -1 : a.name > b.name ? 1 : 0))
    .map((entry) => ({ name: entry.name, saved: entry.saved }));
}

/** A part in a library in memory. */
interface Held {
  readonly content: string;
  readonly saved: number;
}

/**
 * A library in memory, for tests and for an application without a storage of its own; `now` stamps the stored parts,
 * in milliseconds since 1970.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * `list` is O(n log n) for n entries, the other methods O(1).
 */
export function memoryLibrary(now: () => number): PartLibrary {
  const parts = new Map<string, Held>();
  return {
    list: () => Promise.resolve(newestFirst([...parts].map(([name, { saved }]) => ({ name, saved })))),
    load: (name) => Promise.resolve(parts.get(name)?.content ?? null),
    store(name, content, replace) {
      if (!replace && parts.has(name)) {
        return Promise.resolve('taken');
      }
      parts.set(name, { content, saved: now() });
      return Promise.resolve('stored');
    },
    rename(from, to, replace) {
      const part = parts.get(from);
      if (part === undefined) {
        return Promise.resolve('missing');
      }
      if (!replace && parts.has(to)) {
        return Promise.resolve('taken');
      }
      parts.delete(from);
      parts.set(to, part);
      return Promise.resolve('renamed');
    },
    remove(name) {
      parts.delete(name);
      return Promise.resolve(true);
    },
  };
}
