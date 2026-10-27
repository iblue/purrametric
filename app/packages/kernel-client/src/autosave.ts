// Where the client keeps the last saved state of the part beyond its own memory, so that the part survives a reload
// of the page, and the safe access to the browser's key-value storages it and the UI keep things in. The content is the
// kernel's file format; only the kernel reads it.

/** Persistent storage for the autosaved part. */
export interface AutosaveStorage {
  /** The stored content, or none. */
  load(): string | null;
  /**
   * Stores the content, replacing the previous one.
   *
   * # Errors
   * Returns false if the storage refused it (e.g. full); the client still keeps the content in memory.
   */
  save(content: string): boolean;
}

/** The key under which the part is stored in `localStorage`. */
export const AUTOSAVE_KEY = 'purrametric.autosave';

/** The minimal interface of a browser's key-value storage (`localStorage`, `sessionStorage`); every call may throw. */
export interface KeyValueStorage {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

/**
 * A key-value storage that never throws: what cannot be read (no storage, a disabled one) is nothing, and a write says
 * whether the storage took the value (a full or disabled one does not).
 */
export interface SafeStorage {
  /** The value under `key`, or none if none is stored or the storage cannot be read. */
  read(key: string): string | null;
  /** Stores `value` under `key`; false if the storage refused it, which then keeps what it had. */
  write(key: string, value: string): boolean;
}

/**
 * The safe access to the storage `open` gives, e.g. `() => window.localStorage`: the browser throws on the access to a
 * disabled storage, and on reads and writes of one that is disabled or full. The one place that catches it.
 *
 * # Preconditions
 * None.
 */
export function safeStorage(open: () => KeyValueStorage): SafeStorage {
  let storage: KeyValueStorage | null;
  try {
    storage = open();
  } catch {
    storage = null;
  }
  return {
    read(key) {
      try {
        return storage?.getItem(key) ?? null;
      } catch {
        return null;
      }
    },
    write(key, value) {
      if (storage === null) {
        return false;
      }
      try {
        storage.setItem(key, value);
        return true;
      } catch {
        return false;
      }
    },
  };
}

/**
 * Autosave in a key-value storage such as `localStorage`, under `AUTOSAVE_KEY`: nothing is kept where the storage
 * cannot be read, and a refused write leaves the content in the client's memory only.
 *
 * # Preconditions
 * None.
 */
export function keyValueAutosave(storage: SafeStorage): AutosaveStorage {
  return {
    load: () => storage.read(AUTOSAVE_KEY),
    save: (content) => storage.write(AUTOSAVE_KEY, content),
  };
}
