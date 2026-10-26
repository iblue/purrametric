// Where the client keeps the last saved state of the part beyond its own memory, so that the part survives a reload
// of the page. The content is the kernel's file format; only the kernel reads it.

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

/** The minimal interface of `localStorage` the autosave uses. */
export interface KeyValueStorage {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

/**
 * Autosave in a key-value storage such as `localStorage`, under `AUTOSAVE_KEY`.
 *
 * # Preconditions
 * None.
 */
export function keyValueAutosave(storage: KeyValueStorage): AutosaveStorage {
  return {
    load: () => {
      try {
        return storage.getItem(AUTOSAVE_KEY);
      } catch {
        // A disabled storage throws; nothing was kept then.
        return null;
      }
    },
    save: (content) => {
      try {
        storage.setItem(AUTOSAVE_KEY, content);
        return true;
      } catch {
        // A full or disabled storage throws; the content stays in the client's memory.
        return false;
      }
    },
  };
}
