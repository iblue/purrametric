// Where the client keeps the last saved state of the part beyond its own memory, so that the part survives a reload
// of the page, and the safe access to the browser's key-value storages it and the UI keep things in. The content is the
// kernel's file format; only the kernel reads it.

/**
 * The part the client keeps: its content with the application's label of it, stored in one write, so that the label
 * read back after a reload is always that of the content read with it.
 */
export interface KeptPart {
  /** The part in the kernel's file format. */
  readonly content: string;
  /** What the application tells about the part, e.g. the name the user gave it, opaque to the client; none if nothing. */
  readonly label: string | null;
}

/** Persistent storage for the autosaved part. */
export interface AutosaveStorage {
  /** The stored part, or none. */
  load(): KeptPart | null;
  /**
   * Stores the part, replacing the previous one.
   *
   * # Errors
   * Returns false if the storage refused it (e.g. full), which then keeps the previous part; the client still keeps
   * the part in memory.
   */
  save(kept: KeptPart): boolean;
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
 * Autosave in a key-value storage such as `localStorage`, under `AUTOSAVE_KEY`, as one JSON value
 * `{"label": …, "content": …}`: nothing is kept where the storage cannot be read, and a refused write leaves the part
 * in the client's memory only. A stored value that is not such an object is the bare content of a part kept before
 * labels were kept with it, and loads without a label.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * A load parses the stored value, a save writes the content escaped as a JSON string: O(size of the content) each.
 */
export function keyValueAutosave(storage: SafeStorage): AutosaveStorage {
  return {
    load: () => {
      const value = storage.read(AUTOSAVE_KEY);
      return value === null ? null : (keptPartIn(value) ?? { content: value, label: null });
    },
    save: (kept) => storage.write(AUTOSAVE_KEY, JSON.stringify({ label: kept.label, content: kept.content })),
  };
}

/** The kept part a stored value holds, or none if the value is not a part with its label. */
function keptPartIn(value: string): KeptPart | null {
  let parsed: unknown;
  try {
    parsed = JSON.parse(value);
  } catch {
    return null;
  }
  if (typeof parsed !== 'object' || parsed === null || !('content' in parsed) || !('label' in parsed)) {
    return null;
  }
  const { content, label } = parsed;
  return typeof content === 'string' && (typeof label === 'string' || label === null) ? { content, label } : null;
}
