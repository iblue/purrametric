// The part as the user's document: the name the user gave it, and whether the browser's library of parts holds it under
// that name. The kernel knows nothing of it; the store keeps it as the label of the kept part (see `KernelClient`), so
// that after a reload the name is always that of the part the autosave brings back.

/**
 * The part as the user's document.
 *
 * Invariants: `name` is a part name (`partName(name) === name`) or none; `stored` implies a name. The store keeps
 * them, in `AppState.document`.
 */
export interface PartDocument {
  /** The name the user gave the part, or none before the user named it. */
  readonly name: string | null;
  /**
   * Whether the library holds the part under `name`, as last stored: the entry may hold an older state of the part,
   * but saving it replaces that entry without asking.
   */
  readonly stored: boolean;
}

/** A part the user has not named and not stored: a new one, or one opened before parts had names. */
export const UNNAMED: PartDocument = { name: null, stored: false };

/**
 * The name a text the user typed gives a part: the text without white space around it; none if nothing is left.
 *
 * # Preconditions
 * None.
 */
export function partName(text: string): string | null {
  const name = text.trim();
  return name === '' ? null : name;
}

/**
 * The label the kernel client keeps with the part for a document: its JSON.
 *
 * # Preconditions
 * The invariants of `PartDocument` hold.
 */
export function documentLabel(document: PartDocument): string {
  return JSON.stringify({ name: document.name, stored: document.stored });
}

/**
 * The document a label of the kept part tells; a label that is none, or not one `documentLabel` wrote, tells an
 * unnamed part.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * Parses the label, O(its length).
 */
export function labelledDocument(label: string | null): PartDocument {
  if (label === null) {
    return UNNAMED;
  }
  let parsed: unknown;
  try {
    parsed = JSON.parse(label);
  } catch {
    return UNNAMED;
  }
  if (typeof parsed !== 'object' || parsed === null || !('name' in parsed) || !('stored' in parsed)) {
    return UNNAMED;
  }
  const { name, stored } = parsed;
  return typeof name === 'string' && partName(name) === name && typeof stored === 'boolean'
    ? { name, stored }
    : UNNAMED;
}
