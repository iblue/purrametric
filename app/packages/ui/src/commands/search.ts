// The search of commands: the commands whose name, further names or tooltip match what the user types, best matches
// first.
import { isMessageKey, type MessageKey } from '../i18n/i18n';

/** A command as the search sees it. */
export interface SearchEntry {
  readonly id: string;
  /** The name of the command in the language of the UI. */
  readonly name: string;
  /**
   * What the command is called elsewhere, in the language of the UI: names separated by `NAME_SEPARATOR`, or empty for
   * none. They only help to find it.
   */
  readonly alsoCalled: string;
  /** The longer explanation of the tooltip in the language of the UI. */
  readonly tip: string;
  readonly enabled: boolean;
}

/** What the key of the further names of a command starts with in the dictionaries; the id of the command follows. */
export const FURTHER_NAMES_PREFIX = 'find.';

/** What stands between two further names of a command in one text. */
const NAME_SEPARATOR = ',';

/** How a word typed matches a command; a lower rank is a better match. */
const MATCH_RANK = {
  /** The name starts with the word. */
  namePrefix: 0,
  /** A word of the name starts with the word. */
  nameWordPrefix: 1,
  /** The name holds the word somewhere inside. */
  nameContains: 2,
  /** A word of a further name starts with the word. */
  alsoCalledPrefix: 3,
  /** A word of the tooltip starts with the word. */
  tipWordPrefix: 4,
  /** The tooltip holds the word somewhere inside. */
  tipContains: 5,
} as const;

/** The words of a text: its runs of letters and digits, in lower case. */
function wordsOf(text: string): readonly string[] {
  return text
    .toLowerCase()
    .split(/[^\p{L}\p{N}]+/u)
    .filter((word) => word !== '');
}

/** Whether a word of a text starts with `word`. */
function startsAWord(text: string, word: string): boolean {
  return wordsOf(text).some((candidate) => candidate.startsWith(word));
}

/** The rank of one word typed against a command, or none if none of its texts holds it. */
function rankOf(word: string, { name, alsoCalled, tip }: SearchEntry): number | null {
  const lowerName = name.toLowerCase();
  const lowerTip = tip.toLowerCase();
  if (lowerName.startsWith(word)) {
    return MATCH_RANK.namePrefix;
  }
  if (startsAWord(name, word)) {
    return MATCH_RANK.nameWordPrefix;
  }
  if (lowerName.includes(word)) {
    return MATCH_RANK.nameContains;
  }
  if (startsAWord(alsoCalled, word)) {
    return MATCH_RANK.alsoCalledPrefix;
  }
  if (startsAWord(tip, word)) {
    return MATCH_RANK.tipWordPrefix;
  }
  return lowerTip.includes(word) ? MATCH_RANK.tipContains : null;
}

/**
 * The key of the text with the further names of the command `id` (see `SearchEntry.alsoCalled`), or none for a command
 * whose own name is what it is called everywhere.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(1).
 */
export function furtherNamesKey(id: string): MessageKey | null {
  const key = `${FURTHER_NAMES_PREFIX}${id}`;
  return isMessageKey(key) ? key : null;
}

/**
 * The further name of a command that explains why the query found it: the first that starts a word with the most words
 * of the query its own name does not hold; none if its own name holds all of them or no further name holds one.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(length of the names).
 */
export function foundAs(query: string, { name, alsoCalled }: SearchEntry): string | null {
  const missing = wordsOf(query).filter((word) => !name.toLowerCase().includes(word));
  let best: { readonly called: string; readonly held: number } | null = null;
  for (const called of alsoCalled.split(NAME_SEPARATOR)) {
    const held = missing.filter((word) => startsAWord(called, word)).length;
    if (held > (best?.held ?? 0)) {
      best = { called: called.trim(), held };
    }
  }
  return best?.called ?? null;
}

/**
 * The commands whose name, further names and tooltip hold every word of the query, case-insensitively, best match
 * first. A command's match is the sum of how well each word of the query matches it (see `MATCH_RANK`): the start of
 * the name beats the start of a word of the name, that beats the name holding the word inside, that the start of a word
 * of a further name, that the start of a word of the tooltip, that the tooltip holding it inside. Equal matches list the
 * enabled commands first, then in the order of `entries`. A query without words matches nothing.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(entries × length of their texts), plus the sort of the matches.
 */
export function searchCommands<E extends SearchEntry>(query: string, entries: readonly E[]): readonly E[] {
  const typed = wordsOf(query);
  if (typed.length === 0) {
    return [];
  }
  const ranked = entries.flatMap((entry, order) => {
    let total = 0;
    for (const word of typed) {
      const rank = rankOf(word, entry);
      if (rank === null) {
        return [];
      }
      total += rank;
    }
    return [{ entry, total, order }];
  });
  return ranked
    .toSorted((a, b) => a.total - b.total || Number(!a.entry.enabled) - Number(!b.entry.enabled) || a.order - b.order)
    .map(({ entry }) => entry);
}
