// The search of commands: the commands whose name or tooltip match what the user types, best matches first.

/** A command as the search sees it. */
export interface SearchEntry {
  readonly id: string;
  /** The name of the command in the language of the UI. */
  readonly name: string;
  /** The longer explanation of the tooltip in the language of the UI. */
  readonly tip: string;
  readonly enabled: boolean;
}

/** How a word typed matches a command; a lower rank is a better match. */
const MATCH_RANK = {
  /** The name starts with the word. */
  namePrefix: 0,
  /** A word of the name starts with the word. */
  nameWordPrefix: 1,
  /** The name holds the word somewhere inside. */
  nameContains: 2,
  /** A word of the tooltip starts with the word. */
  tipWordPrefix: 3,
  /** The tooltip holds the word somewhere inside. */
  tipContains: 4,
} as const;

/** The words of a text: its runs of letters and digits, in lower case. */
function wordsOf(text: string): readonly string[] {
  return text
    .toLowerCase()
    .split(/[^\p{L}\p{N}]+/u)
    .filter((word) => word !== '');
}

/** The rank of one word typed against a command, or none if neither its name nor its tooltip holds it. */
function rankOf(word: string, name: string, tip: string): number | null {
  const lowerName = name.toLowerCase();
  const lowerTip = tip.toLowerCase();
  if (lowerName.startsWith(word)) {
    return MATCH_RANK.namePrefix;
  }
  if (wordsOf(name).some((candidate) => candidate.startsWith(word))) {
    return MATCH_RANK.nameWordPrefix;
  }
  if (lowerName.includes(word)) {
    return MATCH_RANK.nameContains;
  }
  if (wordsOf(tip).some((candidate) => candidate.startsWith(word))) {
    return MATCH_RANK.tipWordPrefix;
  }
  return lowerTip.includes(word) ? MATCH_RANK.tipContains : null;
}

/**
 * The commands whose name or tooltip hold every word of the query, case-insensitively, best match first. A command's
 * match is the sum of how well each word of the query matches it (see `MATCH_RANK`): the start of the name beats the
 * start of a word of the name, that beats the name holding the word inside, that the start of a word of the tooltip,
 * that the tooltip holding it inside. Equal matches list the enabled commands first, then in the order of `entries`.
 * A query without words matches nothing.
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
      const rank = rankOf(word, entry.name, entry.tip);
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
