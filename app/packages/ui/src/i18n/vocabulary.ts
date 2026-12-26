// The words of names in a language: the translated tokens of the kernel, the words of the name's structure, and what the
// user calls the components of the assembly shown.
import type { AssemblyView, NameId, OccurrenceView, Revived } from '@purrametric/protocol';
import { type NameVocabulary, occurrenceAt } from '@purrametric/store';

import { occurrenceText } from '../assembly/labels';
import { isMessageKey, listText, type Locale, translate } from './i18n';

/**
 * The text of an identifier of the kernel (a token, a link or evidence kind) under a key prefix. An identifier
 * without a translation, which a newer kernel may send, shows as the identifier itself: it is a code, like the
 * number in the name, and hiding it would make two names look alike.
 */
function identifier(locale: Locale, prefix: string, id: string): string {
  const key = `${prefix}.${id}`;
  return isMessageKey(key) ? translate(locale, key) : id;
}

/** What the user calls each of `occurrences` of `assembly`. */
function occurrenceTexts(
  assembly: Revived<AssemblyView>,
  occurrences: readonly Revived<OccurrenceView>[],
  locale: Locale,
): readonly string[] {
  return occurrences.map((occurrence) =>
    occurrenceText(assembly, occurrence, (key, params) => translate(locale, key, params)),
  );
}

/** What the user calls the component of `assembly` at `path`; none if there is none. */
function componentText(assembly: Revived<AssemblyView>, path: readonly NameId[], locale: Locale): string | null {
  const occurrence = occurrenceAt(assembly, path);
  return occurrence && (occurrenceTexts(assembly, [occurrence], locale)[0] ?? null);
}

/** What the user calls the components of `assembly` named `name`; none if there is none, or if the texts differ. */
function namedText(assembly: Revived<AssemblyView>, name: NameId, locale: Locale): string | null {
  const named = assembly.occurrences.filter(({ path }) => path.at(-1) === name);
  const [text, ...others] = new Set(occurrenceTexts(assembly, named, locale));
  return text === undefined || others.length > 0 ? null : text;
}

/**
 * The vocabulary of names in a language, with the components called as `assembly` shows them; without one by their
 * numbers alone.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(1); each component asked for O(occurrences · path length).
 */
export function nameVocabulary(locale: Locale, assembly: Revived<AssemblyView> | null = null): NameVocabulary {
  return {
    token: (token) => identifier(locale, 'token', token),
    linkKind: (kind) => identifier(locale, 'link', kind),
    evidence: (kind) => identifier(locale, 'evidence', kind),
    edge: translate(locale, 'name.edge'),
    vertex: translate(locale, 'name.vertex'),
    merged: translate(locale, 'name.merged'),
    ellipsis: translate(locale, 'name.ellipsis'),
    ambiguous: translate(locale, 'name.ambiguous'),
    unknown: (id) => translate(locale, 'name.unknown', { id: String(id) }),
    // Numbers of names are counters, written without grouping (Line 1000, not Line 1.000).
    number: (value) => String(value),
    // A role without a noun of its own (e.g. `Region`, `Body`) is named by its token.
    role: (role) => {
      const key = `role.${role}`;
      return isMessageKey(key) ? translate(locale, key) : identifier(locale, 'token', role);
    },
    owned: (part, whole) => translate(locale, 'name.owned', { part, whole }),
    list: (items) => listText(locale, items),
    component: (path) => assembly && componentText(assembly, path, locale),
    componentNamed: (name) => assembly && namedText(assembly, name, locale),
  };
}
