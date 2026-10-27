// The words of names in a language: the translated tokens of the kernel and the words of the name's structure.
import type { NameVocabulary } from '@purrametric/store';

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

/**
 * The vocabulary of names in a language.
 *
 * # Preconditions
 * None.
 */
export function nameVocabulary(locale: Locale): NameVocabulary {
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
  };
}
