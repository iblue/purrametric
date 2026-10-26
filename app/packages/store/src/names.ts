// The table of names of the session and the readable text of a name. The kernel sends every name node once, with
// the first reply that refers to it; the table keeps them for the lifetime of the session. The text is built from the
// nodes with words the caller supplies, so that the UI can translate the tokens.
import type { NameBody, NameId, NameNode, Revived } from '@purrametric/protocol';

/** The name nodes of the session, by their id. */
export type NameTable = ReadonlyMap<NameId, Revived<NameBody>>;

/** The table before the kernel sent any name. */
export const EMPTY_NAMES: NameTable = new Map();

/**
 * Embedded names deeper than this are shortened to an ellipsis. A name of a face after a few features nests three to
 * four levels (a feature, a role, the sketch entity, its sketch); deeper levels make the text too long for a tooltip
 * or a tree row without telling the user more.
 */
export const NAME_TEXT_DEPTH = 4;

/** The words a name's text is built from, translated by the caller. */
export interface NameVocabulary {
  /** The text of a token of the kernel, e.g. `Extrude` or `Side`. */
  token(token: string): string;
  /** The text of a kind of link, e.g. `Piece`. */
  linkKind(kind: string): string;
  /** The text of a kind of evidence, e.g. `Around`. */
  evidence(kind: string): string;
  /** The word for an edge named by its faces. */
  readonly edge: string;
  /** The word for a vertex named by the objects around it. */
  readonly vertex: string;
  /** The word for an object merged from several. */
  readonly merged: string;
  /** What stands for embedded names beyond `NAME_TEXT_DEPTH`. */
  readonly ellipsis: string;
  /** The word that marks a link whose evidence does not tell the object apart reliably. */
  readonly ambiguous: string;
  /** The text of a name the table does not hold (a bug of the session, shown rather than hidden). */
  unknown(id: NameId): string;
  /** A number of the name, e.g. the 4 of `Line 4`. */
  number(value: number): string;
}

/**
 * Adds name nodes to the table.
 *
 * # Preconditions
 * The nodes belong to the session of the table.
 *
 * # Cost
 * O(names in the table) for the copy.
 */
export function addNames(table: NameTable, nodes: readonly Revived<NameNode>[]): NameTable {
  const next = new Map(table);
  for (const node of nodes) {
    next.set(node.id, node.body);
  }
  return next;
}

/**
 * The readable text of a name: `Extrude 1`, `Sketch 1 / Line 4`, `Extrude 1 · Side(Sketch 1 / Line 4)`,
 * `Edge(…, …)`, `Vertex(…)`, `Merged(…)`, and a link as `base ‹Feature: Kind, Evidence(…)›`, with the word for
 * ambiguous appended inside the brackets if the link is ambiguous.
 *
 * # Preconditions
 * None; names missing from the table are shown with `vocabulary.unknown`.
 *
 * # Cost
 * O(nodes of the name up to `NAME_TEXT_DEPTH`); shared nodes are visited once per occurrence.
 */
export function nameText(table: NameTable, id: NameId, vocabulary: NameVocabulary): string {
  return text(table, id, vocabulary, 0);
}

function text(table: NameTable, id: NameId, words: NameVocabulary, depth: number): string {
  if (depth > NAME_TEXT_DEPTH) {
    return words.ellipsis;
  }
  const body = table.get(id);
  if (!body) {
    return words.unknown(id);
  }
  const inner = (name: NameId) => text(table, name, words, depth + 1);
  const list = (names: readonly NameId[]) => names.map(inner).join(', ');
  switch (body.type) {
    case 'numbered': {
      const own = `${words.token(body.kind)} ${words.number(body.number)}`;
      return body.owner === null ? own : `${inner(body.owner)} / ${own}`;
    }
    case 'created':
      return `${inner(body.creator)} · ${words.token(body.role)}(${list(body.sources)})`;
    case 'edge':
      return `${words.edge}(${list(body.faces)})`;
    case 'vertex':
      return `${words.vertex}(${list(body.around)})`;
    case 'merged':
      return `${words.merged}(${list(body.parts)})`;
    case 'linked': {
      const { link } = body;
      const evidence = [
        ...link.evidence.names.map(inner),
        ...link.evidence.numbers.map((value) => words.number(value)),
        ...(link.rank === null ? [] : [words.number(link.rank)]),
      ].join(', ');
      return (
        `${inner(body.base)} ‹${inner(link.feature)}: ${words.linkKind(link.kind)}, ` +
        `${words.evidence(link.evidence.kind)}(${evidence})${link.ambiguous ? `, ${words.ambiguous}` : ''}›`
      );
    }
  }
}
