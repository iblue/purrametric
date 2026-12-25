// The table of names of the session, and two readable forms of a name: the full text, which tells every object apart
// (for the debug tools and bug reports), and the short label the user reads where an object is selected or listed.
// The kernel sends every name node once, with the first reply that refers to it; the table keeps them for the lifetime
// of the session. Both forms are built from the nodes with words the caller supplies, so that the UI can translate
// the tokens.
import type { NameBody, NameId, NameNode, Revived } from '@purrametric/protocol';

/** A list of names with one toggled: removed if it is in it, else appended. */
export function toggled(names: readonly NameId[], name: NameId): readonly NameId[] {
  return names.includes(name) ? names.filter((other) => other !== name) : [...names, name];
}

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
  /** The noun of an object by its role in the feature that created it, e.g. `Side face` for `Side`. */
  role(role: string): string;
  /** An object of a whole, e.g. `Side face of Extrude 2` for the part `Side face` and the whole `Extrude 2`. */
  owned(part: string, whole: string): string;
  /** A list of words, e.g. `Extrude 1 and Cut 1`. */
  list(items: readonly string[]): string;
  /** What the user calls the component of the assembly at `path` from the root, e.g. `Bracket<2>`; none without one. */
  component(path: readonly NameId[]): string | null;
  /**
   * What the user calls the components named `name`, at any depth of the assembly; none if there is none, or if they
   * are called differently, as components of two assemblies of the document can have one name.
   */
  componentNamed(name: NameId): string | null;
}

/** An object of another component of the assembly, as the part edited in context names it. */
export interface ComponentObject {
  /** The component, from the root of the assembly down. */
  readonly path: readonly NameId[];
  /** The object by its name in the part of the component. */
  readonly object: NameId;
}

/** Whether a name is that of a component of an assembly. */
function isComponent(body: Revived<NameBody> | undefined): boolean {
  return body?.type === 'numbered' && body.owner === null && body.kind === 'Component';
}

/**
 * The component and the object of it that `id` names, where it is the name a part edited in context knows an object of
 * another component by: the object's own name copied by each component of the path, the innermost first. None for every
 * other name.
 *
 * # Cost
 * O(components of the path).
 */
export function componentObject(table: NameTable, id: NameId): ComponentObject | null {
  const path: NameId[] = [];
  let object = id;
  for (;;) {
    const body = table.get(object);
    const [source, ...others] = body?.type === 'created' ? body.sources : [];
    if (
      body?.type !== 'created' ||
      body.role !== 'Copy' ||
      source === undefined ||
      others.length > 0 ||
      !isComponent(table.get(body.creator))
    ) {
      return path.length === 0 ? null : { path, object };
    }
    path.push(body.creator);
    object = source;
  }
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
      const own = numberedOwn(body, words);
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

/**
 * The short label of a name, for the user where an object is selected or listed: the object's kind and the features
 * it comes from, without the sources and links that tell it apart from its neighbours. `Extrude 1`,
 * `Line 4 of Sketch 1`, `Side face of Extrude 2` (a face by the noun of its role), `Body of Extrude 1`,
 * `Edge of Extrude 1 and Cut 1` (an edge or a vertex by the features of the faces around it), a merged object by the
 * distinct labels of its parts, and a linked object as its base; a component of the assembly by what the user calls it
 * where that is one name, and an object of another component as its own label there with the component,
 * `Edge of Extrude 1 of Bracket<2>`. Two objects can have the same label; where they must
 * be told apart, `nameText` does it.
 *
 * The faces of an extrusion keep the kernel's roles (start and end face) rather than top and bottom, which would be
 * wrong for an extrusion downwards or a cut.
 *
 * # Preconditions
 * None; names missing from the table are shown with `vocabulary.unknown`.
 *
 * # Cost
 * O(nodes of the name up to `NAME_TEXT_DEPTH`); shared nodes are visited once per occurrence.
 */
export function nameLabel(table: NameTable, id: NameId, vocabulary: NameVocabulary): string {
  return label(table, id, vocabulary, 0);
}

function label(table: NameTable, id: NameId, words: NameVocabulary, depth: number): string {
  if (depth > NAME_TEXT_DEPTH) {
    return words.ellipsis;
  }
  const body = table.get(id);
  if (!body) {
    return words.unknown(id);
  }
  const inner = (name: NameId) => label(table, name, words, depth + 1);
  const outside = componentObject(table, id);
  if (outside !== null) {
    const { path, object } = outside;
    // The object is no part of the component's name: it is as deep as it would be in its own part.
    return words.owned(label(table, object, words, depth), componentLabel(table, path, words));
  }
  const ofFeatures = (part: string, names: readonly NameId[]) => {
    const features = distinct(names.flatMap((name) => featuresOf(table, name, depth + 1)));
    return words.owned(part, words.list(distinct(features.map(inner))));
  };
  switch (body.type) {
    case 'numbered': {
      const own = numberedOwn(body, words);
      if (isComponent(body)) {
        return words.componentNamed(id) ?? own;
      }
      return body.owner === null ? own : words.owned(own, inner(body.owner));
    }
    case 'created':
      return words.owned(words.role(body.role), inner(body.creator));
    case 'edge':
      return ofFeatures(words.edge, body.faces);
    case 'vertex':
      return ofFeatures(words.vertex, body.around);
    case 'merged':
      return words.list(distinct(body.parts.map(inner)));
    case 'linked':
      return inner(body.base);
  }
}

/** What the user calls the component at `path`, or the components of the path as numbered if there is none now. */
function componentLabel(table: NameTable, path: readonly NameId[], words: NameVocabulary): string {
  return words.component(path) ?? words.list(path.map((component) => ownNameLabel(table, component, words)));
}

/**
 * The short label of a name without the whole it belongs to, for a list whose context names the whole already (e.g. the
 * constraints of the open sketch): `Constraint 2` for `Constraint 2 of Sketch 1`. A name that is not numbered within an
 * owner has no part to leave out and gets its `nameLabel`.
 *
 * # Preconditions
 * None; names missing from the table are shown with `vocabulary.unknown`.
 *
 * # Cost
 * O(1) for a numbered name, else that of `nameLabel`.
 */
export function ownNameLabel(table: NameTable, id: NameId, vocabulary: NameVocabulary): string {
  const body = table.get(id);
  return body?.type === 'numbered' ? numberedOwn(body, vocabulary) : nameLabel(table, id, vocabulary);
}

/** A numbered name by itself, without its owner: its kind and number, e.g. `Line 4`. */
function numberedOwn(body: Extract<Revived<NameBody>, { readonly type: 'numbered' }>, words: NameVocabulary): string {
  return `${words.token(body.kind)} ${words.number(body.number)}`;
}

/**
 * The features a name comes from, without repetition: a feature itself, the feature of the owner of a numbered name
 * or the creator of a created one, and those of the parts of an edge, a vertex or a merged object. A name missing
 * from the table, or nested deeper than `NAME_TEXT_DEPTH`, stands for itself.
 */
function featuresOf(table: NameTable, id: NameId, depth: number): readonly NameId[] {
  const body = table.get(id);
  if (!body || depth > NAME_TEXT_DEPTH) {
    return [id];
  }
  const of = (names: readonly NameId[]) => distinct(names.flatMap((name) => featuresOf(table, name, depth + 1)));
  switch (body.type) {
    case 'numbered':
      return body.owner === null ? [id] : of([body.owner]);
    case 'created':
      return of([body.creator]);
    case 'edge':
      return of(body.faces);
    case 'vertex':
      return of(body.around);
    case 'merged':
      return of(body.parts);
    case 'linked':
      return of([body.base]);
  }
}

/** The items without repetition, in the order they first occur. */
function distinct<T>(items: readonly T[]): T[] {
  return [...new Set(items)];
}
