// The selection queries of the SubD mode: loops, rings, growing, shrinking, the path between two elements, the linked
// components, the sets Select Similar finds, everything and the inverse. The kernel answers them from the cage as it
// shows it; the UI never walks the cage, it takes the elements the kernel names into the selection.
import type { Revived, SubdElement, SubdKind, SubdKinds, SubdSelectQuery, SubdSimilar } from '@purrametric/protocol';
import type { App } from '@purrametric/store';

import { meetsNeed, type SelectionNeed, selectedElements } from './tool';

/** How the elements a query finds join the selection: replace it, or extend it. */
export type QueryHow = 'replace' | 'extend';

/** What a query is asked about: the selected elements in the order they were selected, and the kinds a click selects. */
export interface QueryInput {
  readonly selection: readonly Revived<SubdElement>[];
  readonly kinds: SubdKinds;
}

/** A selection query of the commands, with what it needs selected and what it does with its answer. */
export interface QueryCommand {
  /** The id of the command is `subd.<id>`. */
  readonly id: string;
  /** What must be selected for it. */
  readonly needs: SelectionNeed;
  readonly how: QueryHow;
  /** The queries it asks; the elements of all answers are taken together. */
  queries(input: QueryInput): readonly Revived<SubdSelectQuery>[];
}

/**
 * Whether the command can ask its query for the selection: what it needs is selected, and it has a question to ask. A
 * query that works on a selection (Grow, Shrink, Linked) has nothing to ask about an empty one.
 *
 * # Cost
 * O(selected elements).
 */
export function canAsk(query: QueryCommand, input: QueryInput): boolean {
  return meetsNeed(query.needs, selectedElements(input.selection)) && query.queries(input).length > 0;
}

/** Asks the queries and takes the elements into the selection; nothing if one is not answered. */
export async function selectBy(app: App, queries: readonly Revived<SubdSelectQuery>[], how: QueryHow): Promise<void> {
  const answers = await Promise.all(queries.map((query) => app.actions.selectSubd(query)));
  const found: Revived<SubdElement>[] = [];
  for (const answer of answers) {
    if (answer === null) {
      return;
    }
    found.push(...answer);
  }
  if (how === 'replace') {
    app.actions.setSubdSelection(found);
  } else {
    app.actions.addSubdSelection(found);
  }
}

/** The selected elements of one kind, in the order they were selected. */
function ofKind(selection: readonly Revived<SubdElement>[], kind: SubdKind): readonly Revived<SubdElement>[] {
  return selection.filter((element) => element.kind === kind);
}

/** The last two of the elements, the earlier first; none with fewer than two. */
function lastTwo(
  elements: readonly Revived<SubdElement>[],
): readonly [Revived<SubdElement>, Revived<SubdElement>] | null {
  const first = elements[elements.length - 2];
  const second = elements[elements.length - 1];
  return first === undefined || second === undefined ? null : [first, second];
}

/** The need of a query that works on any selected elements. */
const ANY_ELEMENTS: SelectionNeed = [{ vertex: { min: 1 } }, { edge: { min: 1 } }, { face: { min: 1 } }];

/** The queries of the commands, by id. */
export const QUERY_COMMANDS: readonly QueryCommand[] = [
  {
    id: 'loop',
    needs: [{ edge: { min: 1 } }],
    how: 'extend',
    queries: ({ selection }) => ofKind(selection, 'edge').map((edge) => ({ type: 'loop', edge })),
  },
  {
    id: 'ring',
    needs: [{ edge: { min: 1 } }],
    how: 'extend',
    queries: ({ selection }) => ofKind(selection, 'edge').map((edge) => ({ type: 'ring', edge })),
  },
  {
    id: 'faceLoop',
    needs: [{ face: { min: 2 } }],
    how: 'extend',
    queries({ selection }) {
      const pair = lastTwo(ofKind(selection, 'face'));
      return pair === null ? [] : [{ type: 'faceLoop', first: pair[0], second: pair[1] }];
    },
  },
  {
    id: 'grow',
    needs: ANY_ELEMENTS,
    how: 'replace',
    queries: ({ selection }) => [{ type: 'grow', elements: selection }],
  },
  {
    id: 'shrink',
    needs: ANY_ELEMENTS,
    how: 'replace',
    queries: ({ selection }) => [{ type: 'shrink', elements: selection }],
  },
  {
    id: 'between',
    needs: [{ vertex: { min: 2 } }, { edge: { min: 2 } }, { face: { min: 2 } }],
    how: 'replace',
    queries({ selection }) {
      const pair = lastTwo(selection);
      return pair === null ? [] : [{ type: 'between', first: pair[0], second: pair[1] }];
    },
  },
  {
    id: 'linked',
    needs: ANY_ELEMENTS,
    how: 'replace',
    queries: ({ selection }) => [{ type: 'linked', elements: selection }],
  },
  {
    id: 'selectAll',
    needs: [{}],
    how: 'replace',
    queries: ({ kinds }) => [{ type: 'all', kinds }],
  },
  {
    id: 'invert',
    needs: [{}],
    how: 'replace',
    queries: ({ selection, kinds }) => [{ type: 'invert', elements: selection, kinds }],
  },
];

/** What Select Similar finds, with the id of its command. */
export const SIMILAR_COMMANDS: readonly { readonly id: string; readonly kind: SubdSimilar }[] = [
  { id: 'similarCreased', kind: 'creasedEdges' },
  { id: 'similarSemiSharp', kind: 'semiSharpEdges' },
  { id: 'similarBoundary', kind: 'boundaryEdges' },
  { id: 'similarIrregular', kind: 'irregularVertices' },
  { id: 'similarNonQuad', kind: 'nonQuadFaces' },
];
