// An assembly for the tests of the assembly's UI: a root with a part placed twice (components 11 and 12, 12 fixed), a
// part of the library placed once (13, hidden), a nested assembly (14) with a part inside (15), an instance of a linear
// pattern of 11 (16), the mirror image of 11 (17), an exploded view (30) with one step (31) and a mate of 11 and 12
// (40), which leaves 11 three degrees of freedom. The meshes are those of the two parts and of the mirror image (as the
// store holds them, the bracket's with the face the mate relates, its edge and its vertex; as the kernel double sends
// them, without faces); the nested assembly is drawn by the part inside it. A kernel double answers the requests of the
// assembly with it.
import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import { change, mesh } from '@purrametric/protocol/testing';
import {
  type AssemblyInterferenceView,
  type AssemblyView,
  type BomRowView,
  composeView,
  EMPTY_VIEW,
  type MateKindCode,
  type ModelView,
  type NameId,
  type OccurrenceView,
  type PoseView,
  type Request,
  type Revived,
} from '@purrametric/protocol';
import { type App, type AssemblyDocument, createApp, memoryFonts, memoryLibrary } from '@purrametric/store';

import {
  answer as partAnswer,
  EnvironmentDouble,
  interferenceRegionAnswer,
  ViewerDouble,
} from '../components/shell.fixture';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { createUiStore } from '../ui-store';

/** The definition of the root. */
export const ROOT = 0;

/** The part placed twice. */
export const BRACKET = 1;

/** The part from the library. */
export const BOLT = 2;

/** The nested assembly. */
export const SUB = 3;

/** The part inside the nested assembly. */
export const PIN = 4;

/** The mirror image of the bracket. */
export const BRACKET_IMAGE = 5;

/** The linear pattern of component 11. */
export const PATTERN = 20;

/** The mirror of component 11. */
export const MIRROR = 21;

/** The exploded view. */
export const EXPLODE = 30;

/** Its step. */
export const STEP = 31;

/** The body of the bracket. */
export const BRACKET_BODY = 6;

/** The face of the bracket the mate relates. */
export const BRACKET_FACE = 7;

/** An edge of that face. */
export const BRACKET_EDGE = 8;

/** A vertex of that face. */
export const BRACKET_VERTEX = 9;

/** A coincident mate of a face of component 11 and the same face of component 12. */
export const MATE = 40;

/** The body of the pin. */
export const PIN_BODY = 19;

/** The pose of a component moved to `origin`, not turned. */
export function at(origin: [number, number, number]): PoseView {
  return { origin, x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
}

/** An occurrence with its flags off and no look. */
function occurrence(
  path: NameId[],
  definition: number,
  origin: OccurrenceView['origin'],
  flags: Partial<Pick<OccurrenceView, 'fixed' | 'state' | 'suppressed' | 'hidden'>> = {},
): OccurrenceView {
  return {
    path,
    definition,
    pose: at([path[0] ?? 0, 0, 0]),
    origin,
    fixed: flags.fixed ?? false,
    state: flags.state ?? null,
    suppressed: flags.suppressed ?? false,
    hidden: flags.hidden ?? false,
    look: null,
    bodies: [],
  };
}

/** The view of the assembly. */
export const VIEW: AssemblyView = {
  root: ROOT,
  definitions: [
    { id: ROOT, label: 'Machine', kind: { type: 'assembly' }, source: null, failure: null },
    { id: BRACKET, label: 'Bracket', kind: { type: 'part' }, source: null, failure: null },
    { id: BOLT, label: 'Bolt', kind: { type: 'part' }, source: { library: 'Bolt', hash: 'abc' }, failure: null },
    { id: SUB, label: 'Hinge', kind: { type: 'assembly' }, source: null, failure: null },
    { id: PIN, label: 'Pin', kind: { type: 'part' }, source: null, failure: null },
    { id: BRACKET_IMAGE, label: 'Bracket', kind: { type: 'mirror', of: BRACKET }, source: null, failure: null },
  ],
  occurrences: [
    occurrence([11], BRACKET, { type: 'component', instance: 1 }, { state: { type: 'free', freedom: 3 } }),
    occurrence([12], BRACKET, { type: 'component', instance: 2 }, { fixed: true, state: { type: 'fixed' } }),
    occurrence([13], BOLT, { type: 'component', instance: 1 }, { hidden: true }),
    occurrence([14], SUB, { type: 'component', instance: 1 }),
    occurrence([14, 15], PIN, { type: 'component', instance: 1 }),
    occurrence([16], BRACKET, { type: 'patternInstance', pattern: PATTERN, seed: 11, index: { first: 2, second: 1 } }),
    occurrence([17], BRACKET_IMAGE, { type: 'mirrored', mirror: MIRROR, seed: 11 }),
  ],
  patterns: [],
  mirrors: [{ name: MIRROR, spec: { seeds: [11], plane: { type: 'base', plane: 'Right' } } }],
  mates: [
    {
      name: MATE,
      spec: {
        kind: { type: 'coincident' },
        a: { type: 'on', source: { path: [11], reference: BRACKET_FACE } },
        b: { type: 'on', source: { path: [12], reference: BRACKET_FACE } },
        alignment: 'antiAligned',
        side: null,
        limits: null,
      },
      suppressed: false,
      status: 'holds',
      error: null,
    },
  ],
  explodes: [
    {
      name: EXPLODE,
      steps: [
        {
          name: STEP,
          moved: [{ path: [11], body: null }],
          motion: { type: 'translate', direction: [0, 0, 1], distance: 20 },
        },
      ],
    },
  ],
  exploded: null,
  problems: [],
  editing: null,
  canUndo: true,
  canRedo: false,
};

/** The meshes of the bracket as the store holds them: its face 7 with the edge 8 and the vertex 9, in one body. */
function bracketMeshes(): Revived<ModelView> {
  const bodies = [{ name: BRACKET_BODY, solid: true, faces: [BRACKET_FACE] }];
  return change({ reset: true, bodies, faces: [mesh(BRACKET_FACE, BRACKET_BODY, [BRACKET_EDGE], [BRACKET_VERTEX])] });
}

/** The assembly as the store holds it: the view and the meshes of the parts and of the mirror image. */
export function assemblyDocument(view: Revived<AssemblyView> = VIEW): AssemblyDocument {
  return {
    view,
    meshes: new Map([
      [BRACKET, composeView(EMPTY_VIEW, bracketMeshes())],
      [BOLT, EMPTY_VIEW],
      [PIN, EMPTY_VIEW],
      [BRACKET_IMAGE, EMPTY_VIEW],
    ]),
    placed: null,
  };
}

/** The view with the occurrence at `path` edited in context. */
export function editedView(path: NameId[]): AssemblyView {
  return { ...VIEW, editing: { path, definition: BRACKET } };
}

/** The meshes of a definition as the kernel double sends them: no faces, which the store holds as meshes all the same. */
function noFaces(): ModelView {
  return {
    kind: 'Main',
    reset: true,
    bodies: [],
    faces: [],
    removedFaces: [],
    sketches: [],
    planes: [],
    points: [],
    curves: [],
    edgePieces: [],
    threads: [],
    looks: [],
    faceLooks: [],
    bounds: null,
  };
}

/** The meshes the kernel sends with the assembly: those of the parts and of the mirror image. */
const MESHES = [BRACKET, BOLT, PIN, BRACKET_IMAGE].map((definition) => ({ definition, view: noFaces() }));

/** The kinds of mates the kernel answers for any pair of references: those of two planar faces less the angles. */
export const MATE_KINDS = {
  kinds: ['coincident', 'parallel', 'distance', 'lock'],
  first: 'coincident',
} as const satisfies { kinds: readonly MateKindCode[]; first: MateKindCode };

/** The rows of the bill of materials the kernel sends, whatever its structure: two brackets and a bolt. */
export const BOM_ROWS: readonly BomRowView[] = [
  { level: 0, definition: BRACKET, quantity: 2, volume: 1500 },
  { level: 0, definition: BOLT, quantity: 1, volume: null },
];

/** The content of the assembly file the kernel saves. */
export const SAVED_ASSEMBLY = '{"format":"purrametric-assembly"}';

/**
 * The check of interference of the assembly: the solids of the two brackets, of the pin and of the instance of the
 * pattern; the brackets share 24 mm³.
 */
export const INTERFERENCE: AssemblyInterferenceView = {
  solids: [
    { path: [11], body: BRACKET_BODY },
    { path: [12], body: BRACKET_BODY },
    { path: [14, 15], body: PIN_BODY },
    { path: [16], body: BRACKET_BODY },
  ],
  pairs: [
    {
      a: { path: [11], body: BRACKET_BODY },
      b: { path: [12], body: BRACKET_BODY },
      meeting: { type: 'interference', volume: 24, centroid: [1, 1.5, 2], min: [0, 0, 0], max: [2, 3, 4] },
    },
  ],
};

/** The occurrences as a drag or the preview of a mate places them: component 11 moved 5 mm up, the others as placed. */
export const PLACED: readonly OccurrenceView[] = VIEW.occurrences.map((placed) =>
  placed.path[0] === 11 ? { ...placed, pose: at([11, 0, 5]) } : placed,
);

/**
 * How the kernel answers on the assembly: every request of the assembly with `VIEW` (Edit Part with the part of the
 * test part, `VIEW` around it edited at the path asked for), Save with `SAVED_ASSEMBLY`, the bill of materials with
 * `BOM_ROWS`, a drag and the preview of a mate with `PLACED`, the kinds of a pair with `MATE_KINDS`, a check of
 * interference with `INTERFERENCE` and the region of a pair as that of the test part; every other request as for the
 * test part.
 */
export function assemblyAnswer(request: Request): ScriptedAnswer {
  const { body } = request;
  if (body.type !== 'assembly') {
    return partAnswer(request);
  }
  const asked = body.request;
  if (asked.type === 'saveAssembly') {
    return { kind: 'ok', body: { type: 'assemblyFile', content: SAVED_ASSEMBLY } };
  }
  if (asked.type === 'bom') {
    return { kind: 'ok', body: { type: 'bom', rows: [...BOM_ROWS] } };
  }
  if (asked.type === 'interference') {
    return { kind: 'ok', body: { type: 'assemblyInterference', interference: INTERFERENCE } };
  }
  if (asked.type === 'interferenceRegion') {
    return interferenceRegionAnswer();
  }
  if (asked.type === 'mateKinds') {
    return { kind: 'ok', body: { type: 'mateKinds', kinds: [...MATE_KINDS.kinds], first: MATE_KINDS.first } };
  }
  if (asked.type === 'drag' || asked.type === 'previewMate') {
    return { kind: 'ok', body: { type: 'placed', occurrences: [...PLACED], mates: VIEW.mates } };
  }
  if (asked.type === 'editInContext') {
    const part = partAnswer({ ...request, body: { type: 'newPart', quality: null } });
    if (part.kind !== 'ok' || part.body.type !== 'part') {
      throw new Error('the kernel of the test part opens a part');
    }
    const around = { assembly: editedView(asked.path), meshes: MESHES };
    return { ...part, body: { ...part.body, around } };
  }
  return { kind: 'ok', body: { type: 'assembly', assembly: VIEW, meshes: MESHES, translated: null } };
}

/**
 * The application with a new assembly the kernel double answers as `VIEW`, and what the controllers of the 3D view and
 * the commands need beside it: a store of the UI, a viewer double and an environment double.
 */
export async function startedAssembly() {
  const transport = new ScriptedTransport(assemblyAnswer);
  const app = createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  await app.actions.start();
  await app.actions.newAssembly('Machine');
  if (app.store.getState().assembly === null) {
    throw new Error('the kernel double holds the assembly');
  }
  return {
    app,
    transport,
    ui: createUiStore('en'),
    viewer: new ViewerDouble(),
    environment: new EnvironmentDouble(),
  };
}

/** An application whose kernel is unreachable, holding `assembly` as if the kernel had sent it. */
export function appHolding(assembly: AssemblyDocument | null = assemblyDocument()): App {
  const app = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  app.store.setState({ assembly });
  return app;
}
