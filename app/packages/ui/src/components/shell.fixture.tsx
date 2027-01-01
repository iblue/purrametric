// Doubles for the tests of the components (used by tests only): a scripted kernel with a part of three features, a
// viewer that records what it is asked, and an environment without dialogs.
import type { EarlierFiles } from '@purrametric/kernel-client';
import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import {
  type BasePlaneView,
  type BodyInterferenceView,
  BUFFER_ALIGNMENT,
  type CombView,
  type EdgeContinuityView,
  type F32Buffer,
  type FaceMesh,
  type LaidFacesView,
  type MeasureView,
  type FeatureView,
  type FrameView,
  type InstanceMarkerView,
  type SeedParameterView,
  type LoftConnectorsView,
  type ModelView,
  type ModelViews,
  type NameId,
  type NameNode,
  type ParameterView,
  type PartView,
  PROTOCOL_VERSION,
  type Request,
  type Revived,
  type SketchView,
  type TurnView,
  type U32Buffer,
  type U8Buffer,
  type ControlPointsView,
  type DebugShape,
  type F64Buffer,
  type SplineDirection,
  type XrayDetail,
  type XrayMeshSize,
  type XraySurface,
} from '@purrametric/protocol';
import {
  type App,
  type BugReporter,
  createApp,
  type Debugger,
  memoryFonts,
  memoryLibrary,
  type PartLibrary,
  type PartTests,
} from '@purrametric/store';
import type {
  AnalysisMarks,
  CageBoxHits,
  CageChanges,
  CageData,
  CageDisplay,
  CageEmphasis,
  CageHit,
  CameraState,
  DisplayStyle,
  EmphasisSet,
  FaceAnalysis,
  Lighting,
  Look,
  Motion,
  OverlayContext,
  Rendering,
  OverlayPainter,
  FaceHit,
  PickHit,
  ScreenPoint,
  ScreenRectangle,
  Section,
  ShownAssembly,
  StandardView,
  SubdSurfaceMesh,
  Theme,
  Viewer,
  ViewSelector,
} from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { fireEvent, render } from '@testing-library/react';

import type { AppBuild } from '../build-info';
import type { OpenedFile, OpenedFont, SavedFile, UiEnvironment } from '../commands/command';
import type { ViewerFactory } from '../context';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import type { Preferences } from '../ui-store';
import { Shell } from './Shell';

/**
 * The names of the test part: Sketch 1 (10), Extrude 1 (11), a region (12), a planar face (13), a body (14), a curved
 * face (15), Plane 1 (17), the construction plane of a plane feature.
 */
export const NAMES: readonly NameNode[] = [
  { id: 10, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
  { id: 11, body: { type: 'numbered', owner: null, kind: 'Extrude', number: 1 } },
  { id: 12, body: { type: 'created', creator: 10, role: 'Region', sources: [] } },
  { id: 13, body: { type: 'created', creator: 11, role: 'End', sources: [12] } },
  { id: 14, body: { type: 'created', creator: 11, role: 'Body', sources: [] } },
  { id: 15, body: { type: 'created', creator: 11, role: 'Side', sources: [] } },
  { id: 17, body: { type: 'numbered', owner: null, kind: 'Plane', number: 1 } },
];

/** A face of a body of the test part (the body 14 if not given), without points: the components never look at them. */
function face(name: number, planar: boolean, body: NameId = 14): FaceMesh {
  const empty = { $buffer: 'f32', offset: 0, len: 0 } as const;
  return {
    face: name,
    body,
    feature: 11,
    planar,
    positions: empty,
    normals: empty,
    sideNormals: empty,
    triangles: { $buffer: 'u32', offset: 0, len: 0 },
    edges: [],
    vertices: [],
  };
}

/** The base planes the kernel reports: the Right plane, the y z plane of the world. */
const BASE_PLANES: BasePlaneView[] = [
  { plane: 'Right', frame: { origin: [0, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } },
];

/** The main view of the test part: one body of a planar and a curved face, and Plane 1 5 mm above Top. */
const MAIN_VIEW: ModelView = {
  kind: 'Main',
  reset: true,
  bodies: [{ name: 14, solid: true, faces: [13, 15] }],
  faces: [face(13, true), face(15, false)],
  removedFaces: [],
  threads: [],
  looks: [],
  faceLooks: [],
  bounds: { min: [0, 0, 0], max: [10, 20, 30] },
  sketches: [],
  planes: [{ name: 17, frame: { origin: [0, 0, 5], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } }],
  points: [],
  curves: [],
  edgePieces: [],
};

const FEATURES: readonly FeatureView[] = [
  {
    name: 10,
    spec: { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false },
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' },
    warnings: [],
  },
  {
    name: 11,
    spec: {
      type: 'extrude',
      profile: [12],
      extent: { type: 'oneSide', end: { type: 'blind', length: 5 } },
      flip: false,
      start: { type: 'sketch' },
      draft: null,
      secondDraft: null,
      direction: null,
      result: { type: 'solid', operation: { type: 'newBody' } },
    },
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: {
      type: 'failed',
      error: { code: 'Operation.Sweep.TooShort', objects: [], numbers: [0.001], position: null },
    },
    warnings: [],
  },
  {
    name: 17,
    spec: {
      type: 'plane',
      definition: { type: 'offset', base: { type: 'base', plane: 'Top' }, distance: 5, reverse: false },
      flip: false,
    },
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' },
    warnings: [],
  },
];

const PART: PartView = {
  features: [...FEATURES],
  rollback: 3,
  canUndo: true,
  canRedo: false,
  variables: [],
  appearance: { part: null, features: [], faces: [] },
};

const SKETCH: SketchView = {
  feature: 10,
  space: 'planar',
  frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
  points: [{ name: 50, position: [0, 0, 0], defined: true, derivation: null, copy: null, instance: null }],
  origin: 50,
  entities: [],
  constraints: [],
  regions: [],
  created: [],
  previewed: [],
  revision: 0,
  derivations: [],
  patterns: [],
  canUndo: false,
  canRedo: false,
  surface: null,
};

/** Where the names of objects created in the test sketch start. */
export const CREATED_NAMES = 1000;

/** The second solid of the part of three solids (see `threeSolidsAnswer`): it shares volume with the body 14. */
export const SECOND_SOLID = { feature: 30, body: 31, face: 32 } as const;

/** The third solid of the part of three solids: apart from the other two. */
export const THIRD_SOLID = { feature: 33, body: 34, face: 35 } as const;

/** The names of a further solid of the part of three solids: the body of an extrusion numbered `number`, one face. */
function solidNames(solid: typeof SECOND_SOLID | typeof THIRD_SOLID, number: number): NameNode[] {
  return [
    { id: solid.feature, body: { type: 'numbered', owner: null, kind: 'Extrude', number } },
    { id: solid.body, body: { type: 'created', creator: solid.feature, role: 'Body', sources: [] } },
    { id: solid.face, body: { type: 'created', creator: solid.feature, role: 'Side', sources: [] } },
  ];
}

/**
 * Answers as `answer`, for the test part with two further solids: the second shares volume with the body 14, the third
 * lies apart.
 */
export function threeSolidsAnswer(request: Request): ScriptedAnswer {
  const given = answer(request);
  if (request.body.type !== 'newPart' || given.kind !== 'ok' || given.body.type !== 'part') {
    return given;
  }
  const solids = [SECOND_SOLID, THIRD_SOLID];
  const main: ModelView = {
    ...MAIN_VIEW,
    bodies: [...MAIN_VIEW.bodies, ...solids.map((solid) => ({ name: solid.body, solid: true, faces: [solid.face] }))],
    faces: [...MAIN_VIEW.faces, ...solids.map((solid) => face(solid.face, true, solid.body))],
  };
  const names = [...NAMES, ...solidNames(SECOND_SOLID, 2), ...solidNames(THIRD_SOLID, 3)];
  return { ...given, names, body: { ...given.body, views: [main] } };
}

/**
 * The interference of the part of three solids: the body 14 and the second solid share a block of 2 × 3 × 4 mm and, if
 * contacts are asked for, touch in an area of 6 mm² beside it.
 */
function interferenceOf(contacts: boolean): BodyInterferenceView {
  const [a, b] = [14, SECOND_SOLID.body];
  return {
    solids: [a, b, THIRD_SOLID.body],
    pairs: [
      { a, b, meeting: { type: 'interference', volume: 24, centroid: [1, 1.5, 2], min: [0, 0, 0], max: [2, 3, 4] } },
      ...(contacts ? [{ a, b, meeting: { type: 'contact', contact: { type: 'area', area: 6 } } } as const] : []),
    ],
  };
}

/**
 * The region of a pair of solids: one triangle of what they share, and a curve where they touch; the answer for the
 * pair of the part of three solids, and of the pair of an assembly.
 */
export function interferenceRegionAnswer(): ScriptedAnswer {
  const pack = new BufferPack();
  const shared = {
    positions: pack.f32([0, 0, 0, 2, 0, 0, 0, 3, 0]),
    normals: pack.f32([0, 0, -1, 0, 0, -1, 0, 0, -1]),
    triangles: pack.u32([0, 2, 1]),
  };
  const region = { shared: [shared], areas: [], curves: [pack.f32([0, 0, 4, 2, 0, 4])], points: pack.f32([]) };
  return { kind: 'ok', body: { type: 'interferenceRegion', region }, buffers: pack.bytes() };
}

/**
 * Where the kernel says the lengths of a previewed feature lie: the one length of an extrusion along the world's x axis
 * from the origin, so that its knob is seen at the length on the screen of the viewer double.
 */
const PREVIEWED_PARAMETERS: readonly ParameterView[] = [
  {
    parameter: { type: 'extent' },
    geometry: { type: 'linear', frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] }, rate: 1 },
  },
];

/** The outline of the square [0, 100]² at the height `z`, of the lines `first` to `first + 3`, each from end to end. */
function squareOutline(first: number, z: number): LoftConnectorsView['outlines'][number] {
  const corners = [
    [0, 0],
    [100, 0],
    [100, 100],
    [0, 100],
  ] as const;
  return corners.flatMap(([x, y], i) => {
    const [nx, ny] = corners[(i + 1) % corners.length] ?? corners[0];
    return [
      { entity: first + i, at: 0, position: [x, y, z] },
      { entity: first + i, at: 1, position: [nx, ny, z] },
    ];
  });
}

/**
 * Where the kernel says the connectors of a previewed loft lie: through the squares [0, 100]² on the ground (lines 31
 * to 34) and 100 above it (lines 41 to 44), corner to corner, so that the knobs are seen at the corners on the screen of
 * the viewer double, the lower ones on top of the upper ones.
 */
export const PREVIEWED_CONNECTORS: LoftConnectorsView = (() => {
  const outlines = [squareOutline(31, 0), squareOutline(41, 100)];
  const corner = (outline: number, i: number) => {
    const point = outlines[outline]?.[2 * i];
    if (point === undefined) {
      throw new Error('a corner of the square');
    }
    return point;
  };
  return {
    outlines,
    closed: true,
    connectors: [0, 1, 2, 3].map((i) => ({
      points: [corner(0, i), corner(1, i)],
      connection: null,
      fixed: false,
      anchor: null,
    })),
  };
})();

/**
 * Where the kernel says the instances of a previewed pattern lie: the copies (2, 1) and (3, 1) at 50 and 100 along x on
 * the ground, seen there on the screen of the viewer double.
 */
export const PREVIEWED_INSTANCES: readonly InstanceMarkerView[] = [
  { index: { first: 2, second: 1 }, position: [50, 0, 0] },
  { index: { first: 3, second: 1 }, position: [100, 0, 0] },
];

/**
 * The numbers the kernel names for a pattern of features: the length of Extrude 1 (12) and the width of its sketch, the
 * dimension 41 of Sketch 1 (11).
 */
export const PREVIEWED_SEED_NUMBERS: readonly SeedParameterView[] = [
  { feature: 12, number: { type: 'parameter', parameter: { type: 'extent' } }, value: 10, kind: 'length' },
  { feature: 11, number: { type: 'dimension', dimension: 41 }, value: 20, kind: 'length' },
];

/** `count` normals of the plane y = 0 towards −y, the side the band of `surfaceSketchAnswer` faces. */
function outward(count: number): number[] {
  return Array.from({ length: count }, () => [0, -1, 0]).flat();
}

/** How long the band of the Surface Sketch of `surfaceSketchAnswer` is once around, in mm of the flat. */
export const SURFACE_AROUND = 4;

/** The height of that band, in mm. */
export const SURFACE_HEIGHT = 2;

/**
 * Answers as `answer`, but opens the sketch as a Surface Sketch on the curved face 15: a band whose main turn is the
 * rectangle from (0, 0) to (`SURFACE_AROUND`, `SURFACE_HEIGHT`) in the flat in two triangles, standing in space in the
 * plane y = 0 with x along the flat and z along its height, and the turns −1 and +1 beside it.
 */
export function surfaceSketchAnswer(request: Request): ScriptedAnswer {
  return surfaceSketchOf(request, false);
}

/** The largest relative change of a length in the flat of `strainedSurfaceSketchAnswer`. */
export const STRAINED_LENGTHS = 0.024;

/** The largest change of an angle in the flat of `strainedSurfaceSketchAnswer`, in radians. */
export const STRAINED_ANGLES = 0.0227;

/** The changes of the flat of `strainedSurfaceSketchAnswer` at the four corners of its Face: length, angle. */
export const STRAINED_CHANGES = [0, 0, 0.012, 0.01, STRAINED_LENGTHS, STRAINED_ANGLES, 0, 0] as const;

/** As `surfaceSketchAnswer`, but the flat strains the Face: the largest changes are those above, at its corners. */
export function strainedSurfaceSketchAnswer(request: Request): ScriptedAnswer {
  return surfaceSketchOf(request, true);
}

/** The answer of `surfaceSketchAnswer` for the Face unrolled, or strained by the flat as given above. */
function surfaceSketchOf(request: Request, strained: boolean): ScriptedAnswer {
  if (request.body.type === 'unwrapStage') {
    return surfaceStage(request.body.stage);
  }
  const answered = answer(request);
  if (request.body.type !== 'openSketch' || answered.kind !== 'ok' || answered.body.type !== 'sketch') {
    return answered;
  }
  const pack = new BufferPack();
  const [w, h] = [SURFACE_AROUND, SURFACE_HEIGHT];
  const laid: LaidFacesView = {
    faces: [
      {
        face: 15,
        flat: pack.f32([0, 0, w, 0, w, h, 0, h]),
        positions: pack.f32([0, 0, 0, w, 0, 0, w, 0, h, 0, 0, h]),
        normals: pack.f32(outward(4)),
        sideNormals: pack.f32(outward(6)),
        triangles: pack.u32([0, 1, 2, 0, 2, 3]),
        outline: [pack.u32([0, 1, 2, 3, 0])],
        changes: pack.f32(strained ? STRAINED_CHANGES : [0, 0, 0, 0, 0, 0, 0, 0]),
      },
    ],
    joins: [],
    ends: [pack.f32([0, 0, 0, h]), pack.f32([w, 0, w, h])],
  };
  const turn = (k: number): TurnView => ({
    turn: k,
    motion: [1, 0, k * w, 0],
    label: k === 0 ? null : [k * w + w / 2, h / 2],
    clip: null,
  });
  const surface = {
    laid,
    turns: [turn(0), turn(-1), turn(1)],
    cut: null,
    faceCount: 1,
    largestStrain: strained ? STRAINED_LENGTHS : null,
    largestAngleChange: strained ? STRAINED_ANGLES : null,
  };
  return {
    ...answered,
    body: { ...answered.body, sketch: { ...answered.body.sketch, surface: { ...surface, goesAround: true } } },
    buffers: pack.bytes(),
  };
}

/**
 * The Faces of the Surface Sketch of `surfaceSketchAnswer` at the stage `stage`: this kernel moves every corner straight
 * from its point on the Faces, in the plane y = 0 with the y of the flat along z, to its point in the plane z = 0 of the
 * sketch, on the turns −1 and 1 to its place on them there.
 */
function surfaceStage(stage: number): ScriptedAnswer {
  const pack = new BufferPack();
  const [w, h] = [SURFACE_AROUND, SURFACE_HEIGHT];
  const corners = [
    [0, 0],
    [w, 0],
    [w, h],
    [0, h],
  ] as const;
  const on = (shift: number) => pack.f32(corners.flatMap(([x, y]) => [x + stage * shift, stage * y, (1 - stage) * y]));
  const staged = { positions: on(0), normals: pack.f32(outward(4)), sideNormals: pack.f32(outward(6)) };
  const onTurns = [on(-w), on(w)];
  return {
    kind: 'ok',
    body: { type: 'unwrapStage', stage: { stage, turns: [-1, 1], faces: [{ ...staged, onTurns }] } },
    buffers: pack.bytes(),
  };
}

/** Answers the requests of the UI for the test part. */
export function answer(request: Request): ScriptedAnswer {
  const body = request.body;
  switch (body.type) {
    case 'hello':
      return { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'test', basePlanes: BASE_PLANES } };
    case 'newPart':
    case 'openPart':
      return {
        kind: 'ok',
        names: NAMES,
        body: {
          type: 'part',
          part: PART,
          views: [MAIN_VIEW],
          around: null,
          translated: null,
        },
      };
    case 'savePart':
      return { kind: 'ok', body: { type: 'partFile', content: 'saved' } };
    case 'exportStep':
      return { kind: 'ok', body: { type: 'stepFile', content: `ISO-10303-21; ${body.product}` } };
    case 'exportStl':
      // Three bytes per solid as the file, twelve triangles each, the deviation asked for or its fraction of 100 mm.
      return {
        kind: 'ok',
        body: {
          type: 'stlFile',
          content: { $buffer: 'u8', offset: 0, len: 3 * body.bodies.length },
          triangles: 12 * body.bodies.length,
          deviation:
            body.accuracy.deviation.type === 'absolute'
              ? body.accuracy.deviation.mm
              : body.accuracy.deviation.fraction * 100,
        },
        buffers: new Uint8Array(3 * body.bodies.length).fill(7),
      };
    case 'addFont':
      return { kind: 'ok', body: { type: 'fontAdded' } };
    case 'openSubd':
    case 'editSubd':
    case 'previewSubd':
    case 'endSubdPreview':
    case 'selectSubd':
    case 'subdFrame':
    case 'subdInfluence':
    case 'replaceSubdEdit':
    case 'removeSubdMatch':
    case 'undoSubd':
    case 'redoSubd':
    case 'checkSubd':
    case 'exportSubdMesh':
    case 'finishSubd':
    case 'cancelSubd':
      return { kind: 'failed', error: { type: 'unsupported', code: 'Subd' } };
    case 'resync':
      return { kind: 'ok', body: { type: 'resynced', names: body.names } };
    case 'captureBug':
      return {
        kind: 'ok',
        body: {
          type: 'bugCapture',
          part: 'saved',
          attempted: null,
          refused: null,
          names: [],
          objects: body.objects.map((id) => ({
            name: { id, text: `object ${id}` },
            fields: [{ label: 'id', value: `#${id}` }],
          })),
        },
      };
    case 'openSketch':
      return {
        kind: 'ok',
        body: {
          type: 'sketch',
          sketch: SKETCH,
          // The sketch is the first feature, but the base view shows the body, so that the sketch has a model to take
          // geometry from.
          views: [{ ...MAIN_VIEW, kind: 'Base' }],
        },
      };
    case 'editSketch': {
      // Every operation creates one object, named after the request and the operation so that names are unique.
      const created = body.ops.map((_, op) => [CREATED_NAMES * request.id + op]);
      return { kind: 'ok', body: { type: 'sketch', sketch: { ...SKETCH, created }, views: [] } };
    }
    case 'dragSketch':
    case 'dragSketchEntity':
    case 'endDrag':
    case 'finishSketch':
    case 'cancelSketch':
      return { kind: 'ok', body: { type: 'sketchClosed', part: PART, views: [], around: null } };
    case 'featureInput':
      return { kind: 'ok', body: { type: 'views', views: [{ ...MAIN_VIEW, kind: 'Base' }] } };
    case 'edit':
    case 'preview': {
      const spec = 'spec' in body.edit ? body.edit.spec : null;
      return {
        kind: 'ok',
        body: {
          type: 'previewed',
          changedObjects: [13],
          part: PART,
          views: [{ ...MAIN_VIEW, kind: 'Base' }],
          parameters: [...PREVIEWED_PARAMETERS],
          connectors: spec?.type === 'loft' ? PREVIEWED_CONNECTORS : null,
          instances: spec?.type === 'linearPattern' || spec?.type === 'circularPattern' ? [...PREVIEWED_INSTANCES] : [],
          pieces: [],
          seedParameters:
            (spec?.type === 'linearPattern' || spec?.type === 'circularPattern') && spec.seed.type === 'features'
              ? [...PREVIEWED_SEED_NUMBERS]
              : [],
          fillet: null,
          curve: null,
          freeform: null,
          freeformEdges: [],
          manipulator: null,
        },
      };
    }
    case 'endPreview':
    case 'undo':
    case 'redo':
      return { kind: 'ok', body: { type: 'part', part: PART, views: [], around: null, translated: null } };
    case 'refresh':
      return { kind: 'ok', body: { type: 'views', views: [] } };
    case 'previewSketch':
    case 'endSketchPreview':
    case 'undoSketch':
    case 'redoSketch':
      return { kind: 'ok', body: { type: 'sketch', sketch: SKETCH, views: [] } };
    case 'dimensionCandidates':
      return { kind: 'ok', body: { type: 'dimensionCandidates', candidates: [] } };
    case 'tangentChain': {
      const objects = TANGENT_CHAIN.includes(body.object) ? [...TANGENT_CHAIN] : [body.object];
      return { kind: 'ok', body: { type: 'tangentChain', objects } };
    }
    case 'snapPoints':
      return { kind: 'ok', body: { type: 'snapPoints', points: [], images: [] } };
    case 'sketchSurroundings':
      return { kind: 'ok', body: { type: 'sketchSurroundings', objects: [] } };
    case 'planeWays': {
      // One plane is what the new one is offset from; what other objects make only the kernel knows.
      const [pick, ...others] = body.picks;
      const base = pick === undefined || pick.type === 'origin' ? null : pick;
      const offset = { type: 'offset', distance: body.distance, reverse: false } as const;
      const ways = base === null || others.length > 0 ? [] : [{ ...offset, base }];
      return { kind: 'ok', body: { type: 'planeWays', ways } };
    }
    case 'smoothNeighbours':
      return { kind: 'ok', body: { type: 'smoothNeighbours', ...smoothNeighbours(body.faces) } };
    case 'sketchCopyLosses':
      // The sketches of the test part take nothing from outside: a copy keeps everything.
      return { kind: 'ok', body: { type: 'sketchCopyLosses', losses: [] } };
    case 'unwrapStage':
      return { kind: 'failed', error: { type: 'wrongState', code: 'SurfaceSketchOpen' } };
    case 'evaluate':
    case 'evaluateVariables':
      return { kind: 'failed', error: { type: 'unsupported', code: 'Evaluate' } };
    case 'assembly':
      return { kind: 'failed', error: { type: 'wrongState', code: 'AssemblyOpen' } };
    case 'massProperties':
      return {
        kind: 'ok',
        body: {
          type: 'massProperties',
          properties: { bodies: [14], density: body.density, area: 600, solids: null },
        },
      };
    case 'measure':
      return { kind: 'ok', body: { type: 'measure', measure: MEASURE } };
    case 'direction':
      return { kind: 'ok', body: { type: 'direction', direction: { direction: [0, 1, 0], origin: [0, 0, 0] } } };
    case 'continuity':
      return { kind: 'ok', body: { type: 'continuity', continuity: { edges: [...CONTINUITY_EDGES] } } };
    case 'comb':
      return combAnswer(body.objects);
    case 'optimizationMap':
    case 'optimizationGuides':
    case 'advanceOptimization':
      return { kind: 'failed', error: { type: 'unsupported', code: 'Optimization' } };
    case 'curvatureMap':
      return curvatureMapAnswer();
    case 'lightestFreeform':
      return { kind: 'ok', body: { type: 'lightestFreeform', net: null } };
    case 'normalMap':
      return normalMapAnswer();
    case 'interference':
      return { kind: 'ok', body: { type: 'interference', interference: interferenceOf(body.contacts) } };
    case 'interferenceRegion':
      return interferenceRegionAnswer();
    case 'curvatureAt':
      return {
        kind: 'ok',
        body: {
          type: 'curvatureAt',
          curvature: { point: body.point, k1: 0.1, k2: 0, d1: [1, 0, 0], d2: [0, 1, 0], gaussian: 0, mean: 0.05 },
        },
      };
    case 'xray':
      return xrayAnswer(body.object, body.mesh);
    case 'inspect':
      return {
        kind: 'ok',
        body: {
          type: 'inspection',
          inspection: {
            object: { kind: 'Face', index: 0 },
            fields: [{ label: 'surface', value: 'plane' }],
            drawing: { description: 'the tessellation of a face', shapes: [], names: [] },
          },
        },
      };
  }
}

/**
 * The measure of the test part: the planar face 13 and the curved face 15, and their pair, 4 mm apart along z.
 */
export const MEASURE: MeasureView = {
  items: [
    {
      type: 'face',
      face: 13,
      surface: 'plane',
      area: 100,
      normal: [0, 0, 1],
      radius: null,
      center: null,
      axis: null,
    },
    {
      type: 'face',
      face: 15,
      surface: 'cylinder',
      area: 314.16,
      normal: null,
      radius: 5,
      center: [0, 0, 0],
      axis: [0, 0, 1],
    },
  ],
  pair: {
    distance: 4,
    from: [1, 2, 3],
    to: [1, 2, 7],
    delta: [0, 0, 4],
    lower: 4,
    certified: true,
    angle: null,
    normalDistance: null,
    centerDistance: 2.5,
  },
};

/** The tangent chain the kernel finds of each of the edges 16, 18 and 19; any other object is a chain of its own. */
export const TANGENT_CHAIN: readonly NameId[] = [16, 18, 19];

/**
 * The faces of the test part that join along smooth edges, as the kernel double answers which faces a Surface Sketch
 * can take next: the curved face 15 and the planar face 13.
 */
export const SMOOTH_FACES: readonly NameId[] = [15, 13];

/** The faces a Surface Sketch on `faces` can take next in the test part: the other smooth faces, once it holds one. */
function smoothNeighbours(faces: readonly NameId[]): { adjacent: NameId[]; reachable: NameId[] } {
  const joined = faces.some((held) => SMOOTH_FACES.includes(held));
  const others = joined ? SMOOTH_FACES.filter((smooth) => !faces.includes(smooth)) : [];
  return { adjacent: others, reachable: others };
}

/** The continuity of the edges of the test part: edge 16 judged with a warning, a corner and an open edge. */
export const CONTINUITY_EDGES: readonly EdgeContinuityView[] = [
  {
    edge: 16,
    faces: [13, 15],
    beside: null,
    kind: 'judged',
    status: 'warn',
    length: 10,
    max: [0.001, 0.002, 0.08, null],
    worst: { t: 0.5, at: [5, 0, 0], level: 'G2', value: 0.08 },
    samples: [0, 5, 10].map((x) => ({
      t: x / 10,
      along: x,
      at: [x, 0, 0] as [number, number, number],
      normal: [0, 0, 1] as [number, number, number],
      gap: 0.001,
      angle: 0.002,
      curvatures: [0.1, 0.092] as [number, number],
      g2: 0.08,
      rates: null,
      g3: null,
      status: x === 5 ? ('warn' as const) : ('ok' as const),
    })),
  },
  {
    edge: 18,
    faces: [13, 15],
    beside: 19,
    kind: 'corner',
    status: null,
    length: 5,
    max: [null, null, null, null],
    worst: null,
    samples: [],
  },
];

/**
 * The buffers of a scripted reply: arrays of floats, of indices and of bytes packed one after the other at the alignment of an
 * envelope, each referred to by its place.
 */
class BufferPack {
  readonly #arrays: {
    readonly array: Float32Array | Float64Array | Uint32Array | Uint8Array;
    readonly offset: number;
  }[] = [];
  #length = 0;

  /** Adds an array of floats and returns the reference to it. */
  f32(values: readonly number[]): F32Buffer {
    return { $buffer: 'f32', offset: this.#add(Float32Array.from(values)), len: values.length };
  }

  /** Adds an array of doubles and returns the reference to it. */
  f64(values: readonly number[]): F64Buffer {
    return { $buffer: 'f64', offset: this.#add(Float64Array.from(values)), len: values.length };
  }

  /** Adds an array of indices and returns the reference to it. */
  u32(values: readonly number[]): U32Buffer {
    return { $buffer: 'u32', offset: this.#add(Uint32Array.from(values)), len: values.length };
  }

  /** Adds an array of bytes and returns the reference to it. */
  u8(values: readonly number[]): U8Buffer {
    return { $buffer: 'u8', offset: this.#add(Uint8Array.from(values)), len: values.length };
  }

  /** The bytes of all arrays added, in the order of the machine. */
  bytes(): Uint8Array {
    const bytes = new Uint8Array(this.#length);
    for (const { array, offset } of this.#arrays) {
      bytes.set(new Uint8Array(array.buffer), offset);
    }
    return bytes;
  }

  /** Adds an array and pads to the alignment, so that the next one starts on it; returns where it starts. */
  #add(array: Float32Array | Float64Array | Uint32Array | Uint8Array): number {
    const offset = this.#length;
    this.#arrays.push({ array, offset });
    this.#length = Math.ceil((offset + array.byteLength) / BUFFER_ALIGNMENT) * BUFFER_ALIGNMENT;
    return offset;
  }
}

/** The combs of objects: each one run of three teeth on a circle of radius 10 about the z axis, its peak in the middle. */
function combAnswer(objects: readonly number[]): ScriptedAnswer {
  const pack = new BufferPack();
  const combs: CombView[] = objects.map((object) => ({
    object,
    runs: [
      { points: pack.f32([10, 0, 0, 0, 10, 0, -10, 0, 0]), curvatures: pack.f32([-0.1, 0, 0, 0, -0.1, 0, 0.1, 0, 0]) },
    ],
    peak: { at: [0, 10, 0], curvature: 0.1 },
  }));
  return { kind: 'ok', body: { type: 'comb', combs }, buffers: pack.bytes() };
}

/** The answer to a refresh in which the curved face 15 comes in a finer mesh, of one triangle. */
export function finerFaceAnswer(): ScriptedAnswer {
  const pack = new BufferPack();
  const points = [0, 0, 0, 1, 0, 0, 0, 1, 0];
  const normals = [0, 0, 1, 0, 0, 1, 0, 0, 1];
  const mesh: FaceMesh = {
    ...face(15, false),
    positions: pack.f32(points),
    normals: pack.f32(normals),
    sideNormals: pack.f32(normals),
    triangles: pack.u32([0, 1, 2]),
  };
  const view: ModelView = { ...MAIN_VIEW, reset: false, faces: [mesh] };
  return { kind: 'ok', body: { type: 'views', views: [view] }, buffers: pack.bytes() };
}

/** The normal map of the curved face 15: one normal all over its one triangle. */
function normalMapAnswer(): ScriptedAnswer {
  const pack = new BufferPack();
  const map = { faces: [{ face: 15, levels: pack.u8([0]), values: pack.f32([1, 0, 0]) }] };
  return { kind: 'ok', body: { type: 'normalMap', map }, buffers: pack.bytes() };
}

/** The curvature map of the curved face 15: k1 = 0.1, k2 = 0 all over its one triangle, and the automatic ranges. */
function curvatureMapAnswer(): ScriptedAnswer {
  const pack = new BufferPack();
  return {
    kind: 'ok',
    body: {
      type: 'curvatureMap',
      map: {
        faces: [{ face: 15, levels: pack.u8([0]), values: pack.f32([0.1, 0]) }],
        ranges: { gaussian: [-0.01, 0.01], mean: [-0.05, 0.05], max: [-0.1, 0.1], min: [-0.1, 0.1], radius: [5, 20] },
        flat: 1e-6,
      },
    },
    buffers: pack.bytes(),
  };
}

/** The control points of the curved face 15 of the test part: 3 along U by 2 along V, 10 mm apart in the plane z = 1. */
export const XRAY_POINTS: readonly (readonly [number, number, number])[] = [
  [0, 0, 1],
  [0, 10.123456789, 1],
  [10, 0, 1],
  [10, 10, 1],
  [20, 0, 1],
  [20, 10, 1],
];

/** One direction of the patch of the face 15: a Bézier curve of `degree`. */
function bezier(degree: number): SplineDirection {
  const end = { multiplicity: degree + 1, continuity: null };
  return {
    degree,
    spans: 1,
    count: degree + 1,
    closure: 'open',
    range: [0, 1],
    knots: [
      { value: 0, ...end },
      { value: 1, ...end },
    ],
  };
}

/**
 * The X-Ray of the test part: the face 15 is a rational NURBS patch of degree 2 × 1 with its net, the edge 16 a straight
 * line, a vertex a point, every other object a planar face; its mesh is drawn only when asked for.
 */
function xrayAnswer(object: NameId, mesh: boolean): ScriptedAnswer {
  const pack = new BufferPack();
  const patch = object === 15;
  const plane: XraySurface = { type: 'plane', origin: [1, 2, 3], normal: [0, 0, 1] };
  const detail: XrayDetail =
    object === 16
      ? {
          type: 'edge',
          curve: { type: 'line', origin: [0, 0, 0], direction: [1, 0, 0] },
          range: [0, 10],
          length: 10,
          tolerance: { value: 1e-6, own: false },
          joint: 'smooth',
          faces: [13, 15],
          vertices: [],
        }
      : {
          type: 'face',
          surface: patch ? { type: 'nurbs', u: bezier(2), v: bezier(1), rational: true } : plane,
          cover: patch ? 'whole' : null,
          alongNormal: true,
          body: 14,
          solid: true,
          loops: [{ edges: [{ edge: 16, neighbour: patch ? 13 : 15, joint: 'smooth' }] }],
          tolerance: 1e-6,
        };
  const net: ControlPointsView | null = patch
    ? {
        counts: [3, 2],
        periodic: [false, false],
        points: pack.f64(XRAY_POINTS.flat()),
        weights: pack.f64([1, 1, 0.5, 0.5, 1, 1]),
      }
    : null;
  const shapes: DebugShape[] = mesh
    ? [{ object: null, geometry: { type: 'points', positions: pack.f32([0, 0, 0]) } }]
    : [];
  const size: XrayMeshSize =
    detail.type === 'edge'
      ? { type: 'edge', samples: 2 }
      : { type: 'face', points: 4, boundary: 4, triangles: 2, complete: true };
  return {
    kind: 'ok',
    body: {
      type: 'xray',
      xray: { object, detail, net, mesh: { chord: 0.01, angle: 0.2, held: true, size }, shapes },
    },
    buffers: pack.bytes(),
  };
}

/** A 2D context that accepts every drawing call and measures text by its length. */
function recordingContext(): CanvasRenderingContext2D {
  return silentContext({ measureText: (text: string) => ({ width: text.length }) });
}

/** The height above the plane z = 0 the viewer double's rays start at: above anything a test places. */
export const RAY_HEIGHT = 1000;

/** A viewer double: it records the calls, picks what the test sets, and draws its overlays on request. */
export class ViewerDouble implements Viewer {
  readonly calls: string[] = [];
  /** The model views set, in order. */
  readonly views: ModelViews[] = [];
  /** The assemblies set, in order. */
  readonly assemblies: (ShownAssembly | null)[] = [];
  hit: PickHit | null = null;
  /** The face under the pointer wherever it is, with the triangle of its mesh (see `Viewer.faceAt`). */
  face: FaceHit | null = null;
  /** Whether the model is shown, as the last call of `setModelShown` left it. */
  modelShown = true;
  /** Whether the origin is shown, as the last call of `setOriginShown` left it. */
  originShown = true;
  /** How the model is drawn, as the last call of `setDisplayStyle` left it. */
  displayStyle: DisplayStyle = 'shadedWithEdges';
  pickable: readonly string[] = [];
  readonly #painters = new Set<OverlayPainter>();
  readonly #context = recordingContext();
  /** The overlay as a painter is given it, in the theme of the view. */
  #overlay(): OverlayContext {
    return {
      context: this.#context,
      // A point above where the rays start lies behind the camera.
      project: (point) => (point[2] > RAY_HEIGHT ? null : { x: point[0], y: -point[1] }),
      pixel: 1,
      occluded: () => this.occluded(),
      theme: this.theme,
    };
  }

  setModelViews(views: ModelViews): void {
    this.views.push(views);
  }
  setAssembly(assembly: ShownAssembly | null): void {
    this.assemblies.push(assembly);
  }
  setAxisLabels(): void {
    this.calls.push('setAxisLabels');
  }
  setBasePlaneLabels(): void {
    this.calls.push('setBasePlaneLabels');
  }

  setOriginShown(shown: boolean): void {
    this.originShown = shown;
  }

  /** The places of errors marked, as the last call of `setErrorMarkers` left them. */
  errorMarkers: readonly (readonly [number, number, number])[] = [];

  setErrorMarkers(positions: readonly (readonly [number, number, number])[]): void {
    this.errorMarkers = positions;
  }

  setDisplayStyle(style: DisplayStyle): void {
    this.displayStyle = style;
  }

  setModelShown(shown: boolean): void {
    this.modelShown = shown;
  }

  activeView: Parameters<Viewer['setActiveView']>[0] = 'Main';
  pickView: Parameters<Viewer['setPickView']>[0] = null;
  setPickView(kind: Parameters<Viewer['setPickView']>[0]): void {
    this.pickView = kind;
  }
  setActiveView(kind: Parameters<Viewer['setActiveView']>[0]): void {
    this.activeView = kind;
    this.calls.push('setActiveView');
  }
  ghost: readonly number[] = [];
  reference: Parameters<Viewer['setReferenceView']>[0] = null;
  setGhost(names: readonly number[]): void {
    this.ghost = names;
  }
  setReferenceView(kind: Parameters<Viewer['setReferenceView']>[0]): void {
    this.reference = kind;
  }
  /** The analysis of the faces, as the last call of `setFaceAnalysis` left it. */
  analysis: FaceAnalysis | null = null;
  setFaceAnalysis(analysis: FaceAnalysis | null): void {
    this.analysis = analysis;
  }
  /** The cage and its display, emphasis and surface, as the last calls of `setCage` and its companions left them. */
  cage: CageData | null = null;
  cageDisplay: CageDisplay = 'both';
  cageEmphasis: CageEmphasis | null = null;
  subdSurface: readonly SubdSurfaceMesh[] | null = null;
  /** The changes `updateCage` was given, in order. */
  readonly cageChanges: CageChanges[] = [];
  /** The meshes and the ids `updateSubdSurface` was given, in order. */
  readonly surfaceChanges: { readonly changed: readonly SubdSurfaceMesh[]; readonly removed: readonly number[] }[] = [];
  /** Whether the surface is dimmed, as the last call of `setSubdSurfaceDimmed` left it. */
  surfaceDimmed = false;
  /** What `pickCage` finds wherever it is asked, and what `pickCageBox` finds. */
  cageHit: CageHit | null = null;
  cageBox: CageBoxHits = { vertices: [], edges: [], faces: [] };
  /** The rectangles `pickCageBox` was asked about, with the kinds. */
  readonly boxes: {
    readonly rectangle: ScreenRectangle;
    readonly kinds: readonly string[];
  }[] = [];
  /** Where the UI takes a press with Alt itself, as the last call of `setAltPressTaken` left it. */
  altPressTaken: ((at: ScreenPoint) => boolean) | null = null;
  setCage(cage: CageData | null): void {
    this.cage = cage;
  }
  updateCage(changes: CageChanges): void {
    this.cageChanges.push(changes);
  }
  setSubdSurface(meshes: readonly SubdSurfaceMesh[] | null): void {
    this.subdSurface = meshes;
  }
  updateSubdSurface(changed: readonly SubdSurfaceMesh[], removed: readonly number[]): void {
    this.surfaceChanges.push({ changed, removed });
  }
  setSubdSurfaceDimmed(dimmed: boolean): void {
    this.surfaceDimmed = dimmed;
  }
  setCageDisplay(display: CageDisplay): void {
    this.cageDisplay = display;
  }
  setCageEmphasis(emphasis: CageEmphasis): void {
    this.cageEmphasis = emphasis;
  }
  pickCage(): CageHit | null {
    return this.cageHit;
  }
  pickCageBox(rectangle: ScreenRectangle, kinds: readonly string[]): CageBoxHits {
    this.boxes.push({ rectangle, kinds });
    return this.cageBox;
  }
  setAltPressTaken(taken: ((at: ScreenPoint) => boolean) | null): void {
    this.altPressTaken = taken;
  }
  /** The marks of the analyses, as the last call of `setAnalysisMarks` left them. */
  marks: AnalysisMarks | null = null;
  setAnalysisMarks(marks: AnalysisMarks | null): void {
    this.marks = marks;
  }
  /** The curves of the model the view does not show, as `curveDepth` answers; the others it shows, all equally deep. */
  hiddenCurves: ReadonlySet<NameId> = new Set();
  curveDepth(name: NameId): number | null {
    return this.hiddenCurves.has(name) ? null : 0;
  }

  /** Whether points are hidden by the model, as `occluded` answers. */
  occludes = false;
  occluded(): boolean {
    return this.occludes;
  }
  /** The section, as the last call of `setSection` left it. */
  section: Section | null = null;
  setSection(section: Section | null): void {
    this.section = section;
  }
  /** Whether the faces show their looks, as the last call of `setMaterialsShown` left it. */
  materialsShown = true;
  setMaterialsShown(shown: boolean): void {
    this.materialsShown = shown;
    this.calls.push('setMaterialsShown');
  }
  /** The lighting, as the last call of `setLighting` left it; none before. */
  lighting: Lighting | null = null;
  setLighting(lighting: Lighting): void {
    this.lighting = lighting;
    this.calls.push('setLighting');
  }
  /** The rendering of the faces, as the last call of `setRendering` left it; none before. */
  rendering: Rendering | null = null;
  setRendering(rendering: Rendering): void {
    this.rendering = rendering;
  }
  /** The looks previewed, as the last call of `previewLooks` left them. */
  lookPreview: ReadonlyMap<number, Look> | null = null;
  previewLooks(looks: ReadonlyMap<number, Look> | null): void {
    this.lookPreview = looks;
  }
  /** The looks whose swatches were asked for, in order. */
  readonly swatches: Look[] = [];
  lookSwatch(look: Look): Promise<string> {
    this.swatches.push(look);
    return Promise.resolve(`swatch:${look.material}`);
  }
  /** The emphasized objects, as the last call of `setEmphasis` left them. */
  emphasis: readonly EmphasisSet[] = [];
  setEmphasis(sets: readonly EmphasisSet[]): void {
    this.calls.push('setEmphasis');
    this.emphasis = sets;
  }
  setPickable(kinds: Parameters<Viewer['setPickable']>[0]): void {
    this.pickable = kinds;
  }
  pick(): PickHit | null {
    return this.hit;
  }
  faceAt(): FaceHit | null {
    return this.face;
  }
  /** Where the ray straight down through a screen position meets the plane of `frame`, in its coordinates. */
  pointInFrame(at: ScreenPoint, { origin, x, y, z }: Revived<FrameView>): [number, number, number] | null {
    if (z[2] === 0) {
      return null;
    }
    const [dx, dy] = [at.x - origin[0], -at.y - origin[1]];
    const dz = -(dx * z[0] + dy * z[1]) / z[2];
    const along = (axis: readonly [number, number, number]) => dx * axis[0] + dy * axis[1] + dz * axis[2];
    return [along(x), along(y), 0];
  }
  /** The point of the line under a screen position, looked at from above along −z as `pointInFrame` does. */
  pointOnLine(
    at: ScreenPoint,
    origin: readonly [number, number, number],
    direction: readonly [number, number, number],
  ) {
    // The ray straight down through the point: nearest where the line's shadow in the plane is nearest the point.
    const [x, y] = [at.x - origin[0], -at.y - origin[1]];
    const across = direction[0] * direction[0] + direction[1] * direction[1];
    if (across === 0) {
      return null;
    }
    const s = (x * direction[0] + y * direction[1]) / across;
    return [origin[0] + s * direction[0], origin[1] + s * direction[1], origin[2] + s * direction[2]] as const;
  }
  /** The ray straight down through the point of the plane z = 0 under a screen position, as `pointInFrame` takes it. */
  rayAt(at: ScreenPoint) {
    return { origin: [at.x, -at.y, RAY_HEIGHT] as const, direction: this.viewDirection() };
  }
  /** Looking from above, along −z. */
  viewDirection() {
    return [0, 0, -1] as const;
  }
  /** The inverse of `pointInFrame` in the plane z = 0. */
  project(point: readonly [number, number, number]): ScreenPoint {
    return { x: point[0], y: -point[1] };
  }
  setBasePlanes(): void {
    this.calls.push('setBasePlanes');
  }
  /** Whether the construction planes are shown, as the last call of `setConstructionPlanesShown` left it. */
  constructionPlanesShown = true;
  setConstructionPlanesShown(shown: boolean): void {
    this.constructionPlanesShown = shown;
  }
  /** The debug values shown last. */
  debugValues: Parameters<Viewer['setDebug']>[0] = [];
  setDebug(values: Parameters<Viewer['setDebug']>[0]): void {
    this.debugValues = values;
  }
  addOverlay(painter: OverlayPainter): () => void {
    this.#painters.add(painter);
    return () => this.#painters.delete(painter);
  }
  /**
   * The views of the faces of the view selector under the pointer, wherever it is: of the nearest face, and of the
   * nearest that is seen from inside. None beside the faces, as the double starts.
   */
  selectorFaces: { readonly front: StandardView | null; readonly behind: StandardView | null } = {
    front: null,
    behind: null,
  };
  /** The view of the face the selector highlights: the one under the pointer when it was last told where that is. */
  selectorHighlight: StandardView | null = null;
  /** Tells the UI that the camera moved another face under the resting pointer; none while no selector is shown. */
  selectorPointed: ((view: StandardView | null) => void) | null = null;
  showViewSelector(pointed: (view: StandardView | null) => void): ViewSelector {
    this.calls.push('showViewSelector');
    this.selectorPointed = pointed;
    return {
      viewAt: (_at, behind) => (behind ? this.selectorFaces.behind : this.selectorFaces.front),
      point: (at, behind) => {
        const { front, behind: back } = this.selectorFaces;
        this.selectorHighlight = at === null ? null : behind ? back : front;
        return this.selectorHighlight;
      },
      close: () => {
        this.calls.push('closeViewSelector');
        this.selectorPointed = null;
      },
    };
  }
  showStandardView(view: string): void {
    this.calls.push(`showStandardView ${view}`);
  }
  lookAt(): void {
    this.calls.push('lookAt');
  }
  fit(): void {
    this.calls.push('fit');
  }
  /** Where the camera looks from, as set or as the double starts. */
  cameraState: CameraState = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 100 };
  camera(): CameraState {
    return this.cameraState;
  }
  /** The double moves its camera at once: it is never in a transition. */
  moving(): boolean {
    return false;
  }
  /** The double draws nothing: it never waits for a frame. */
  drawn(): boolean {
    return true;
  }
  /** How the camera moves to a new view, as the last call of `setMotion` left it. */
  motion: Motion = 'full';
  setMotion(motion: Motion): void {
    this.motion = motion;
  }
  /** The theme the view is drawn in, as the last call of `setTheme` left it. */
  theme: Theme = 'light';
  setTheme(theme: Theme): void {
    this.theme = theme;
  }
  setCamera(camera: CameraState): void {
    this.calls.push('setCamera');
    this.cameraState = camera;
  }
  turnTo(camera: CameraState): void {
    this.calls.push('turnTo');
    this.cameraState = camera;
  }
  readonly #pixelListeners = new Set<(pixel: number) => void>();
  /** The size of a pixel on the model the double tells, in mm: that of its overlay. */
  pixel = this.#overlay().pixel;
  onPixelSize(listener: (pixel: number) => void): () => void {
    this.#pixelListeners.add(listener);
    listener(this.pixel);
    return () => this.#pixelListeners.delete(listener);
  }
  /** Changes the size of a pixel on the model, as a zoom does, and tells the listeners. */
  zoomTo(pixel: number): void {
    this.pixel = pixel;
    for (const listener of this.#pixelListeners) {
      listener(pixel);
    }
  }
  enableNavigation(): void {
    this.calls.push('enableNavigation');
  }
  resize(): void {
    this.calls.push('resize');
  }
  requestPaint(): void {
    for (const painter of this.#painters) {
      painter(this.#overlay());
    }
  }
  readonly #restoredListeners = new Set<() => void>();
  onContextRestored(listener: () => void): () => void {
    this.#restoredListeners.add(listener);
    return () => this.#restoredListeners.delete(listener);
  }
  /** Gives the graphics context back, as a browser does after it took it away. */
  restoreContext(): void {
    this.#restoredListeners.forEach((listener) => listener());
  }
  dispose(): void {
    this.calls.push('dispose');
  }
}

/** An environment that confirms as told (everything by default) and records saved files and the questions asked. */
export class EnvironmentDouble implements UiEnvironment {
  readonly saved: { content: string | Uint8Array<ArrayBuffer>; fileName: string }[] = [];
  /** The pages opened, in order. */
  readonly pages: string[] = [];
  /** The questions asked, in order. */
  readonly questions: string[] = [];
  /** What the user answers to every question. */
  confirms = true;
  /** What choosing a file brings. */
  opened: OpenedFile = { kind: 'read', name: 'opened.purr', content: 'opened file' };
  /** What choosing a font brings. */
  openedFont: OpenedFont = { kind: 'read', name: 'Opened.ttf', bytes: new Uint8Array([1, 2, 3]) };
  openFont(): Promise<OpenedFont> {
    return Promise.resolve(this.openedFont);
  }
  openFile(): Promise<OpenedFile> {
    return Promise.resolve(this.opened);
  }
  /** What saving a file brings. */
  saving: SavedFile = 'saved';
  saveFile(content: string | Uint8Array<ArrayBuffer>, fileName: string): Promise<SavedFile> {
    this.saved.push({ content, fileName });
    return Promise.resolve(this.saving);
  }
  openPage(url: string): void {
    this.pages.push(url);
  }
  confirm(question: string): boolean {
    this.questions.push(question);
    return this.confirms;
  }
  /** The texts copied, in order. */
  readonly copied: string[] = [];
  copyText(text: string): Promise<boolean> {
    this.copied.push(text);
    return Promise.resolve(true);
  }
  /** The calls waiting for the next frame, in the order they were asked for. */
  #frames: ((time: number) => void)[] = [];
  /** The time of the frame drawn last, in milliseconds. */
  time = 0;
  nextFrame(callback: (time: number) => void): () => void {
    this.#frames.push(callback);
    return () => {
      this.#frames = this.#frames.filter((waiting) => waiting !== callback);
    };
  }
  /** Draws the next frame `elapsed` milliseconds after the one before: calls what waits for it. */
  frame(elapsed: number): void {
    this.time += elapsed;
    const waiting = this.#frames;
    this.#frames = [];
    for (const callback of waiting) {
      callback(this.time);
    }
  }
  /** The motion the system asks for; `setMotion` changes it as a user does. */
  #motion: Motion = 'full';
  #motionListeners = new Set<(motion: Motion) => void>();
  motion(): Motion {
    return this.#motion;
  }
  onMotionChange(listener: (motion: Motion) => void): () => void {
    this.#motionListeners.add(listener);
    return () => {
      this.#motionListeners.delete(listener);
    };
  }
  /** Changes the motion the system asks for, as a user does in the settings of the system. */
  setMotion(motion: Motion): void {
    this.#motion = motion;
    for (const listener of this.#motionListeners) {
      listener(motion);
    }
  }
  /** The theme the system asks for; `setSystemTheme` changes it as a user does. */
  #systemTheme: Theme = 'light';
  #systemThemeListeners = new Set<(theme: Theme) => void>();
  systemTheme(): Theme {
    return this.#systemTheme;
  }
  onSystemThemeChange(listener: (theme: Theme) => void): () => void {
    this.#systemThemeListeners.add(listener);
    return () => {
      this.#systemThemeListeners.delete(listener);
    };
  }
  /** Changes the theme the system asks for, as a user does in the settings of the system. */
  setSystemTheme(theme: Theme): void {
    this.#systemTheme = theme;
    for (const listener of this.#systemThemeListeners) {
      listener(theme);
    }
  }
  #pixelRatioListeners = new Set<() => void>();
  onPixelRatioChange(listener: () => void): () => void {
    this.#pixelRatioListeners.add(listener);
    return () => {
      this.#pixelRatioListeners.delete(listener);
    };
  }
  /** Moves the page to a screen with another scale. */
  changePixelRatio(): void {
    for (const listener of this.#pixelRatioListeners) {
      listener();
    }
  }
}

/** Preferences in memory, as a page keeps them across reloads. */
export class MemoryPreferences implements Preferences {
  readonly items = new Map<string, string>();
  read(key: string): string | null {
    return this.items.get(key) ?? null;
  }
  write(key: string, value: string): boolean {
    this.items.set(key, value);
    return true;
  }
}

/** The observer of sizes, which the test DOM lacks; the double never reports a change. */
class ResizeObserverDouble {
  observe(): void {}
  disconnect(): void {}
  unobserve(): void {}
}

/**
 * Renders the frame on the scripted kernel, with a viewer double, a debugger, part tests and bug reports if asked for.
 */
export function renderShell(
  options: {
    readonly viewer?: ViewerDouble | 'unavailable';
    readonly languages?: readonly string[];
    readonly debugger?: Debugger;
    /** The part tests, made for the application of the frame. */
    readonly partTests?: (app: App) => PartTests;
    /** The bug reports, made for the application of the frame. */
    readonly bugReporter?: (app: App) => BugReporter;
    /** Where the page keeps the view across a reload. */
    readonly memory?: Preferences;
    /** Where the page keeps its settings across reloads, such as the language and the recent commands of the panels. */
    readonly preferences?: Preferences;
    /** How the kernel answers; by default as for the test part (`answer`). */
    readonly answer?: (request: Request) => ScriptedAnswer;
    /** Where the parts are stored; by default an empty library in memory. */
    readonly library?: PartLibrary;
    /** The motion the user's system asks for when the frame starts; `full` by default. */
    readonly motion?: Motion;
    /** The theme the user's system asks for when the frame starts; `light` by default. */
    readonly systemTheme?: Theme;
    /** What locates the files of the earlier application; by default the page has no kernel of that application. */
    readonly earlier?: EarlierFiles;
  } = {},
) {
  // The test DOM has no ResizeObserver, although the browser's types declare it.
  if (!('ResizeObserver' in globalThis)) {
    Object.assign(globalThis, { ResizeObserver: ResizeObserverDouble });
  }
  // The test DOM does not scroll, although the browser's types declare the method.
  if (!('scrollIntoView' in Element.prototype)) {
    Object.assign(Element.prototype, { scrollIntoView: () => undefined });
  }
  // The test DOM knows no capture of the pointer, although the browser's types declare it.
  if (!('setPointerCapture' in Element.prototype)) {
    Object.assign(Element.prototype, { setPointerCapture: () => undefined });
  }
  const transport = new ScriptedTransport(options.answer ?? answer);
  let clock = 0;
  const library = options.library ?? memoryLibrary(() => 0);
  const app: App = createApp({
    transport,
    storage: null,
    library,
    fonts: memoryFonts(),
    now: () => clock++,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: options.earlier ?? null,
  });
  const environment = new EnvironmentDouble();
  environment.setMotion(options.motion ?? 'full');
  environment.setSystemTheme(options.systemTheme ?? 'light');
  const viewer = options.viewer;
  const createViewer: ViewerFactory | null = viewer === 'unavailable' ? () => null : viewer ? () => viewer : null;
  const rendered = render(
    <Shell
      app={app}
      createViewer={createViewer}
      environment={environment}
      preferences={options.preferences ?? null}
      languages={options.languages ?? ['de']}
      memory={options.memory ?? null}
      debugger={options.debugger ?? null}
      partTests={options.partTests?.(app) ?? null}
      bugReporter={options.bugReporter?.(app) ?? null}
      build={TEST_BUILD}
    />,
  );
  return { ...rendered, app, transport, environment, library };
}

/** The build of the application the frames of the tests show: a version, a commit and a time of their own. */
export const TEST_BUILD: AppBuild = {
  version: '2.0.0',
  commit: '0123456789abcdef0123456789abcdef01234567',
  modified: false,
  builtAt: 0,
};

/** Closes the menus that are open: those of the command toolbar and of the title bar. */
export function closeMenus(): void {
  for (const backdrop of document.querySelectorAll('.ctx-back')) {
    fireEvent.pointerDown(backdrop);
  }
}

/** The element of the elements that matches a selector and carries the accessible name `name` as its label, or none. */
function labelled(root: ParentNode, selector: string, name: string): HTMLElement | null {
  for (const element of root.querySelectorAll<HTMLElement>(selector)) {
    if (element.getAttribute('aria-label') === name) {
      return element;
    }
  }
  return null;
}

/**
 * The first button of the page that is labelled `name`, or none. Cheaper than asking for the accessible name of every
 * element of the page, as the page is large.
 */
export function buttonNamed(name: string): HTMLElement | null {
  return labelled(document, 'button', name);
}

/**
 * The element that runs the command named `name` in `bar`: its button if the bar shows one, else its item in the first
 * menu of the bar that holds it, which this opens (a click on the item closes the menu); none if the bar has neither.
 * Found by the label the command carries, which is cheaper than asking for an accessible name of every element of the
 * page, as the page is large.
 */
function commandIn(bar: Element, name: string): HTMLElement | null {
  const button = labelled(bar, 'button', name);
  if (button) {
    return button;
  }
  for (const opener of bar.querySelectorAll('button[aria-haspopup="menu"]')) {
    fireEvent.click(opener);
    const item = labelled(document, '[role="menuitem"]', name);
    if (item) {
      return item;
    }
    closeMenus();
  }
  return null;
}

/**
 * The element that runs the command named `name` in the command toolbar: its button if its panel promotes it, else its
 * item in the menu of its panel, which this opens (a click on the item closes the menu).
 *
 * # Preconditions
 * The command is on the tab in front, and no menu is open.
 */
export function barCommand(name: string): HTMLElement {
  const bar = document.querySelector('[role="toolbar"]');
  if (bar === null) {
    throw new Error('the command toolbar has no bar');
  }
  const found = commandIn(bar, name);
  if (found === null) {
    throw new Error(`no command ${name} in the command toolbar`);
  }
  return found;
}

/**
 * The element that runs the command named `name` in the title bar: its button, or its item in the menu of the title bar
 * that holds it, which this opens (a click on the item closes the menu).
 *
 * # Preconditions
 * No menu is open.
 */
export function titleCommand(name: string): HTMLElement {
  const bar = document.querySelector('.titlebar');
  if (bar === null) {
    throw new Error('the frame has no title bar');
  }
  const found = commandIn(bar, name);
  if (found === null) {
    throw new Error(`no command ${name} in the title bar`);
  }
  return found;
}

/** Whether the button or the menu item of a command is enabled. */
export function isEnabled(element: HTMLElement): boolean {
  return !element.hasAttribute('disabled') && element.getAttribute('aria-disabled') !== 'true';
}

/**
 * Whether the command named `name` is enabled now: its button, or its item in the menu of its panel, which is opened
 * for the look and closed again.
 *
 * # Preconditions
 * The command is on the tab in front, and no menu is open.
 */
export function commandEnabled(name: string): boolean {
  const enabled = isEnabled(barCommand(name));
  closeMenus();
  return enabled;
}
