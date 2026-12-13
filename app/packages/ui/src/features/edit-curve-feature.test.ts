// Tests of the Edit Curve page: how a new Edit Curve starts, when it is complete, what its fields take (the curves, the
// reference point of every move, the plane of the flattening), its numbers, how the rebuild switches its method, how
// moves are made, changed, removed and updated to the control points they act on, and its place in the registry.
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { CurvePreviewView, EditCurveView, Revived } from '@purrametric/protocol';
import { type AppState, createApp, memoryFonts, memoryLibrary, type Mode } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import {
  DEFAULT_CONTROL_POINTS,
  DEFAULT_REBUILD_DEGREE,
  DEFAULT_REBUILD_TOLERANCE,
  EDIT_CURVE_FEATURE,
  editCurveComplete,
  editCurveNumbers,
  editReportOf,
  matchedByPlace,
  moveToFieldId,
  movesUpdated,
  newEditCurve,
  newMove,
  newMoveOf,
  withComponent,
  withMethod,
  withMove,
  withoutMove,
} from './edit-curve-feature';
import type { SelectionField, SpecOf } from './feature-module';
import { HELIX_FEATURE } from './helix-feature';
import { CURVE_KINDS } from './hiding';
import { FEATURES, SPEC_NAMES, SPEC_NUMBERS } from './registry';

type EditCurveSpec = SpecOf<'editCurve'>;

const EDGE = 4;
const LINE = 7;
const HELIX = 30;
const VERTEX = 12;
const POINT = 41;
const PLANE = 40;
const FACE = 1;

const STATE: AppState = createApp({
  transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
  storage: null,
  library: memoryLibrary(() => 0),
  fonts: memoryFonts(),
  now: () => 0,
  specNames: SPEC_NAMES,
  specNumbers: SPEC_NUMBERS,
  earlier: null,
}).store.getState();

/** An Edit Curve of the edge `EDGE` with two moves, the second weighted and placed at the point `POINT`. */
const EDITED: EditCurveSpec = {
  ...newEditCurve({ kind: 'edge', name: EDGE }),
  moves: [newMove(1, 6, 0.2), { ...newMove(3, 6, 0.6), to: POINT, weight: 2 }],
};

/**
 * The report of an Edit Curve of six control points at the shares 0, 0.2, …, 1 whose first move acts on the point 1
 * by its index and whose second, made on four points, the kernel matched to the point 4 by its share.
 */
const REPORT: Revived<EditCurveView> = {
  degree: 5,
  base: [0, 1, 2, 3, 4, 5].map((x) => [x, 0, 0] as const),
  points: [0, 1, 2, 3, 4, 5].map((x) => [x, x === 1 ? 1 : 0, 0] as const),
  weights: [1, 1, 1, 1, 1, 1],
  shares: [0, 0.2, 0.4, 0.6, 0.8, 1],
  frames: [0, 1, 2, 3, 4, 5].map(
    () =>
      [
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ] as const,
  ),
  moves: [
    { point: 1, byPlace: false },
    { point: 4, byPlace: true },
  ],
  corners: [],
  baseDeviation: 0.01,
  editedDeviation: 1,
  deviations: [],
  reached: true,
};

/** The field of the page with the id `id`, for the parameters `spec`. */
function field(spec: EditCurveSpec, id: string): SelectionField<'editCurve'> {
  const found = EDIT_CURVE_FEATURE.fields(spec).find((f) => f.id === id);
  if (found === undefined) {
    throw new Error(`the page has the field ${id}`);
  }
  return found;
}

/** The page of `spec` whose preview the kernel answered with the curve report `curve`. */
function previewing(spec: EditCurveSpec, curve: Revived<CurvePreviewView> | null): { readonly mode: Mode } {
  return {
    mode: {
      kind: 'editFeature',
      draft: {
        target: null,
        spec,
        expressions: [],
        awaiting: [],
        previewable: true,
        accepted: null,
        previewMode: 'ghost',
        reference: 'Main',
        preview: {
          status: 'shown',
          feature: null,
          parameters: [],
          connectors: null,
          instances: [],
          seedParameters: [],
          fillet: null,
          curve,
          freeform: null,
          manipulator: null,
          changedObjects: [],
        },
      },
    },
  };
}

describe('newEditCurve', () => {
  it('rebuilds with the default degree and one span, holding its ends, without moves or flattening', () => {
    expect(newEditCurve()).toEqual({
      type: 'editCurve',
      inputs: [],
      rebuild: {
        degree: DEFAULT_REBUILD_DEGREE,
        method: { type: 'count', count: DEFAULT_CONTROL_POINTS },
        holdEnds: true,
        holdTangents: false,
        keepCorners: false,
      },
      moves: [],
      flattenOnto: null,
    });
    expect(DEFAULT_CONTROL_POINTS).toBe(DEFAULT_REBUILD_DEGREE + 1);
  });

  it('starts on the edge, the curve of a sketch or the construction curve it is opened on, else awaits its curves', () => {
    expect(newEditCurve({ kind: 'edge', name: EDGE }).inputs).toEqual([EDGE]);
    expect(newEditCurve({ kind: 'sketchCurve', name: LINE }).inputs).toEqual([LINE]);
    expect(newEditCurve({ kind: 'curve', name: HELIX }).inputs).toEqual([HELIX]);
    expect(newEditCurve({ kind: 'face', name: FACE }).inputs).toEqual([]);
    expect(newEditCurve({ kind: 'origin' }).inputs).toEqual([]);
  });
});

describe('editCurveComplete', () => {
  it('needs a curve', () => {
    expect(editCurveComplete(newEditCurve())).toBe(false);
    expect(editCurveComplete(EDITED)).toBe(true);
  });
});

describe('the fields', () => {
  it('are the curves, the reference point of every move and the plane of the flattening', () => {
    expect(EDIT_CURVE_FEATURE.fields(newEditCurve()).map((f) => f.id)).toEqual(['inputs', 'flatten']);
    expect(EDIT_CURVE_FEATURE.fields(EDITED).map((f) => f.id)).toEqual([
      'inputs',
      moveToFieldId(0),
      moveToFieldId(1),
      'flatten',
    ]);
  });

  it('take edges, curves of sketches and construction curves, which a pick toggles', () => {
    const inputs = field(EDITED, 'inputs');
    expect(inputs.kinds).toEqual(['edge', 'sketchCurve', 'curve']);
    expect(inputs.pick(EDITED, { kind: 'curve', name: HELIX }, STATE)?.inputs).toEqual([EDGE, HELIX]);
    expect(inputs.pick(EDITED, { kind: 'edge', name: EDGE }, STATE)?.inputs).toEqual([]);
    expect(inputs.pick(EDITED, { kind: 'face', name: FACE }, STATE)).toBeNull();
  });

  it('take a reference point per move, which a pick replaces and a removal clears', () => {
    const to = field(EDITED, moveToFieldId(0));
    expect(to.kinds).toEqual(['vertex', 'sketchPoint', 'point', 'curvePoint']);
    const placed = to.pick(EDITED, { kind: 'vertex', name: VERTEX }, STATE);
    expect(placed?.moves.map((m) => m.to)).toEqual([VERTEX, POINT]);
    const cleared = field(EDITED, moveToFieldId(1)).remove(EDITED, { kind: 'name', name: POINT });
    expect(cleared.moves.map((m) => m.to)).toEqual([null, null]);
  });

  it('take the plane of the flattening: a base plane, a planar face or a construction plane', () => {
    const flatten = field(EDITED, 'flatten');
    expect(flatten.kinds).toEqual(['basePlane', 'face', 'plane']);
    expect(flatten.pick(EDITED, { kind: 'plane', name: PLANE }, STATE)?.flattenOnto).toEqual({
      type: 'on',
      reference: PLANE,
    });
  });

  it('hold the names of the curves, of the reference points and of the plane', () => {
    const spec: EditCurveSpec = { ...EDITED, flattenOnto: { type: 'on', reference: PLANE } };
    expect(SPEC_NAMES.names(spec)).toEqual([EDGE, POINT, PLANE]);
    const renamed = SPEC_NAMES.renamed(spec, (name) => name + 100);
    expect(renamed.type === 'editCurve' ? renamed.moves.map((m) => m.to) : null).toEqual([null, POINT + 100]);
  });
});

/** The numbers of the offset of move `entry`. */
function offsets(entry: number) {
  return (['x', 'y', 'z'] as const).map((axis) => ({ type: 'moveOffset', entry, axis }));
}

describe('editCurveNumbers', () => {
  it('are the degree, the count or the tolerance, the offsets of every move and the weights set', () => {
    expect(editCurveNumbers(EDITED)).toEqual([
      { type: 'degree' },
      { type: 'controlPoints' },
      ...offsets(0),
      ...offsets(1),
      { type: 'moveWeight', entry: 1 },
    ]);
    const withinTolerance = { ...EDITED, rebuild: withMethod(EDITED.rebuild, 'tolerance', null), moves: [] };
    expect(editCurveNumbers(withinTolerance)).toEqual([{ type: 'degree' }, { type: 'tolerance' }]);
    expect(SPEC_NUMBERS(EDITED)).toEqual(editCurveNumbers(EDITED));
  });
});

describe('withMethod', () => {
  it('switches to the default tolerance, and back to the count the kernel found, else one span', () => {
    const { rebuild } = EDITED;
    const within = withMethod(rebuild, 'tolerance', 9);
    expect(within.method).toEqual({ type: 'tolerance', tolerance: DEFAULT_REBUILD_TOLERANCE });
    expect(withMethod(within, 'count', 9).method).toEqual({ type: 'count', count: 9 });
    expect(withMethod(within, 'count', null).method).toEqual({ type: 'count', count: rebuild.degree + 1 });
  });

  it('keeps the rebuild as it is for the method it has', () => {
    expect(withMethod(EDITED.rebuild, 'count', 9)).toBe(EDITED.rebuild);
  });
});

describe('the moves', () => {
  it('start in the frame of the world, by no offset, unweighted and active', () => {
    expect(newMove(2, 6, 0.4)).toEqual({
      index: 2,
      of: 6,
      share: 0.4,
      frame: 'World',
      offset: [0, 0, 0],
      to: null,
      weight: null,
      active: true,
    });
    expect(newMoveOf(REPORT, 2)).toEqual(newMove(2, 6, 0.4));
  });

  it('are replaced, changed by a component and removed, the later ones moving up', () => {
    const first = EDITED.moves[0];
    const second = EDITED.moves[1];
    if (first === undefined || second === undefined) {
      throw new Error('two moves');
    }
    expect(withComponent(first, 2, 1.5).offset).toEqual([0, 0, 1.5]);
    expect(withMove(EDITED, 0, withComponent(first, 0, 3)).moves.map((m) => m.offset)).toEqual([
      [3, 0, 0],
      [0, 0, 0],
    ]);
    expect(withoutMove(EDITED, 0).moves).toEqual([second]);
  });

  it('are updated to the control points they act on, with the count and the shares the kernel reports', () => {
    expect(matchedByPlace(REPORT)).toBe(true);
    expect(matchedByPlace({ ...REPORT, moves: [{ point: 1, byPlace: false }] })).toBe(false);
    const updated = movesUpdated(EDITED, REPORT);
    expect(updated.moves.map((m) => [m.index, m.of, m.share])).toEqual([
      [1, 6, 0.2],
      [4, 6, 0.8],
    ]);
    // What the user set stays.
    expect(updated.moves[1]?.to).toBe(POINT);
    expect(updated.moves[1]?.weight).toBe(2);
    // A move the report does not place stays as it is.
    expect(movesUpdated(EDITED, { ...REPORT, moves: [] })).toEqual(EDITED);
  });
});

describe('editReportOf', () => {
  it('is what the kernel reported of the control points with the preview, none without', () => {
    const curve = { pieces: 1, corners: 0, length: 5, closed: false, direction: null, fit: null, edit: REPORT };
    expect(editReportOf(previewing(EDITED, curve))).toBe(REPORT);
    expect(editReportOf(previewing(EDITED, { ...curve, edit: null }))).toBeNull();
    expect(editReportOf(previewing(EDITED, null))).toBeNull();
    expect(editReportOf(STATE)).toBeNull();
  });
});

describe('the registry', () => {
  it('holds the Edit Curve with its command, and the commands that hide and show every curve in its menu', () => {
    expect(FEATURES.editCurve).toBe(EDIT_CURVE_FEATURE);
    expect(EDIT_CURVE_FEATURE.commands.map((command) => command.id)).toEqual(['editCurve']);
    expect(EDIT_CURVE_FEATURE.treeMenu).toEqual(HELIX_FEATURE.treeMenu);
    expect(CURVE_KINDS).toContain('editCurve');
  });
});
