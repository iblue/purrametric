// Tests of the Project Curve page: how a new projection starts, when it is complete, what its fields take (the curves,
// the optional plane, the Faces while not every Face), how its sense flips, what it shows of the reported curve, its
// names and its place in the registry.
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { CurvePreviewView, Revived } from '@purrametric/protocol';
import { type AppState, createApp, memoryFonts, memoryLibrary, type Mode } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { curveReportOf } from './curve-report';
import type { SelectionField, SpecOf } from './feature-module';
import {
  flippedSense,
  newProjectCurve,
  PROJECT_CURVE_FEATURE,
  projectCurveComplete,
  projectCurveNumbers,
} from './project-curve-feature';
import { HELIX_FEATURE } from './helix-feature';
import { FEATURES, SPEC_NAMES, SPEC_NUMBERS } from './registry';

type ProjectCurveSpec = SpecOf<'projectCurve'>;

const LINE = 7;
const ARC = 8;
const HELIX = 30;
const FACE = 1;
const OTHER_FACE = 2;
const PLANE = 40;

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

/** The field of the page with the id `id`, for the parameters `spec`. */
function field(spec: ProjectCurveSpec, id: string): SelectionField<'projectCurve'> {
  const found = PROJECT_CURVE_FEATURE.fields(spec).find((f) => f.id === id);
  if (found === undefined) {
    throw new Error(`the page has the field ${id}`);
  }
  return found;
}

/** A projection of the line of a sketch onto the Face `FACE`. */
const ON_FACE: ProjectCurveSpec = { ...newProjectCurve({ kind: 'sketchCurve', name: LINE }), faces: [FACE] };

/** The page of a projection whose preview the kernel answered with `curve`. */
function previewing(curve: Revived<CurvePreviewView> | null): { readonly mode: Mode } {
  return {
    mode: {
      kind: 'editFeature',
      draft: {
        target: null,
        spec: ON_FACE,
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

describe('newProjectCurve', () => {
  it('starts along the plane of its source, both ways, onto Faces still to be picked', () => {
    expect(newProjectCurve()).toEqual({
      type: 'projectCurve',
      source: [],
      along: null,
      faces: [],
      sense: 'both',
      rebuild: null,
    });
  });

  it('starts on the curve of a sketch or the construction curve it is opened on, else awaits its curves', () => {
    expect(newProjectCurve({ kind: 'sketchCurve', name: LINE }).source).toEqual([LINE]);
    expect(newProjectCurve({ kind: 'curve', name: HELIX }).source).toEqual([HELIX]);
    expect(newProjectCurve({ kind: 'face', name: FACE }).source).toEqual([]);
    expect(newProjectCurve({ kind: 'origin' }).source).toEqual([]);
  });
});

describe('projectCurveComplete', () => {
  it('needs a curve, and every Face or at least one chosen', () => {
    expect(projectCurveComplete(newProjectCurve())).toBe(false);
    expect(projectCurveComplete(newProjectCurve({ kind: 'sketchCurve', name: LINE }))).toBe(false);
    expect(projectCurveComplete(ON_FACE)).toBe(true);
    expect(projectCurveComplete({ ...ON_FACE, faces: null })).toBe(true);
    expect(projectCurveComplete({ ...ON_FACE, source: [] })).toBe(false);
  });
});

describe('the fields', () => {
  it('are the curves and the plane, and the Faces while not every Face is taken', () => {
    expect(PROJECT_CURVE_FEATURE.fields(ON_FACE).map((f) => f.id)).toEqual(['source', 'along', 'faces']);
    expect(PROJECT_CURVE_FEATURE.fields({ ...ON_FACE, faces: null }).map((f) => f.id)).toEqual(['source', 'along']);
  });

  it('take curves of sketches and construction curves, which a pick toggles', () => {
    const source = field(ON_FACE, 'source');
    expect(source.kinds).toEqual(['sketchCurve', 'curve']);
    const two = source.pick(ON_FACE, { kind: 'curve', name: HELIX }, STATE);
    expect(two?.source).toEqual([LINE, HELIX]);
    expect(two === null ? null : source.pick(two, { kind: 'sketchCurve', name: LINE }, STATE)?.source).toEqual([HELIX]);
    expect(source.pick(ON_FACE, { kind: 'face', name: FACE }, STATE)).toBeNull();
  });

  it('take an optional plane, which a pick replaces or clears and a removal clears', () => {
    const along = field(ON_FACE, 'along');
    expect(along.kinds).toEqual(['basePlane', 'face', 'plane']);
    expect(along.items(ON_FACE)).toEqual([]);
    const top = along.pick(ON_FACE, { kind: 'basePlane', plane: 'Top' }, STATE);
    expect(top?.along).toEqual({ type: 'base', plane: 'Top' });
    expect(top === null ? [] : along.items(top)).toEqual([{ kind: 'basePlane', plane: 'Top' }]);
    const plane = top === null ? null : along.pick(top, { kind: 'plane', name: PLANE }, STATE);
    expect(plane?.along).toEqual({ type: 'on', reference: PLANE });
    expect(plane === null ? null : along.pick(plane, { kind: 'plane', name: PLANE }, STATE)?.along).toBeNull();
    expect(plane === null ? null : along.remove(plane, { kind: 'name', name: PLANE }).along).toBeNull();
    expect(plane === null ? null : along.renamed(plane, (name) => name + 100).along).toEqual({
      type: 'on',
      reference: PLANE + 100,
    });
    expect(along.pick(ON_FACE, { kind: 'sketchCurve', name: ARC }, STATE)).toBeNull();
  });

  it('take Faces, which a pick toggles', () => {
    const faces = field(ON_FACE, 'faces');
    expect(faces.kinds).toEqual(['face']);
    expect(faces.pick(ON_FACE, { kind: 'face', name: OTHER_FACE }, STATE)?.faces).toEqual([FACE, OTHER_FACE]);
    expect(faces.pick(ON_FACE, { kind: 'face', name: FACE }, STATE)?.faces).toEqual([]);
  });

  it('hold the names of the curves, the plane and the Faces', () => {
    const spec: ProjectCurveSpec = { ...ON_FACE, along: { type: 'on', reference: PLANE } };
    expect(SPEC_NAMES.names(spec)).toEqual([LINE, PLANE, FACE]);
    expect(SPEC_NAMES.names({ ...spec, faces: null })).toEqual([LINE, PLANE]);
  });
});

describe('flippedSense', () => {
  it('turns along the normal into against it and back, and leaves both ways', () => {
    expect(flippedSense({ ...ON_FACE, sense: 'along' }).sense).toBe('against');
    expect(flippedSense({ ...ON_FACE, sense: 'against' }).sense).toBe('along');
    expect(flippedSense(ON_FACE)).toBe(ON_FACE);
  });
});

describe('curveReportOf', () => {
  it('is what the kernel reported of the previewed curve, none without one or a page', () => {
    const report = { pieces: 2, corners: 1, length: 12.5, closed: false, direction: null, fit: null, edit: null };
    expect(curveReportOf(previewing(report))).toEqual(report);
    expect(curveReportOf(previewing(null))).toBeNull();
    expect(curveReportOf(STATE)).toBeNull();
  });
});

describe('projectCurveNumbers', () => {
  it('are the degree and the tolerance of the rebuild, none for an exact curve', () => {
    expect(projectCurveNumbers(ON_FACE)).toEqual([]);
    expect(projectCurveNumbers({ ...ON_FACE, rebuild: { degree: 3, tolerance: 0.001 } })).toEqual([
      { type: 'degree' },
      { type: 'tolerance' },
    ]);
    expect(PROJECT_CURVE_FEATURE.numbers({ ...ON_FACE, rebuild: { degree: 3, tolerance: 0.001 } })).toHaveLength(2);
  });
});

describe('the registry', () => {
  it('holds the projection with its command, and the commands that hide and show every curve in its menu', () => {
    expect(FEATURES.projectCurve).toBe(PROJECT_CURVE_FEATURE);
    expect(PROJECT_CURVE_FEATURE.commands.map((command) => command.id)).toEqual(['projectCurve']);
    // Hiding and showing are the commands of every curve feature, which the helix holds.
    expect(PROJECT_CURVE_FEATURE.treeMenu).toEqual(HELIX_FEATURE.treeMenu);
  });
});
