// Tests of the Freeform page: how a new Freeform starts from the commands, when it is complete, its numbers, how
// entries are made, found, changed and removed, the conditions of the edges and the steps of their tags, and its place
// in the registry.
import {
  composeView,
  EMPTY_VIEW,
  type FeatureView,
  type FreeformCutView,
  type FreeformEdgeView,
  type Revived,
} from '@purrametric/protocol';
import { change, mesh } from '@purrametric/protocol/testing';
import { addNames, type AppState, createApp, memoryFonts, memoryLibrary, type Mode } from '@purrametric/store';
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import {
  conditionOf,
  conditionsOf,
  type EdgeChoice,
  entryOf,
  FACES,
  FREEFORM_DEFAULT_DEGREE,
  FREEFORM_DEFAULT_TOLERANCE,
  FREEFORM_FEATURE,
  freeformComplete,
  freeformNumbers,
  type FreeformReport,
  freeformEdgesOf,
  freeformReportOf,
  type FreeformSpec,
  type NetSpace,
  newEntry,
  missedNotes,
  newFreeform,
  nextCondition,
  reportedEdge,
  selectedFreeform,
  splitFaces,
  spansMethod,
  withComponent,
  withCondition,
  withEntry,
  withoutEntry,
  withSpansMethod,
} from './freeform-feature';
import { faceMenu, FEATURES, shapingFeature, SPEC_NAMES, SPEC_NUMBERS } from './registry';

/** An edge of a report with its default and the condition the kernel used. */
function edge(name: number, used: Revived<FreeformEdgeView>['used']): Revived<FreeformEdgeView> {
  return { edge: name, default: used, used, missed: [] };
}

/** The smooth cut `name` of the face `face`, from the vertex named one more. */
function cut(face: number, name: number): Revived<FreeformCutView> {
  return { face, edge: name, vertices: [name + 1], angle: null, sharp: false };
}

/** The space of a net as the kernel reports it. */
const NET: NetSpace = { degree: [5, 4], spans: [3, 1] };

/** A report of one face 7 with a net of 2 × 3 control points and the edges 11 (sharp) and 12 (open). */
const REPORT: FreeformReport = {
  cuts: [],
  faces: [
    {
      face: 7,
      direction: 11,
      degree: [1, 2],
      spans: [1, 1],
      deviation: 0.004,
      counts: [2, 3],
      nodes: [
        [0, 0, 0],
        [0, 1, 0],
        [0, 2, 0],
        [1, 0, 0],
        [1, 1, 1],
        [1, 2, 0],
      ],
      base: [
        [0, 0, 0],
        [0, 1, 0],
        [0, 2, 0],
        [1, 0, 0],
        [1, 1, 0],
        [1, 2, 0],
      ],
      bound: [true, true, true, true, false, true],
      frames: [],
      edges: [edge(11, 'G0'), edge(12, null)],
      entries: [],
    },
  ],
};

/** The edges of the face with their conditions, which the kernel gives also where it cannot build the net. */
const EDGE_CHOICES: readonly EdgeChoice[] = [
  { edge: 11, default: 'G0', used: 'G0' },
  { edge: 12, default: null, used: null },
];

/** The state of an app without a part. */
const STATE = createApp({
  transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
  storage: null,
  library: memoryLibrary(() => 0),
  fonts: memoryFonts(),
  now: () => 0,
  specNames: SPEC_NAMES,
  specNumbers: SPEC_NUMBERS,
  earlier: null,
}).store.getState();

/** The page of `spec` whose preview the kernel answered with the nets `freeform` and the edges of the face. */
function previewing(spec: FreeformSpec, freeform: FreeformReport | null): { readonly mode: Mode } {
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
        previewMode: 'full',
        reference: 'Main',
        preview: {
          status: 'shown',
          feature: null,
          parameters: [],
          connectors: null,
          instances: [],
          seedParameters: [],
          fillet: null,
          curve: null,
          freeform,
          freeformEdges: EDGE_CHOICES,
          manipulator: null,
          changedObjects: [],
        },
      },
    },
  };
}

describe('newFreeform', () => {
  it('rebuilds its faces with the default degree and tolerance, the kernel direction, default edges and no entries', () => {
    expect(newFreeform([3, 4])).toEqual({
      type: 'freeform',
      faces: [3, 4],
      degree: [FREEFORM_DEFAULT_DEGREE, FREEFORM_DEFAULT_DEGREE],
      spans: { tolerance: FREEFORM_DEFAULT_TOLERANCE },
      direction: null,
      edges: [],
      edits: [],
      split: true,
    });
  });
});

describe('the field of the faces', () => {
  const other = { kind: 'face', name: 9 } as const;
  const face = { kind: 'face', name: 7 } as const;
  const spec = newFreeform([7]);

  it('keeps the face whose net the view shows when a click lands between its control points', () => {
    expect(FACES.pick(spec, face, { ...STATE, ...previewing(spec, REPORT) })).toEqual(spec);
    // Its row on the page still takes it off, and another face joins it.
    expect(FACES.remove(spec, { kind: 'name', name: 7 }).faces).toEqual([]);
    expect(FACES.pick(spec, other, { ...STATE, ...previewing(spec, REPORT) })?.faces).toEqual([7, 9]);
  });

  it('keeps a split face, whose nets the view shows under the names of its pieces', () => {
    const pieces = [20, 21].flatMap((piece) => REPORT.faces.map((net) => Object.assign({}, net, { face: piece })));
    const split: FreeformReport = { faces: pieces, cuts: [cut(7, 30)] };
    expect(FACES.pick(spec, face, { ...STATE, ...previewing(spec, split) })).toEqual(spec);
  });

  it('takes a face off by a second click where it has no net or is not the only one', () => {
    expect(FACES.pick(spec, face, { ...STATE, ...previewing(spec, null) })?.faces).toEqual([]);
    const both = newFreeform([7, 9]);
    expect(FACES.pick(both, face, { ...STATE, ...previewing(both, REPORT) })?.faces).toEqual([9]);
  });
});

describe('splitFaces', () => {
  it('lists each split face once with its cuts', () => {
    expect(splitFaces([])).toEqual([]);
    expect(splitFaces([cut(7, 30), cut(7, 32), cut(9, 34)])).toEqual([
      { face: 7, cuts: [cut(7, 30), cut(7, 32)] },
      { face: 9, cuts: [cut(9, 34)] },
    ]);
  });
});

describe('freeformComplete', () => {
  it('needs a face, and exactly one with entries', () => {
    const spec = newFreeform([3]);
    expect(freeformComplete(newFreeform([]))).toBe(false);
    expect(freeformComplete(spec)).toBe(true);
    expect(freeformComplete(newFreeform([3, 4]))).toBe(true);
    const edited = { ...spec, edits: [newEntry(NET, [[1, 1]])] };
    expect(freeformComplete(edited)).toBe(true);
    expect(freeformComplete({ ...edited, faces: [3, 4] })).toBe(false);
  });
});

describe('entries', () => {
  const spec = newFreeform([3]);
  const entry = newEntry(NET, [
    [1, 1],
    [1, 2],
  ]);
  const edited: FreeformSpec = { ...spec, edits: [entry] };

  it('a new entry lies in the net the kernel reported, in the axes of the world, by no offset, enabled', () => {
    expect(entry).toEqual({
      degree: [5, 4],
      spans: [3, 1],
      points: [
        [1, 1],
        [1, 2],
      ],
      frame: { type: 'world' },
      offset: [0, 0, 0],
      radius: 0,
      symmetric: null,
      enabled: true,
    });
  });

  it('a drag finds the last enabled entry of the current net with the same points, in any order', () => {
    expect(
      entryOf(edited, NET, [
        [1, 2],
        [1, 1],
      ]),
    ).toBe(0);
    expect(entryOf(edited, NET, [[1, 1]])).toBeNull();
    expect(entryOf({ ...edited, edits: [{ ...entry, enabled: false }] }, NET, entry.points)).toBeNull();
    // An entry made on another net is not changed by a drag on the current one.
    expect(entryOf(edited, { ...NET, spans: [2, 1] }, entry.points)).toBeNull();
    expect(entryOf({ ...edited, edits: [entry, entry] }, NET, entry.points)).toBe(1);
  });

  it('changes, removes and offsets entries by their index', () => {
    const lifted = withComponent(entry, 2, 1.5);
    expect(lifted.offset).toEqual([0, 0, 1.5]);
    expect(withEntry(edited, 0, lifted).edits).toEqual([lifted]);
    expect(withoutEntry({ ...edited, edits: [entry, lifted] }, 0).edits).toEqual([lifted]);
  });

  it('numbers the tolerance of the nets, the offsets and the falloff of every entry', () => {
    expect(freeformNumbers(spec)).toEqual([{ type: 'tolerance' }]);
    expect(freeformNumbers({ ...spec, spans: [2, 1] })).toEqual([]);
    expect(freeformNumbers({ ...edited, edits: [entry, entry] })).toEqual([
      { type: 'tolerance' },
      { type: 'moveOffset', entry: 0, axis: 'x' },
      { type: 'moveOffset', entry: 0, axis: 'y' },
      { type: 'moveOffset', entry: 0, axis: 'z' },
      { type: 'moveRadius', entry: 0 },
      { type: 'moveOffset', entry: 1, axis: 'x' },
      { type: 'moveOffset', entry: 1, axis: 'y' },
      { type: 'moveOffset', entry: 1, axis: 'z' },
      { type: 'moveRadius', entry: 1 },
    ]);
  });
});

describe('the spans', () => {
  const spec = newFreeform([3]);

  it('are given by a tolerance or by their numbers', () => {
    expect(spansMethod(spec)).toBe('tolerance');
    expect(spansMethod({ ...spec, spans: [2, 1] })).toBe('fixed');
  });

  it('become the numbers the kernel found, so that the net stays, and one each way without a report', () => {
    expect(withSpansMethod(spec, 'fixed', NET).spans).toEqual([3, 1]);
    expect(withSpansMethod(spec, 'fixed', null).spans).toEqual([1, 1]);
  });

  it('become the default tolerance from numbers, and stay as they are where they are given so already', () => {
    const fixed: FreeformSpec = { ...spec, spans: [2, 1] };
    expect(withSpansMethod(fixed, 'tolerance', NET).spans).toEqual({ tolerance: FREEFORM_DEFAULT_TOLERANCE });
    expect(withSpansMethod(fixed, 'fixed', NET)).toBe(fixed);
    const coarse: FreeformSpec = { ...spec, spans: { tolerance: 0.5 } };
    expect(withSpansMethod(coarse, 'tolerance', NET)).toBe(coarse);
  });
});

describe('the conditions of the edges', () => {
  const spec = newFreeform([7]);
  const [sharp, open] = EDGE_CHOICES;

  it('come from the last answer of the kernel, also where it built no net, and what they miss only from a net', () => {
    const failed = previewing(spec, null);
    expect(freeformEdgesOf(failed)).toBe(EDGE_CHOICES);
    expect(reportedEdge(freeformReportOf(failed), 12)).toBeNull();
    expect(freeformEdgesOf({ mode: { kind: 'model' } })).toEqual([]);
    expect(reportedEdge(REPORT, 12)).toBe(REPORT.faces[0]?.edges[1]);
    expect(reportedEdge(REPORT, 99)).toBeNull();
  });

  it('shows the condition asked, else the one the kernel used', () => {
    if (sharp === undefined || open === undefined) {
      throw new Error('two edges');
    }
    expect(conditionOf(spec, sharp)).toBe('G0');
    expect(conditionOf(spec, open)).toBe('free');
    const asked = withCondition(spec, 11, 'G2');
    expect(asked.edges).toEqual([{ edge: 11, condition: 'G2' }]);
    expect(conditionOf(asked, sharp)).toBe('G2');
    expect(withCondition(asked, 11, 'free').edges).toEqual([{ edge: 11, condition: null }]);
  });

  it('says of an accepted edge how far it is off, the angle in degrees and the curvature in percent', () => {
    const off: Revived<FreeformEdgeView> = {
      ...edge(11, 'G2'),
      missed: [
        { level: 'G1', value: Math.PI / 18_000 },
        { level: 'G2', value: 0.004 },
      ],
    };
    const notes = missedNotes(off);
    expect(notes.map(({ text }) => text)).toEqual(['freeform.missed.G1', 'freeform.missed.G2']);
    expect(notes[0]?.value).toBeCloseTo(0.01, 12);
    expect(notes[1]?.value).toBeCloseTo(0.4, 12);
    expect(missedNotes(edge(11, 'G1'))).toEqual([]);
  });

  it('offers free on an open edge only, and a tag steps through the conditions an edge may take', () => {
    if (sharp === undefined || open === undefined) {
      throw new Error('two edges');
    }
    expect(conditionsOf(sharp)).toEqual(['G0', 'G1', 'G2', 'G3']);
    expect(conditionsOf(open)).toEqual(['free', 'G0', 'G1', 'G2', 'G3']);
    expect(nextCondition(sharp, 'G3')).toBe('G0');
    expect(nextCondition(open, 'G3')).toBe('free');
    expect(nextCondition(open, 'free')).toBe('G0');
  });
});

describe('freeformReportOf', () => {
  it('is the nets of the preview shown, none without a page or a preview', () => {
    expect(freeformReportOf(previewing(newFreeform([7]), REPORT))).toBe(REPORT);
    expect(freeformReportOf(previewing(newFreeform([7]), null))).toBeNull();
    expect(freeformReportOf({ mode: { kind: 'model' } })).toBeNull();
  });
});

/** A feature of a part as the kernel reports it, regenerated without warnings. */
const feature = (name: number, spec: Revived<FeatureView>['spec']): Revived<FeatureView> => ({
  name,
  spec,
  suppressed: false,
  hidden: false,
  consumedBy: null,
  drivers: [],
  status: { type: 'ok' },
  warnings: [],
});

describe('the way from a rebuilt face to its net', () => {
  const [LOFT, FIRST, SECOND, SPLIT] = [19, 20, 21, 22];
  const spec = newFreeform([7]);
  /** The face 7 of a loft, rebuilt twice and then split into 7 (which keeps its name) and 8, and the face 9 beside it. */
  const selecting = (selection: readonly number[], rollback = 4, suppressed = false): AppState => ({
    ...STATE,
    names: addNames(new Map(), [
      { id: 7, body: { type: 'created', creator: LOFT, role: 'Side', sources: [] } },
      {
        id: 8,
        body: {
          type: 'linked',
          base: 7,
          link: {
            kind: 'Split',
            feature: SPLIT,
            evidence: { kind: 'None', names: [], numbers: [] },
            rank: 1,
            ambiguous: false,
          },
        },
      },
    ]),
    views: {
      ...STATE.views,
      Main: composeView(
        EMPTY_VIEW,
        change({ faces: [{ ...mesh(7, 1), feature: LOFT }, { ...mesh(8, 1), feature: LOFT }, mesh(9, 1)] }),
      ),
    },
    part: {
      features: [
        feature(LOFT, { type: 'subd', faces: 'merged' }),
        feature(FIRST, spec),
        { ...feature(SECOND, newFreeform([7, 9])), suppressed },
        feature(SPLIT, { type: 'subd', faces: 'merged' }),
      ],
      rollback,
      canUndo: false,
      canRedo: false,
      variables: [],
      appearance: { part: null, features: [], faces: [] },
    },
    selection,
  });

  it('is the one feature selected if it is a Freeform, with its parameters', () => {
    expect(selectedFreeform(selecting([FIRST]))).toEqual({ name: FIRST, spec });
    for (const selection of [[LOFT], [FIRST, SECOND], [7, 9], []]) {
      expect([selection, selectedFreeform(selecting(selection))]).toEqual([selection, null]);
    }
  });

  it('leads from a face, and from a piece cut from it later, to the last Freeform in effect that rebuilt it', () => {
    expect([7, 8, 9].map((face) => selectedFreeform(selecting([face]))?.name)).toEqual([SECOND, SECOND, SECOND]);
    expect(selectedFreeform(selecting([7], 2))?.name).toBe(FIRST);
    expect(selectedFreeform(selecting([7], 4, true))?.name).toBe(FIRST);
    expect(selectedFreeform(selecting([7], 1))).toBeNull();
  });

  it('is what a double click opens, and the menu of the face offers its net before the feature that made the face', () => {
    expect(shapingFeature(selecting([]), 7)?.name).toBe(SECOND);
    expect(shapingFeature(selecting([], 1), 7)?.name).toBe(LOFT);
    expect(shapingFeature(selecting([], 1), 9)).toBeNull();
    expect(faceMenu(selecting([]), 7)).toEqual(['editNet', 'editFeature']);
    expect(faceMenu(selecting([], 1), 7)).toEqual(['editFeature']);
    expect(faceMenu(selecting([]), 9)).toEqual(['editNet']);
    expect(faceMenu(selecting([], 1), 9)).toEqual([]);
  });
});

describe('the registry', () => {
  it('registers the module with the commands Freeform, Rebuild Face and Edit Net on the Surfaces tab', () => {
    expect(FEATURES.freeform).toBe(FREEFORM_FEATURE);
    expect(FREEFORM_FEATURE.commands.map((c) => c.id)).toEqual(['freeform', 'rebuildFace', 'editNet']);
    expect(FREEFORM_FEATURE.tabs).toEqual(['surfaces']);
    expect(FREEFORM_FEATURE.defaultPreview(newFreeform([7]))).toBe('full');
  });
});
