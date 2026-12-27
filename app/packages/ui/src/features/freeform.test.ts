// Tests of the parameters of a Freeform: how a new one starts, when it is complete, its numbers, what goes with a face
// that moves or leaves, entries, strokes and the layers they become, the conditions and targets of the edges, what an
// edge misses, and which Freeform shaped a face before.
import type { Spec } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import {
  aligned,
  conditionOf,
  conditionsOf,
  type EdgeView,
  evening,
  FREEFORM_DEFAULT_DEGREE,
  FREEFORM_DEFAULT_SPANS,
  FREEFORM_MAX_SPANS,
  freeformComplete,
  freeformEdgesOf,
  freeformNumbers,
  freeformReportOf,
  type FreeformReport,
  type FreeformSpec,
  isAligned,
  isShaped,
  type Layer,
  missOf,
  newEntry,
  newFreeform,
  nextCondition,
  reportedEdge,
  settled,
  shapedBefore,
  type Stroke,
  turnedDirection,
  withComponent,
  withCondition,
  withEdge,
  withEntry,
  withFaces,
  withMoreRows,
  withoutEntry,
  withoutShaping,
  withoutTarget,
  withStroke,
} from './freeform';
import { draggedPage } from '../modes/dragged-page.fixture';
import { EDGE_CHOICES, edgeView, NET, REPORT } from './freeform.fixture';

const spec = newFreeform([7]);

/** A move of one control point of the face at `face`. */
function moveOn(face: number) {
  return newEntry(spec, face, [[1, 3]], { frame: 'surface', falloff: 1 });
}

/** A layer of the face at `face`. */
function layerOn(face: number): Layer {
  return { face, degree: [5, 5], spans: [1, 1], displacements: [[0, 0, 1]] };
}

describe('newFreeform and freeformComplete', () => {
  it('rebuilds its faces with the default degree and spans, the kernel direction and nothing moved', () => {
    expect(newFreeform([3, 4])).toEqual({
      type: 'freeform',
      faces: [3, 4],
      degree: [FREEFORM_DEFAULT_DEGREE, FREEFORM_DEFAULT_DEGREE],
      spans: [FREEFORM_DEFAULT_SPANS, FREEFORM_DEFAULT_SPANS],
      direction: null,
      edges: [],
      edits: [],
    });
  });

  it('needs a face, and all four corners once one is picked', () => {
    expect(freeformComplete(newFreeform([]))).toBe(false);
    expect(freeformComplete(newFreeform([3, 4]))).toBe(true);
    expect(freeformComplete({ ...spec, corners: [1, 2, 3] })).toBe(false);
    expect(freeformComplete({ ...spec, corners: [1, 2, 3, 4] })).toBe(true);
  });
});

describe('freeformNumbers', () => {
  it('are the softness, then those of every condition, then those of every entry', () => {
    expect(freeformNumbers(spec)).toEqual([{ type: 'softness' }]);
    const both = { ...withCondition(spec, edgeView(11, 0, 'G2'), 'G1'), edits: [moveOn(0)] };
    expect(freeformNumbers(both)).toEqual([
      { type: 'softness' },
      { type: 'tension', condition: 0 },
      { type: 'fullness', condition: 0 },
      { type: 'moveOffset', entry: 0, axis: 'x' },
      { type: 'moveOffset', entry: 0, axis: 'y' },
      { type: 'moveOffset', entry: 0, axis: 'z' },
      { type: 'moveRadius', entry: 0 },
    ]);
  });
});

describe('withFaces', () => {
  it('takes what is moved on a face to its new place and drops it with the face', () => {
    const strokes: Stroke[] = [{ type: 'move', entry: moveOn(1) }, evening(0, [[2, 2]], 'height', 0.5)];
    const shaped: FreeformSpec = {
      ...newFreeform([7, 8]),
      edits: [moveOn(0), moveOn(1)],
      layers: [layerOn(0), layerOn(1)],
      strokes,
    };
    expect(withFaces(shaped, [9, 8])).toMatchObject({
      faces: [9, 8],
      edits: [moveOn(1)],
      layers: [layerOn(1)],
      strokes: [{ type: 'move', entry: { face: 1 } }],
    });
    expect(withFaces(shaped, [8]).layers).toEqual([layerOn(0)]);
    expect(withFaces(shaped, [8, 7]).strokes).toEqual([
      { type: 'move', entry: moveOn(0) },
      evening(1, [[2, 2]], 'height', 0.5),
    ]);
  });
});

describe('entries', () => {
  it('a new one lies in the current net by no offset, and is changed and removed by its index', () => {
    const entry = moveOn(0);
    expect(entry).toEqual({
      face: 0,
      degree: spec.degree,
      spans: spec.spans,
      points: [[1, 3]],
      frame: { type: 'surface' },
      offset: [0, 0, 0],
      radius: 1,
      symmetric: null,
      enabled: true,
    });
    const lifted = withComponent(entry, 2, 1.5);
    expect(lifted.offset).toEqual([0, 0, 1.5]);
    const edited = { ...spec, edits: [entry, entry] };
    expect(withEntry(edited, 1, lifted).edits).toEqual([entry, lifted]);
    expect(withoutEntry(withEntry(edited, 1, lifted), 0).edits).toEqual([lifted]);
  });
});

describe('strokes and layers', () => {
  it('sum up into the layers the kernel reports, one per face that has one', () => {
    const stroked = withStroke(spec, { type: 'move', entry: moveOn(0) });
    const reported: FreeformReport = { faces: [{ ...NET, layer: layerOn(0) }, NET] };
    expect(isShaped(spec)).toBe(false);
    expect(isShaped(stroked)).toBe(true);
    const summed = settled(stroked, reported);
    expect(summed).toMatchObject({ layers: [layerOn(0)], strokes: [] });
    // Without a stroke there is nothing to sum up.
    expect(settled(spec, reported)).toBeNull();
    expect(isShaped(withoutShaping(stroked))).toBe(false);
  });

  it('more rows double the spans where the degree allows more than one', () => {
    expect(withMoreRows(spec)?.spans).toEqual([2, 2]);
    expect(withMoreRows({ ...spec, degree: [2, 3] })?.spans).toEqual([1, 2]);
    expect(withMoreRows({ ...spec, degree: [2, 2] })).toBeNull();
    expect(withMoreRows({ ...spec, spans: [FREEFORM_MAX_SPANS, FREEFORM_MAX_SPANS] })).toBeNull();
  });
});

describe('the conditions of the edges', () => {
  const [held, , open] = NET.edges;
  if (held === undefined || open === undefined) {
    throw new Error('the net has four edges');
  }

  it('come from the last answer of the kernel, also where it built no net, and their mismatch only from a net', () => {
    const failed = draggedPage(spec, { freeformEdges: EDGE_CHOICES }).app.store.getState();
    expect(freeformEdgesOf(failed)).toBe(EDGE_CHOICES);
    expect(freeformReportOf(failed)).toBeNull();
    expect(reportedEdge(freeformReportOf(failed), 12)).toBeNull();
    expect(freeformEdgesOf({ mode: { kind: 'model' } })).toEqual([]);
    expect(reportedEdge(REPORT, 12)).toBe(NET.edges[1]);
    expect(reportedEdge(REPORT, 99)).toBeNull();
  });

  it('shows the condition asked, else the one the kernel used, and changes it in its place', () => {
    expect([conditionOf(spec, held), conditionOf(spec, open)]).toEqual(['G2', 'free']);
    const asked = withCondition(withCondition(spec, held, 'G1'), open, 'G0');
    expect(asked.edges).toEqual([
      { edge: 11, condition: 'G1' },
      { edge: 13, condition: 'G0' },
    ]);
    // Without a word about the condition the one the kernel used is asked for.
    expect(withEdge(spec, held, { tension: 2 }).edges).toEqual([{ edge: 11, condition: 'G2', tension: 2 }]);
    expect(withEdge(asked, held, { tension: 2 }).edges[0]).toEqual({ edge: 11, condition: 'G1', tension: 2 });
  });

  it('offers free on an open edge only, and a tag steps through the conditions an edge may take', () => {
    expect(conditionsOf(held)).toEqual(['G0', 'G1', 'G2', 'G3']);
    expect(conditionsOf(open)).toEqual(['free', 'G0', 'G1', 'G2', 'G3']);
    expect([nextCondition(held, 'G3'), nextCondition(open, 'G3'), nextCondition(open, 'free')]).toEqual([
      'G0',
      'free',
      'G0',
    ]);
  });

  it('an edge to be brought to another one is tangent with a row that follows, and free once let go', () => {
    const begun = aligned(spec, 13);
    expect(begun.edges).toEqual([{ edge: 13, condition: 'G1', blend: 1 }]);
    expect(begun.edges.every(isAligned)).toBe(true);
    const letGo = withoutTarget(begun, 13);
    expect(letGo.edges).toEqual([{ edge: 13, condition: null }]);
    expect(letGo.edges.some(isAligned)).toBe(false);
  });

  it('says how far an edge misses its level, and nothing where it holds or has no number', () => {
    const joint = { gap: 1e-9, angle: 0.02, curvature: null, rate: 0.5 };
    const edge = (missed: EdgeView['missed']): EdgeView => ({ ...held, joint, missed });
    expect(missOf(edge('G1'))).toEqual(['G1', 0.02]);
    expect(missOf(edge('G2'))).toBeNull();
    expect(missOf(edge(null))).toBeNull();
    expect(missOf({ joint: null, missed: 'G1' })).toBeNull();
  });

  it('turns the net by an edge of a side beside the one it runs along', () => {
    expect(turnedDirection(NET.edges, NET.direction)).toBe(12);
    expect(turnedDirection(NET.edges, 12)).toBe(11);
    expect(turnedDirection([held], NET.direction)).toBeNull();
    // Without a direction the net runs along the side 0.
    expect(turnedDirection(NET.edges, null)).toBe(12);
  });
});

/** The features `specs` with their places as names, of which those at `suppressed` do not act. */
function featuresOf(specs: readonly Spec[], suppressed: readonly number[] = []) {
  return specs.map((one, name) => ({ name, spec: one, suppressed: suppressed.includes(name) }));
}

describe('shapedBefore', () => {
  it('is the last Freeform that names every face and acts', () => {
    const specs = [newFreeform([7, 8]), newFreeform([7]), newFreeform([9])];
    expect(shapedBefore(featuresOf(specs), [7])?.name).toBe(1);
    expect(shapedBefore(featuresOf(specs), [8, 7])?.name).toBe(0);
    expect(shapedBefore(featuresOf(specs, [1]), [7])?.name).toBe(0);
    expect(shapedBefore(featuresOf(specs), [7, 9])).toBeNull();
    expect(shapedBefore(featuresOf(specs), [])).toBeNull();
    expect(shapedBefore([], [7])).toBeNull();
  });
});
