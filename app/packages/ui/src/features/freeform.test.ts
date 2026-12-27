// Tests of the parameters of a Freeform: how a new one starts, when it is complete, how its spans are given, its numbers,
// what goes with a face that moves or leaves, entries, strokes and the layers they become, the conditions and targets of
// the edges, and what an edge misses.
import { describe, expect, it } from 'vitest';

import {
  aligned,
  conditionOf,
  conditionsOf,
  type EdgeView,
  evening,
  type FaceNet,
  FREEFORM_DEFAULT_DEGREE,
  FREEFORM_DEFAULT_TOLERANCE,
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
  newTransform,
  nextCondition,
  reportedEdge,
  settled,
  spansMethod,
  splitFaces,
  type Stroke,
  turnedDirection,
  withComponent,
  withCondition,
  withEdge,
  withEntry,
  withFaces,
  withMoreRows,
  withSpansMethod,
  withoutEntry,
  withoutShaping,
  withoutTarget,
  withStroke,
} from './freeform';
import { draggedPage } from '../modes/dragged-page.fixture';
import { cutView, EDGE_CHOICES, edgeView, NET, REPORT } from './freeform.fixture';

const spec = newFreeform([7]);

/** A move of one control point of the face at `face`. */
function moveOn(face: number) {
  return newEntry(NET, face, [[1, 3]], { frame: { type: 'surface' }, falloff: 1 });
}

/** A layer of the face at `face`. */
function layerOn(face: number): Layer {
  return { face, degree: [5, 5], spans: [1, 1], displacements: [[0, 0, 1]] };
}

describe('newFreeform and freeformComplete', () => {
  it('rebuilds its faces with the default degree and tolerance, the kernel direction and nothing moved', () => {
    expect(newFreeform([3, 4])).toEqual({
      type: 'freeform',
      faces: [3, 4],
      degree: [FREEFORM_DEFAULT_DEGREE, FREEFORM_DEFAULT_DEGREE],
      spans: { tolerance: FREEFORM_DEFAULT_TOLERANCE },
      direction: null,
      edges: [],
      edits: [],
      split: false,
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
  it('are the tolerance where there is one, the softness, those of every condition, then those of every entry', () => {
    expect(freeformNumbers(spec)).toEqual([{ type: 'tolerance' }, { type: 'softness' }]);
    expect(freeformNumbers({ ...spec, spans: [2, 1] })).toEqual([{ type: 'softness' }]);
    const both = { ...withCondition(spec, edgeView(11, 0, 'G2'), 'G1'), edits: [moveOn(0)] };
    expect(freeformNumbers(both)).toEqual([
      { type: 'tolerance' },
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

describe('the spans', () => {
  const wide: FaceNet = { ...NET, spans: [3, 1] };

  it('are given by a tolerance or by their numbers', () => {
    expect(spansMethod(spec)).toBe('tolerance');
    expect(spansMethod({ ...spec, spans: [2, 1] })).toBe('fixed');
  });

  it('become the numbers the kernel found, the most of several nets, and one each way without a report', () => {
    expect(withSpansMethod(spec, 'fixed', [wide]).spans).toEqual([3, 1]);
    expect(withSpansMethod(spec, 'fixed', [wide, { ...NET, spans: [1, 2] }]).spans).toEqual([3, 2]);
    expect(withSpansMethod(spec, 'fixed', []).spans).toEqual([1, 1]);
  });

  it('become the default tolerance from numbers, and stay as they are where they are given so already', () => {
    const fixed: FreeformSpec = { ...spec, spans: [2, 1] };
    expect(withSpansMethod(fixed, 'tolerance', [wide]).spans).toEqual({ tolerance: FREEFORM_DEFAULT_TOLERANCE });
    expect(withSpansMethod(fixed, 'fixed', [wide])).toBe(fixed);
    const coarse: FreeformSpec = { ...spec, spans: { tolerance: 0.5 } };
    expect(withSpansMethod(coarse, 'tolerance', [wide])).toBe(coarse);
  });
});

describe('withFaces', () => {
  it('takes what is moved on a face to its new place and drops it with the face', () => {
    const strokes: Stroke[] = [{ type: 'move', entry: moveOn(1) }, evening(NET, 0, [[2, 2]], 'height', 0.5)];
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
      evening(NET, 1, [[2, 2]], 'height', 0.5),
    ]);
  });
});

describe('entries', () => {
  it('a new one lies in the net the kernel reported by no offset, and is changed and removed by its index', () => {
    const entry = moveOn(0);
    expect(entry).toEqual({
      face: 0,
      degree: NET.degree,
      spans: NET.spans,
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

describe('a turn or a scaling', () => {
  const axes = { frame: { type: 'rows' }, falloff: 2, at: [1, 3], centre: [0, 0] } as const;
  const turned = newTransform(NET, 1, [[1, 3]], axes, { type: 'turn', axis: 'z', angle: 0.5 });

  it('names the net it was made on, its control points, the axes and the centre', () => {
    expect(turned).toEqual({
      type: 'transform',
      face: 1,
      degree: NET.degree,
      spans: NET.spans,
      points: [[1, 3]],
      frame: { type: 'rows' },
      at: [1, 3],
      centre: [0, 0],
      radius: 2,
      motion: { type: 'turn', axis: 'z', angle: 0.5 },
    });
  });

  it('goes with its face to its new place, and leaves with it', () => {
    const shaped = withStroke(newFreeform([7, 8]), turned);
    expect(withFaces(shaped, [8]).strokes).toEqual([{ ...turned, face: 0 }]);
    expect(withFaces(shaped, [7]).strokes).toEqual([]);
  });
});

describe('splitFaces', () => {
  it('lists each split face once with its cuts', () => {
    expect(splitFaces([])).toEqual([]);
    expect(splitFaces([cutView(7, 30), cutView(7, 32), cutView(9, 34)])).toEqual([
      { face: 7, cuts: [cutView(7, 30), cutView(7, 32)] },
      { face: 9, cuts: [cutView(9, 34)] },
    ]);
  });
});

describe('strokes and layers', () => {
  it('sum up into the layers the kernel reports, one per face that has one', () => {
    const stroked = withStroke(spec, { type: 'move', entry: moveOn(0) });
    const reported: FreeformReport = { ...REPORT, faces: [{ ...NET, layer: layerOn(0) }, NET] };
    expect(isShaped(spec)).toBe(false);
    expect(isShaped(stroked)).toBe(true);
    const summed = settled(stroked, reported);
    expect(summed).toMatchObject({ layers: [layerOn(0)], strokes: [] });
    // Without a stroke there is nothing to sum up.
    expect(settled(spec, reported)).toBeNull();
    expect(isShaped(withoutShaping(stroked))).toBe(false);
  });

  it('more rows double the spans where the degree allows more than one', () => {
    const fixed: FreeformSpec = { ...spec, spans: [1, 1] };
    expect(withMoreRows(fixed, [NET])?.spans).toEqual([2, 2]);
    expect(withMoreRows({ ...fixed, degree: [2, 3] }, [NET])?.spans).toEqual([1, 2]);
    expect(withMoreRows({ ...fixed, degree: [2, 2] }, [NET])).toBeNull();
    expect(withMoreRows({ ...fixed, spans: [FREEFORM_MAX_SPANS, FREEFORM_MAX_SPANS] }, [NET])).toBeNull();
    // Within a tolerance the nets the kernel found are doubled, along each direction the finest of them.
    const found: readonly FaceNet[] = [
      { ...NET, spans: [3, 1] },
      { ...NET, spans: [1, 2] },
    ];
    expect(withMoreRows(spec, found)?.spans).toEqual([6, 4]);
    expect(withMoreRows(spec, [])).toBeNull();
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

  it('says how far an edge misses the lowest level it does, and nothing where it holds', () => {
    const missed: EdgeView['missed'] = [
      { level: 'G1', value: 0.02 },
      { level: 'G2', value: 0.5 },
    ];
    expect(missOf({ missed })).toEqual({ level: 'G1', value: 0.02 });
    expect(missOf(held)).toBeNull();
  });

  it('turns the net by an edge of a side beside the one it runs along', () => {
    expect(turnedDirection(NET.edges, NET.direction)).toBe(12);
    expect(turnedDirection(NET.edges, 12)).toBe(11);
    expect(turnedDirection([held], NET.direction)).toBeNull();
    // Without a direction the net runs along the side 0.
    expect(turnedDirection(NET.edges, null)).toBe(12);
  });
});
