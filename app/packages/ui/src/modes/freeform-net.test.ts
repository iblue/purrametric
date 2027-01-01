// Tests of the nets of a Freeform on the screen: how rows are counted from a side, which control points move, slide or
// stay, what a click and a box pick, and where the manipulator stands.
import { describe, expect, it } from 'vitest';

import { newFreeform } from '../features/freeform';
import {
  edgeView,
  NET,
  NET_SIDE,
  nodeAt,
  REPORT,
  ROW_AXES,
  SURFACE_AXES,
  SPLIT_REPORT,
} from '../features/freeform.fixture';
import type { HandAxes, HandCentre } from '../features/freeform-tools';
import {
  boxed,
  faceIndex,
  freeOf,
  netFrame,
  netHitAt,
  netPoint,
  nodeUnder,
  pickedAfter,
  pickedNet,
  roleOf,
  rowFrom,
  rowOf,
  sameHit,
} from './freeform-net';
import { type ManipulatorFrame, type Projection, WORLD_FRAME_AXES } from './manipulator';
import { linesOf } from './net-lines';

/** The view from above, ten pixels per millimetre: the world's x to the right, its y up the screen. */
const TOP_VIEW: Projection = (point) => ({ x: 10 * point[0], y: -10 * point[1] });

describe('the numbering of a net', () => {
  it('counts the nodes row by row and the rows inward from every side', () => {
    expect([netPoint(NET, 0), netPoint(NET, nodeAt(2, 4))]).toEqual([
      [0, 0],
      [2, 4],
    ]);
    expect([0, 1, 2, 3].map((side) => rowFrom(side, [1, 2], NET.counts))).toEqual([2, 4, 3, 1]);
    const lines = linesOf(NET.counts);
    expect(lines).toHaveLength(2 * NET_SIDE);
    expect(lines[1]?.nodes).toEqual([6, 7, 8, 9, 10, 11]);
    expect(lines[NET_SIDE + 1]?.nodes).toEqual([1, 7, 13, 19, 25, 31]);
  });

  it('finds the place of a face among those of the parameters, none for one they do not have and for a piece', () => {
    expect(faceIndex(newFreeform([7]), NET)).toBe(0);
    expect(faceIndex(newFreeform([8, 7]), NET)).toBe(1);
    expect(faceIndex(newFreeform([8]), NET)).toBeNull();
    expect(SPLIT_REPORT.faces.map((net) => faceIndex(newFreeform([7]), net))).toEqual([null, null]);
  });
});

describe('roleOf', () => {
  it('lets a free control point move, the second row of a held side set its tension and the third its fullness', () => {
    expect(roleOf(NET, nodeAt(2, 3))).toEqual({ kind: 'free' });
    expect(roleOf(NET, nodeAt(2, 0))).toEqual({ kind: 'held' });
    expect(roleOf(NET, nodeAt(2, 1))).toEqual({
      kind: 'slide',
      sets: 'tension',
      edges: [NET.edges[0]],
      arm: [nodeAt(2, 0), nodeAt(2, 1)],
    });
    expect(roleOf(NET, nodeAt(2, 2))).toMatchObject({
      kind: 'slide',
      sets: 'fullness',
      arm: [nodeAt(2, 0), nodeAt(2, 1)],
    });
  });

  it('holds every control point of a net that takes no edits but those that slide with an edge', () => {
    const [piece] = SPLIT_REPORT.faces;
    if (piece === undefined) {
      throw new Error('a split face has pieces');
    }
    expect(roleOf(piece, nodeAt(2, 3))).toEqual({ kind: 'held' });
    expect(roleOf(piece, nodeAt(2, 1))).toMatchObject({ kind: 'slide', sets: 'tension' });
    expect(freeOf(piece, [nodeAt(2, 3), nodeAt(2, 4)])).toEqual([]);
  });

  it('gives a corner of two held sides to the nearer one', () => {
    // On the side 1, which holds its first row only, although the side 0 would let it slide.
    expect(roleOf(NET, nodeAt(NET_SIDE - 1, 1))).toEqual({ kind: 'held' });
  });

  it('holds the fourth row, which a joint of the third order binds without a number of its own', () => {
    const net = { ...NET, bound: NET.bound.map(() => true), edges: [edgeView(11, 0, 'G3')] };
    expect(roleOf(net, nodeAt(2, 3))).toEqual({ kind: 'held' });
  });
});

describe('what the pointer takes', () => {
  it('takes a control point before the line it lies on, and no held one', () => {
    expect(netHitAt(TOP_VIEW, REPORT, { x: 302, y: -199 })).toMatchObject({ kind: 'node', node: nodeAt(2, 3) });
    expect(netHitAt(TOP_VIEW, REPORT, { x: 350, y: -203 })).toMatchObject({
      kind: 'line',
      line: linesOf(NET.counts)[2],
    });
    expect(netHitAt(TOP_VIEW, REPORT, { x: 350, y: -250 })).toBeNull();
    // The control point (2, 0) stays; its row has free ones, so that the line is taken there.
    expect(netHitAt(TOP_VIEW, REPORT, { x: 1, y: -200 })).toMatchObject({ kind: 'line' });
    // Nothing of the last row or of the first three columns moves.
    expect(netHitAt(TOP_VIEW, REPORT, { x: 50, y: -500 })).toBeNull();
  });

  it('tells hits apart by the net and the thing', () => {
    const [a, b] = [netHitAt(TOP_VIEW, REPORT, { x: 300, y: -200 }), netHitAt(TOP_VIEW, REPORT, { x: 350, y: -200 })];
    expect([sameHit(a, a), sameHit(a, b), sameHit(a, null), sameHit(null, null)]).toEqual([true, false, false, true]);
  });

  it('boxes the free control points of the net with the most of them', () => {
    const box = { from: { x: 250, y: -150 }, to: { x: 450, y: -250 } };
    expect(boxed(TOP_VIEW, REPORT, box)).toEqual({ face: 7, nodes: [nodeAt(2, 3), nodeAt(2, 4)] });
    expect(boxed(TOP_VIEW, REPORT, { from: { x: 5, y: -5 }, to: { x: 8, y: -8 } })).toBeNull();
  });
});

describe('what is picked', () => {
  it('is the click alone, or with the modifier added or taken away; another face begins anew', () => {
    const before = { face: 7, nodes: [9, 10] };
    expect(pickedAfter(before, 7, [15], false)).toEqual({ face: 7, nodes: [15] });
    expect(pickedAfter(before, 7, [10, 15], true)).toEqual({ face: 7, nodes: [9, 10, 15] });
    expect(pickedAfter(before, 7, [10], true)).toEqual({ face: 7, nodes: [9] });
    expect(pickedAfter(before, 7, [9, 10], true)).toBeNull();
    expect(pickedAfter(before, 8, [15], true)).toEqual({ face: 8, nodes: [15] });
  });

  it('counts only the free nodes of a line, and only on a net that still has them', () => {
    expect(freeOf(NET, linesOf(NET.counts)[2]?.nodes ?? [])).toEqual([nodeAt(2, 3), nodeAt(2, 4), nodeAt(2, 5)]);
    expect(pickedNet(REPORT, { face: 7, nodes: [35] })).toBe(NET);
    expect(pickedNet(REPORT, { face: 7, nodes: [36] })).toBeNull();
    expect(pickedNet(REPORT, { face: 8, nodes: [0] })).toBeNull();
    expect(pickedNet(REPORT, null)).toBeNull();
  });
});

/** Axes of a view that are no others'. */
const VIEW: ManipulatorFrame['axes'] = [
  [0, 1, 0],
  [0, 0, 1],
  [1, 0, 0],
];

/** Where the manipulator on the control points `picked` stands about `centre`. */
function originAt(picked: readonly number[], centre: HandCentre) {
  return netFrame(NET, picked, { frame: 'world', centre }, VIEW)?.frame.origin;
}

/** The control point whose axes the manipulator on the control points `picked` has. */
function axesNode(picked: readonly number[]) {
  return netFrame(NET, picked, { frame: 'rows', centre: 'end' }, VIEW)?.at;
}

describe('netFrame', () => {
  const nodes = [nodeAt(2, 3), nodeAt(2, 5)];
  const axesOf = (frame: HandAxes) => netFrame(NET, nodes, { frame, centre: 'middle' }, VIEW)?.frame.axes;

  it('stands at the middle of the picked control points, in the axes chosen', () => {
    const world = netFrame(NET, nodes, { frame: 'world', centre: 'middle' }, VIEW);
    expect(world).toMatchObject({ frame: { origin: [40, 20, 0], axes: WORLD_FRAME_AXES }, centre: null });
    expect([axesOf('surface'), axesOf('rows'), axesOf('view')]).toEqual([SURFACE_AXES, ROW_AXES, VIEW]);
    expect(netFrame(NET, [], { frame: 'world', centre: 'middle' }, VIEW)).toBeNull();
  });

  it('stands at the first or the last picked one in the order of the net, or at any control point', () => {
    const turned = nodes.toReversed();
    expect([originAt(turned, 'start'), originAt(turned, 'end'), originAt(turned, nodeAt(4, 1))]).toEqual([
      [30, 20, 0],
      [50, 20, 0],
      [10, 40, 0],
    ]);
    // A control point the net no longer has is none.
    expect(originAt(turned, NET.nodes.length)).toEqual([40, 20, 0]);
  });

  it('takes its axes at the picked control point nearest the middle, the first of equally near ones', () => {
    expect(axesNode([nodeAt(2, 5), nodeAt(2, 4), nodeAt(2, 3)])).toBe(nodeAt(2, 4));
    expect(axesNode([nodeAt(2, 5), nodeAt(2, 3)])).toBe(nodeAt(2, 3));
  });
});

describe('rowOf', () => {
  it('tells the row all picked control points lie in, and none for one alone or several rows', () => {
    expect(rowOf(NET, [nodeAt(1, 3), nodeAt(4, 3)])).toBe(0);
    expect(rowOf(NET, [nodeAt(2, 3), nodeAt(2, 5)])).toBe(1);
    expect([rowOf(NET, [nodeAt(2, 3)]), rowOf(NET, [nodeAt(2, 3), nodeAt(3, 4)]), rowOf(NET, [])]).toEqual([
      null,
      null,
      null,
    ]);
  });
});

describe('nodeUnder', () => {
  it('finds also a control point an edge holds, and none beside the net', () => {
    expect(nodeUnder(TOP_VIEW, NET, { x: 2, y: -199 })).toBe(nodeAt(2, 0));
    expect(nodeUnder(TOP_VIEW, NET, { x: 50, y: -250 })).toBeNull();
  });
});
