// Tests of the control points of the X-Ray in the 3D view: which one the pointer takes, what is drawn and emphasized, and
// that a press picks a point without touching the selection.
import type { Theme } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { newFreeform } from '../features/freeform';
import { changeEvaluateSettings, showXray } from '../ui-store';
import { draggedPage, pointerAt } from './dragged-page.fixture';
import { bareNetPointColor, MARK_HOVER_COLOR, NET_POINT_COLOR } from './knob';
import type { Projection } from './manipulator';
import {
  type ControlNet,
  controlPoint,
  controlPointAt,
  drawnNet,
  FINE_NET_FROM,
  NET_COLORS,
  paintControlNet,
  xrayNetController,
} from './xray-net';

/** The view from above, one pixel per millimetre. */
const TOP_VIEW: Projection = (point) => ({ x: point[0], y: -point[1] });

/** A net of `along` × `across` control points, i along x and j along y, `apart` mm apart. */
function net(along: number, across: number, apart: number): ControlNet {
  const points = Array.from({ length: along * across }, (_, n) => [
    Math.floor(n / across) * apart,
    (n % across) * apart,
    0,
  ]);
  return {
    counts: [along, across],
    periodic: [false, false],
    points: new Float64Array(points.flat()),
    weights: null,
  };
}

/** What painting `shown` strokes and fills, by colour. */
function painted(shown: ControlNet, picked: number | null, hot: number | null, theme: Theme = 'light') {
  const strokes: { readonly color: string; readonly width: number }[] = [];
  const fills: string[] = [];
  const letters: string[] = [];
  const context = {
    strokeStyle: '',
    fillStyle: '',
    lineWidth: 0,
    stroke: () => strokes.push({ color: context.strokeStyle, width: context.lineWidth }),
    fill: () => fills.push(context.fillStyle),
    fillText: (text: string) => letters.push(text),
  };
  const overlay = { context: silentContext(context), project: TOP_VIEW, pixel: 1, occluded: () => false, theme };
  paintControlNet(overlay, shown, picked, hot, 'en');
  return { strokes, fills, letters };
}

describe('controlPoint', () => {
  it('is the point of an index, and none beyond the net', () => {
    expect(controlPoint(net(3, 2, 10), 3)).toEqual([10, 10, 0]);
    expect(controlPoint(net(3, 2, 10), 6)).toBeNull();
  });
});

describe('controlPointAt', () => {
  it('takes the nearest control point within reach', () => {
    expect(controlPointAt(net(3, 2, 30), TOP_VIEW, { x: 33, y: -28 })).toBe(3);
    expect(controlPointAt(net(3, 2, 30), TOP_VIEW, { x: 15, y: -15 })).toBeNull();
  });

  it('reaches less far on a net of many points, so that the model between them can be picked', () => {
    const pointer = { x: 7, y: 0 };
    expect(controlPointAt(net(3, 2, 30), TOP_VIEW, pointer)).toBe(0);
    expect(controlPointAt(net(FINE_NET_FROM, 1, 30), TOP_VIEW, pointer)).toBeNull();
  });
});

describe('paintControlNet', () => {
  it('strokes the lines along U and along V in their colours, with a dot per control point', () => {
    const { strokes, fills, letters } = painted(net(3, 2, 100), null, null);
    const width = Math.min(...strokes.map((stroke) => stroke.width).filter((w) => w !== 1));
    const lines = strokes.filter((stroke) => stroke.width === width);
    expect(lines.filter((line) => line.color === NET_COLORS.light.u)).toHaveLength(2);
    expect(lines.filter((line) => line.color === NET_COLORS.light.v)).toHaveLength(3);
    expect(fills.filter((color) => color === NET_POINT_COLOR)).toHaveLength(6);
    expect(letters).toEqual(['U', 'V']);
  });

  it('emphasizes the lines through the picked point and the dot under the pointer', () => {
    const plain = painted(net(3, 2, 100), null, null);
    const both = painted(net(3, 2, 100), 0, 5);
    // The row and the column through each of the two points.
    expect(both.strokes.length).toBeGreaterThanOrEqual(plain.strokes.length + 4);
    expect(plain.fills).not.toContain(MARK_HOVER_COLOR);
    expect(both.fills.at(-1)).toBe(MARK_HOVER_COLOR);
  });

  it('draws in the dark theme in its colours, and points without a rim so that they read on the dark background', () => {
    const few = painted(net(3, 2, 100), null, null, 'dark');
    expect(few.strokes.map((stroke) => stroke.color)).toEqual(
      expect.arrayContaining([NET_COLORS.dark.u, NET_COLORS.dark.v]),
    );
    expect(few.fills).toContain(NET_POINT_COLOR);
    const many = painted(net(FINE_NET_FROM, 1, 100), null, null, 'dark');
    expect(many.fills).toContain(bareNetPointColor('dark'));
    expect(many.fills).not.toContain(NET_POINT_COLOR);
  });

  it('marks the start of a curve without a letter', () => {
    expect(painted(net(4, 1, 100), null, null).letters.filter((letter) => letter !== '')).toEqual([]);
  });

  it('draws the arrow of a direction past control points that fall together with the corner', () => {
    const pole = net(3, 2, 100);
    pole.points.set([0, 0, 0], 3);
    expect(painted(pole, null, null).letters).toEqual(['U']);
  });
});

/** The controller over a net of 3 × 2 points 30 mm apart, of the object 7. */
function opened() {
  const page = draggedPage(newFreeform([7]), {});
  const plane = { type: 'plane', origin: [0, 0, 0], normal: [0, 0, 1] } as const;
  showXray(page.ui, {
    object: 7,
    detail: {
      type: 'face',
      surface: plane,
      cover: null,
      alongNormal: true,
      body: 1,
      solid: true,
      loops: [],
      tolerance: 1e-6,
    },
    net: net(3, 2, 30),
    mesh: null,
    shapes: [],
  });
  return { ...page, handles: xrayNetController(page) };
}

describe('xrayNetController', () => {
  it('picks a control point by a press, lets go of it by a press elsewhere, and leaves the selection', () => {
    const { app, ui, handles } = opened();
    expect(handles.pointerDown(pointerAt(30, 30))).toBe(true);
    expect(ui.getState().pickedControlPoint).toBe(3);
    expect(handles.pointerDown(pointerAt(15, 15))).toBe(false);
    expect(ui.getState().pickedControlPoint).toBeNull();
    expect(app.store.getState().selection).toEqual([]);
    handles.dispose();
  });

  it('hovers the control point under the pointer, but keeps one the list hovers while the pointer is elsewhere', () => {
    const { ui, handles } = opened();
    expect(handles.pointerMove(pointerAt(30, 0))).toBe(true);
    expect(ui.getState().hoverControlPoint).toBe(2);
    expect(handles.pointerMove(pointerAt(45, 15))).toBe(false);
    expect(ui.getState().hoverControlPoint).toBeNull();
    ui.setState({ hoverControlPoint: 5 });
    handles.pointerMove(pointerAt(45, 15));
    expect(ui.getState().hoverControlPoint).toBe(5);
    handles.dispose();
  });

  it('takes no input and draws nothing while the net is switched off', () => {
    const { ui, handles } = opened();
    changeEvaluateSettings(ui, 'xray', { net: false });
    expect(drawnNet(ui.getState())).toBeNull();
    expect(handles.pointerDown(pointerAt(30, 30))).toBe(false);
    handles.dispose();
  });
});

describe('showXray', () => {
  it('keeps the picked point while the same net is shown again and lets go of it for another', () => {
    const { ui } = draggedPage(newFreeform([7]), {});
    const vertex = {
      type: 'vertex',
      point: [0, 0, 0],
      tolerance: { value: 1, own: false },
      edges: [],
      faces: [],
    } as const;
    const view = (object: number, along: number) => ({
      object,
      detail: vertex,
      net: net(along, 2, 10),
      mesh: null,
      shapes: [],
    });
    showXray(ui, view(7, 3));
    ui.setState({ pickedControlPoint: 5 });
    showXray(ui, view(7, 3));
    expect(ui.getState().pickedControlPoint).toBe(5);
    showXray(ui, view(7, 2));
    expect(ui.getState().pickedControlPoint).toBeNull();
    ui.setState({ pickedControlPoint: 1 });
    showXray(ui, view(8, 2));
    expect(ui.getState().pickedControlPoint).toBeNull();
  });
});
