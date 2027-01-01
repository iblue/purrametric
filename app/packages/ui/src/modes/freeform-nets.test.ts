// Tests of the handles of a Freeform: what a press picks, the stroke a drag of a control point or of the manipulator
// makes, the tension and the fullness a slide sets, the box, what happens to a stroke once the kernel answered or could
// not build it, the value that can be typed, and what is let go when.
import type { ErrorView, FeatureView, Revived } from '@purrametric/protocol';
import type { ScreenPoint, Vec3 } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import {
  evening,
  type FreeformReport,
  type FreeformSpec,
  newEntry,
  newFreeform,
  type NetPoint,
  withStroke,
} from '../features/freeform';
import { edgeView, NET, nodeAt, REPORT } from '../features/freeform.fixture';
import type { HandAxes, HandCentre } from '../features/freeform-tools';
import { draggedPage, pointerAt } from './dragged-page.fixture';
import { netFrame } from './freeform-net';
import { freeformNetsController } from './freeform-nets';
import { LOOK_BACK_KEY } from './look-back';
import { type Handle, handleAt, offeredHandles, sameHandle, type ShownHandle, viewAxes } from './manipulator';

/** The feature of the page as the kernel reports it, for the errors it fails with. */
const FEATURE: Omit<Revived<FeatureView>, 'status'> = {
  name: 1,
  spec: newFreeform([7]),
  suppressed: false,
  hidden: false,
  consumedBy: null,
  drivers: [],
  warnings: [],
};

/** The control point (i, j) as the pointer sees it from above. */
function over(i: number, j: number) {
  return pointerAt(10 * j, 10 * i);
}

/** The page of the face 7 with the nets `report`, seen from above, its drags in the axes of the world. */
function open(report: FreeformReport = REPORT, spec: FreeformSpec = newFreeform([7])) {
  const page = draggedPage(spec, { freeform: report });
  page.ui.setState({ freeform: { ...page.ui.getState().freeform, frame: 'world' } });
  const handles = freeformNetsController(page);
  const now = (): FreeformSpec => {
    const shown = page.shown();
    if (shown.type !== 'freeform') {
      throw new Error('the page of a Freeform is open');
    }
    return shown;
  };
  /** Drags from one place to others. */
  const drag = (from: ReturnType<typeof pointerAt>, ...to: readonly ReturnType<typeof pointerAt>[]) => {
    handles.pointerDown(from);
    to.forEach((at) => handles.pointerMove(at));
    handles.pointerUp();
  };
  /** Lets the kernel answer the preview: with `answer`, or with the error it failed with. */
  const answer = async (answered: FreeformReport | Revived<ErrorView>) => {
    const { mode } = page.app.store.getState();
    if (mode.kind !== 'editFeature') {
      throw new Error('the page is open');
    }
    const failed = 'code' in answered;
    const feature = failed ? { ...FEATURE, status: { type: 'failed' as const, error: answered } } : null;
    page.app.store.setState({
      mode: {
        ...mode,
        draft: {
          ...mode.draft,
          preview: {
            status: 'shown',
            feature,
            parameters: [],
            connectors: null,
            instances: [],
            seedParameters: [],
            fillet: null,
            curve: null,
            freeform: failed ? null : answered,
            manipulator: null,
            changedObjects: [],
          },
        },
      },
    });
    await Promise.resolve();
  };
  const picked = () => page.ui.getState().freeform.picked?.nodes ?? [];
  return { ...page, handles, now, drag, answer, picked };
}

/** The places a handle can be grabbed at: its box or tip, and the points of its path. */
function placesOf(shown: ShownHandle | undefined): readonly ScreenPoint[] {
  return shown === undefined ? [] : [...(shown.at === null ? [] : [shown.at]), ...shown.path];
}

/** The free control points of the row 2, along V. */
const ROW = [
  [2, 3],
  [2, 4],
  [2, 5],
] as const;

/** The move by `offset` of the control points `points` in the axes of the world. */
function moveBy(offset: readonly [number, number, number], points: readonly (readonly [number, number])[]) {
  const entry = newEntry(NET, 0, points, { frame: { type: 'world' }, falloff: 0 });
  return { type: 'move', entry: { ...entry, offset } };
}

describe('picking', () => {
  it('a press on a control point picks it, and the modifier adds and takes away', () => {
    const page = open();
    page.drag(over(2, 3));
    expect(page.picked()).toEqual([nodeAt(2, 3)]);
    page.drag({ ...over(3, 4), toggle: true });
    expect(page.picked()).toEqual([nodeAt(2, 3), nodeAt(3, 4)]);
    page.drag({ ...over(2, 3), toggle: true });
    expect(page.picked()).toEqual([nodeAt(3, 4)]);
    expect(page.now().strokes ?? []).toEqual([]);
    page.handles.dispose();
  });

  it('a press on a line of the net picks the free control points on it', () => {
    // Ten times as wide, so that there is a line between the control points on the screen.
    const nodes = NET.nodes.map(([x, y, z]) => [10 * x, 10 * y, z] as const);
    const page = open({ ...REPORT, faces: [{ ...NET, nodes }] });
    page.drag(pointerAt(350, 200));
    expect(page.picked()).toEqual([nodeAt(2, 3), nodeAt(2, 4), nodeAt(2, 5)]);
    page.handles.dispose();
  });

  it('a box from beside the net picks the free control points in it, and a click there lets them go', () => {
    const page = open();
    page.drag(pointerAt(65, 5), pointerAt(26, 25));
    expect(page.picked()).toEqual([nodeAt(1, 3), nodeAt(1, 4), nodeAt(1, 5), nodeAt(2, 3), nodeAt(2, 4), nodeAt(2, 5)]);
    page.drag(pointerAt(65, 5), pointerAt(66, 5));
    expect(page.picked()).toEqual([]);
    page.handles.dispose();
  });

  it('Escape lets the pick go first, and is left to the page without one', () => {
    const page = open();
    page.drag(over(2, 3));
    const escape = { key: 'Escape' } as Parameters<NonNullable<typeof page.handles.keyDown>>[0];
    expect(page.handles.keyDown?.(escape)).toBe(true);
    expect(page.picked()).toEqual([]);
    expect(page.handles.keyDown?.(escape)).toBe(false);
    page.handles.dispose();
  });

  it('shows the faces before while the key that looks back is held, and the preview again after', () => {
    const page = open();
    const compared = () => {
      const { mode } = page.app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.compared === true;
    };
    const held = { key: LOOK_BACK_KEY };
    expect(page.handles.keyDown?.(held)).toBe(true);
    expect(compared()).toBe(true);
    page.handles.keyUp?.({ key: 'Escape' });
    expect(compared()).toBe(true);
    page.handles.keyUp?.(held);
    expect(compared()).toBe(false);
    page.handles.dispose();
  });

  it('leaves a press on an object an active field takes to the page, and takes none while the net is hidden', () => {
    const page = open();
    page.viewer.hit = { kind: 'edge', name: 99, point: [65, 5, 0] };
    expect(page.handles.pointerDown(pointerAt(65, 5))).toBe(false);
    page.viewer.hit = null;
    page.ui.setState({ freeform: { ...page.ui.getState().freeform, net: false } });
    expect(page.handles.pointerDown(over(2, 3))).toBe(false);
    page.handles.dispose();
  });
});

describe('a drag of a control point', () => {
  it('is one stroke by the whole way, and none while it stands where it began', async () => {
    const page = open();
    page.drag(over(2, 3), pointerAt(35, 20), pointerAt(40, 35));
    expect(page.now().strokes).toEqual([moveBy([10, 15, 0], [[2, 3]])]);
    // Back where it began it changes nothing.
    const still = open();
    still.drag(over(2, 3), pointerAt(35, 20), over(2, 3));
    expect(still.now().strokes ?? []).toEqual([]);
    page.handles.dispose();
    still.handles.dispose();
  });

  it('becomes the layer the kernel reports, as one step of the page', async () => {
    const page = open();
    const layer = { face: 0, degree: [5, 5], spans: [1, 1], displacements: [[0, 0, 1]] } as const;
    page.drag(over(2, 3), pointerAt(40, 20));
    await page.answer({ ...REPORT, faces: [{ ...NET, layer }] });
    expect(page.now()).toMatchObject({ layers: [layer], strokes: [] });
    page.app.actions.undoDraft();
    expect(page.now()).toEqual(newFreeform([7]));
    page.handles.dispose();
  });

  it('is taken back with the reason where the kernel cannot build the net, and what was before stays', async () => {
    const page = open();
    page.drag(over(2, 3), pointerAt(40, 20));
    const error = { code: 'Operation.Freeform.LayerFolds', objects: [7], numbers: [], position: null };
    await page.answer(error);
    expect(page.now()).toEqual(newFreeform([7]));
    const told = page.app.store.getState().notices.map(({ message }) => message);
    expect(told).toContainEqual({ kind: 'moveTakenBack', error });
    page.handles.dispose();
  });

  it('can be typed again as one step in place of the drag', () => {
    const page = open();
    // The arrow along x, beside the control point.
    page.drag(over(2, 3));
    page.drag(pointerAt(30 + 50, 20), pointerAt(30 + 57, 20));
    const value = page.ui.getState().handleValue;
    expect(value).toMatchObject({ unit: 'length', value: 7 });
    value?.apply?.(4.25);
    expect(page.now().strokes).toEqual([moveBy([4.25, 0, 0], [[2, 3]])]);
    page.app.actions.undoDraft();
    expect(page.now()).toEqual(newFreeform([7]));
    page.handles.dispose();
  });
});

/** The pointer with the left button at a place of the screen. */
function input(screen: ScreenPoint) {
  return { ...pointerAt(0, 0), screen };
}

/** The page with `points` picked, their handles in the axes `frame` about `centre`, and where each is grabbed. */
function withPicked(points: readonly NetPoint[], frame: HandAxes, centre: HandCentre, falloff: number) {
  const page = open();
  points.forEach(([i, j], k) => page.drag({ ...over(i, j), toggle: k > 0 }));
  page.ui.setState({ freeform: { ...page.ui.getState().freeform, frame, centre, falloff } });
  const tools = page.ui.getState().freeform;
  const project = (point: Vec3) => page.viewer.project(point);
  const stood = netFrame(NET, tools.picked?.nodes ?? [], tools, viewAxes(page.viewer.camera().orientation));
  if (stood === null) {
    throw new Error('the row is picked');
  }
  const shown = offeredHandles(project, stood.frame, 1, true);
  const middle = project(stood.frame.origin);
  /** Where a handle is grabbed: a place on it where no other one is nearer. */
  const grabOf = (wanted: Handle) => {
    const own = shown.find(({ handle }) => sameHandle(handle, wanted));
    const at = placesOf(own).find((point) => sameHandle(handleAt(shown, point), wanted));
    if (at === undefined) {
      throw new Error('the handle is shown');
    }
    return at;
  };
  return { page, middle, grabOf };
}

/** The page with the row picked (see `withPicked`). */
function withRow(frame: HandAxes = 'world', centre: HandCentre = 'middle') {
  return withPicked(ROW, frame, centre, 0);
}

/** The transform of the row the strokes hold, by its motion, with the centre `centre`. */
const transform = (motion: object, more: object = {}) => ({
  type: 'transform',
  face: 0,
  points: ROW,
  frame: { type: 'world' },
  at: [2, 4],
  centre: null,
  radius: 0,
  motion,
  ...more,
});

describe('a drag of a handle on a picked row', () => {
  it('scales along one axis by the box at its end, and flattens where the box comes to the centre', () => {
    const { page, middle, grabOf } = withRow();
    const grab = grabOf({ kind: 'scale', axis: 0 });
    const half = { x: middle.x + (grab.x - middle.x) / 2, y: grab.y };
    page.drag(input(grab), input(half));
    expect(page.now().strokes).toMatchObject([transform({ type: 'scale', axis: 'x', factor: 0.5 })]);
    page.app.actions.undoDraft();
    expect(page.now()).toEqual(newFreeform([7]));
    page.handles.dispose();
    const flat = withRow();
    flat.page.drag(input(grab), input({ x: middle.x - 30, y: grab.y }));
    expect(flat.page.now().strokes).toMatchObject([transform({ type: 'scale', axis: 'x', factor: 0 })]);
    flat.page.handles.dispose();
  });

  it('scales as a whole by the box beside the centre, about the point chosen', () => {
    const { page, middle, grabOf } = withRow('world', 'end');
    const grab = grabOf({ kind: 'scaleAll' });
    const twice = { x: middle.x + 2 * (grab.x - middle.x), y: middle.y + 2 * (grab.y - middle.y) };
    page.drag(input(grab), input(twice));
    expect(page.now().strokes).toMatchObject([transform({ type: 'scale', axis: null, factor: 2 }, { centre: [2, 5] })]);
    page.handles.dispose();
  });

  it('turns by an arc, a step to take back, and an angle can be typed in its place', () => {
    const { page, middle, grabOf } = withRow();
    const grab = grabOf({ kind: 'turn', axis: 2 });
    // A quarter turn counter-clockwise as the eye sees it: y runs down the screen.
    const [x, y] = [grab.x - middle.x, grab.y - middle.y];
    page.drag(input(grab), input({ x: middle.x + y, y: middle.y - x }));
    const [stroke] = page.now().strokes ?? [];
    expect(stroke).toMatchObject(transform({ type: 'turn', axis: 'z' }));
    expect(stroke?.type === 'transform' && stroke.motion.type === 'turn' ? stroke.motion.angle : NaN).toBeCloseTo(
      Math.PI / 2,
    );
    const value = page.ui.getState().handleValue;
    expect(value).toMatchObject({ label: 'handle.turned', unit: 'angle', range: 'any' });
    value?.apply?.(0.25);
    expect(page.now().strokes).toMatchObject([transform({ type: 'turn', axis: 'z', angle: 0.25 })]);
    // Nothing typed is no stroke, and leaves nothing to type.
    page.ui.getState().handleValue?.apply?.(0);
    expect(page.now()).toEqual(newFreeform([7]));
    expect(page.ui.getState().handleValue).toBeNull();
    page.handles.dispose();
  });

  it('moves along the rows and in the view, by an arrow as by the point itself', () => {
    const rows = withRow('rows');
    // All picked ones lie in one row along V, so that the point itself runs along it: across it nothing happens.
    rows.page.drag(over(2, 4), pointerAt(47, 26));
    expect(rows.page.now().strokes).toMatchObject([
      { type: 'move', entry: { frame: { type: 'rows' }, offset: [0, 7, 0] } },
    ]);
    rows.page.handles.dispose();
    const view = withRow('view');
    view.page.drag(over(2, 4), pointerAt(47, 26));
    const [stroke] = view.page.now().strokes ?? [];
    expect(stroke).toMatchObject({ type: 'move', entry: { offset: [7, 6, 0] } });
    expect(stroke?.type === 'move' && stroke.entry.frame).toEqual({ type: 'axes', x: [1, 0, 0], y: [0, 1, 0] });
    view.page.handles.dispose();
  });

  it('that goes nowhere is a click on what lies under the handle', () => {
    const { page } = withRow();
    // The arrow along y runs over the control point (4, 4).
    page.drag(over(4, 4));
    expect(page.picked()).toEqual([nodeAt(4, 4)]);
    expect(page.now().strokes ?? []).toEqual([]);
    page.handles.dispose();
  });

  it.each([
    { falloff: 0, centre: 'middle', turns: false },
    { falloff: 2, centre: 'middle', turns: true },
    { falloff: 0, centre: nodeAt(4, 4), turns: true },
  ] as const)(
    'turns a single control point only where something moves: $falloff, $centre',
    ({ falloff, centre, turns }) => {
      const { page, middle, grabOf } = withPicked([[2, 3]], 'world', centre, falloff);
      const grab = grabOf({ kind: 'turn', axis: 2 });
      page.drag(input(grab), input({ x: middle.x + (grab.y - middle.y), y: middle.y - (grab.x - middle.x) }));
      expect((page.now().strokes ?? []).filter(({ type }) => type === 'transform')).toHaveLength(turns ? 1 : 0);
      page.handles.dispose();
    },
  );
});

describe('the centre of a turn and a scaling', () => {
  it('is the control point clicked with Alt, held or not, and the middle again by another click or another pick', () => {
    const page = open();
    const centre = () => page.ui.getState().freeform.centre;
    const alt = { ...over(0, 0), behind: true };
    // Without a pick Alt is the view's.
    expect(page.viewer.altPressTaken?.(alt.screen)).toBe(false);
    page.drag(over(2, 3));
    expect(page.viewer.altPressTaken?.(alt.screen)).toBe(true);
    page.drag(alt);
    expect([centre(), page.picked()]).toEqual([nodeAt(0, 0), [nodeAt(2, 3)]]);
    page.drag(alt);
    expect(centre()).toBe('middle');
    page.drag(alt);
    page.drag({ ...over(4, 5), toggle: true });
    expect(centre()).toBe(nodeAt(0, 0));
    page.handles.keyDown?.({ key: 'Escape' });
    expect(centre()).toBe('middle');
    page.handles.dispose();
    expect(page.viewer.altPressTaken).toBeNull();
  });
});

describe('a slide', () => {
  it('sets the tension by the second row, in the measure of the arm, and stays above its least', () => {
    const page = open();
    // The second column lies one arm of 10 mm from the side; half as far again is half as much again.
    page.drag(over(2, 1), pointerAt(15, 20));
    expect(page.now().edges).toEqual([{ edge: 11, condition: 'G2', tension: 1.5 }]);
    page.drag(over(2, 1), pointerAt(-40, 20));
    expect(page.now().edges).toEqual([{ edge: 11, condition: 'G2', tension: 0.05 }]);
    page.handles.dispose();
  });

  it('sets the fullness by the third row, and changes nothing for a row that is held', () => {
    const page = open();
    page.drag(over(2, 2), pointerAt(23, 20));
    expect(page.now().edges).toEqual([{ edge: 11, condition: 'G2', fullness: 0.3 }]);
    const held = open({
      ...REPORT,
      faces: [{ ...NET, edges: [edgeView(11, 0, 'G0')], bound: NET.bound.map(() => true) }],
    });
    held.drag(over(2, 1), pointerAt(15, 20));
    expect(held.now().edges).toEqual([]);
    page.handles.dispose();
    held.handles.dispose();
  });
});

describe('the open page', () => {
  it('sums up the strokes of its tools as well, and takes one back that fails', async () => {
    const page = open();
    const evened = withStroke(page.now(), evening(NET, 0, [[2, 3]], 'full', 0.5));
    page.app.actions.updateDraft(evened, false);
    await page.answer({ code: 'Operation.Freeform.BaseFolds', objects: [7], numbers: [], position: null });
    expect(page.now()).toEqual(newFreeform([7]));
    page.handles.dispose();
  });

  it('lets the pick go once the net has other rows, and with the page', async () => {
    const page = open();
    page.drag(over(2, 3));
    await page.answer(REPORT);
    expect(page.picked()).toEqual([nodeAt(2, 3)]);
    await page.answer({ ...REPORT, faces: [{ ...NET, counts: [4, 9] }] });
    expect(page.picked()).toEqual([]);
    page.drag(over(2, 3));
    page.app.store.setState({ mode: { kind: 'model' } });
    expect(page.ui.getState().freeform.picked).toBeNull();
    page.handles.dispose();
  });
});
