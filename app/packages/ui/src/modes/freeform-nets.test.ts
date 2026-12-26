// Tests of the handles of a Freeform: what a press picks, the stroke a drag of a control point or of the manipulator
// makes, the tension and the fullness a slide sets, the box, what happens to a stroke once the kernel answered or could
// not build it, the value that can be typed, and what is let go when.
import type { ErrorView, FeatureView, Revived } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import {
  evening,
  type FreeformReport,
  type FreeformSpec,
  newEntry,
  newFreeform,
  withStroke,
} from '../features/freeform';
import { edgeView, NET, nodeAt, REPORT } from '../features/freeform.fixture';
import { draggedPage, pointerAt } from './dragged-page.fixture';
import { freeformNetsController } from './freeform-nets';
import { LOOK_BACK_KEY } from './look-back';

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

/** The move by `offset` of the control points `points` in the axes of the world. */
function moveBy(offset: readonly [number, number, number], points: readonly (readonly [number, number])[]) {
  const entry = newEntry(newFreeform([7]), 0, points, { frame: 'world', falloff: 0 });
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
    const page = open({ faces: [{ ...NET, nodes }] });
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
    await page.answer({ faces: [{ ...NET, layer }] });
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
    const held = open({ faces: [{ ...NET, edges: [edgeView(11, 0, 'G0')], bound: NET.bound.map(() => true) }] });
    held.drag(over(2, 1), pointerAt(15, 20));
    expect(held.now().edges).toEqual([]);
    page.handles.dispose();
    held.handles.dispose();
  });
});

describe('the open page', () => {
  it('sums up the strokes of its tools as well, and takes one back that fails', async () => {
    const page = open();
    const evened = withStroke(page.now(), evening(0, [[2, 3]], 'full', 0.5));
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
    await page.answer({ faces: [{ ...NET, counts: [4, 9] }] });
    expect(page.picked()).toEqual([]);
    page.drag(over(2, 3));
    page.app.store.setState({ mode: { kind: 'model' } });
    expect(page.ui.getState().freeform.picked).toBeNull();
    page.handles.dispose();
  });
});
