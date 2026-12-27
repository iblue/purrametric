// The view selector: its 26 faces, where they lie for a camera, which one a screen position hits, how the camera makes
// room for it and how it is drawn.
import { describe, expect, it } from 'vitest';

import type { ScreenPoint, StandardView, Vec3 } from './api';
import { ViewerBug } from './bug';
import type { CameraPose, Viewport } from './camera/camera';
import {
  FIT_MARGIN,
  INITIAL_HEIGHT,
  INITIAL_POSE,
  MIN_FIT_HEIGHT,
  orbit,
  ScreenProjection,
  STANDARD_VIEW_DIRECTIONS,
  STANDARD_VIEWS,
  standardOrientation,
} from './camera/camera';
import {
  cssColor,
  SELECTOR_APART_OPACITY,
  SELECTOR_HOVER_COLOR,
  SELECTOR_HOVER_OPACITY,
  SELECTOR_OPACITY,
  VIEW_COLORS,
} from './render/palette';
import {
  paintViewSelector,
  SelectorCube,
  type SelectorContext,
  type SelectorFace,
  selectorViewAt,
} from './view-selector';

/** A wide and a tall view, in CSS pixels. */
const WIDE: Viewport = { width: 800, height: 600 };
const TALL: Viewport = { width: 300, height: 900 };
const VIEWPORTS: readonly Viewport[] = [WIDE, TALL];
/** Decimal digits to which positions on the screen agree. */
const PRECISION = 6;
/** A model away from the origin, of three different extents: the corners of its box. */
const MODEL: readonly Vec3[] = [
  [80, -60, 20],
  [140, -20, 40],
];
/** The centre of `MODEL`'s box and half its diagonal. */
const MODEL_CENTER: Vec3 = [110, -40, 30];
const MODEL_RADIUS = Math.hypot(60, 40, 20) / 2;
/** The sides of the model, each with the one opposite. */
const OPPOSITE: readonly (readonly [StandardView, StandardView])[] = [
  ['front', 'back'],
  ['back', 'front'],
  ['left', 'right'],
  ['right', 'left'],
  ['top', 'bottom'],
  ['bottom', 'top'],
];

/** The faces of the selector of `MODEL` and where its centre is on the screen, seen as fitted from a standard view. */
function seenFrom(view: StandardView, viewport: Viewport = WIDE) {
  const cube = new SelectorCube(MODEL);
  const pose = cube.fit(standardOrientation(view), viewport);
  return {
    cube,
    pose,
    faces: cube.faces(pose, viewport),
    middle: new ScreenProjection(pose, viewport).point(cube.center),
  };
}

/** The face of a view among faces. */
function faceOf(faces: readonly SelectorFace[], view: StandardView): SelectorFace {
  const face = faces.find((candidate) => candidate.view === view);
  if (face === undefined) {
    throw new Error(`the selector has a face for ${view}`);
  }
  return face;
}

/** Twice the area of an outline, positive when it runs clockwise on the screen (y down). */
function turning(outline: readonly ScreenPoint[]): number {
  return outline.reduce((sum, from, index) => {
    const to = outline[(index + 1) % outline.length] ?? from;
    return sum + (from.x * to.y - to.x * from.y);
  }, 0);
}

/** The smallest and largest coordinates of outlines. */
function extent(outlines: readonly (readonly ScreenPoint[])[]) {
  const xs = outlines.flatMap((outline) => outline.map((corner) => corner.x));
  const ys = outlines.flatMap((outline) => outline.map((corner) => corner.y));
  return { left: Math.min(...xs), right: Math.max(...xs), top: Math.min(...ys), bottom: Math.max(...ys) };
}

/** How wide the face of a view is on the screen. */
function widthOf(faces: readonly SelectorFace[], view: StandardView): number {
  const { left, right } = extent([faceOf(faces, view).outline]);
  return right - left;
}

/** A context that records the fill of every path it fills, with the path's first corner. */
function recorder() {
  const fills: { readonly style: unknown; readonly at: ScreenPoint | null }[] = [];
  let first: ScreenPoint | null = null;
  const context: SelectorContext = {
    fillStyle: '',
    strokeStyle: '',
    lineWidth: 0,
    lineJoin: 'miter',
    save: () => undefined,
    restore: () => undefined,
    beginPath: () => {
      first = null;
    },
    moveTo: (x, y) => {
      first = { x, y };
    },
    lineTo: () => undefined,
    closePath: () => undefined,
    fill: () => {
      fills.push({ style: context.fillStyle, at: first });
    },
    stroke: () => undefined,
  };
  return { context, fills };
}

describe('SelectorCube', () => {
  it('surrounds the model: centred on its box, half the box diagonal to each side', () => {
    const cube = new SelectorCube(MODEL);
    expect(cube.center).toEqual(MODEL_CENTER);
    expect(cube.halfSize).toBeCloseTo(MODEL_RADIUS, PRECISION);
  });

  it('has a usable size for an empty scene and for a model the size of a point', () => {
    const empty = new SelectorCube([]);
    expect(empty.center).toEqual([0, 0, 0]);
    expect(empty.halfSize).toBe(INITIAL_HEIGHT / 4);
    const point = new SelectorCube([[5, 6, 7]]);
    expect(point.center).toEqual([5, 6, 7]);
    expect(point.halfSize).toBe(MIN_FIT_HEIGHT / 4);
    expect(
      new SelectorCube([
        [0, 0, 0],
        [1e-9, 0, 0],
      ]).halfSize,
    ).toBe(MIN_FIT_HEIGHT / 4);
  });

  it('refuses points that are not finite', () => {
    expect(() => new SelectorCube([[NaN, 0, 0]])).toThrow(ViewerBug);
    expect(() => new SelectorCube([[0, Infinity, 0]])).toThrow(ViewerBug);
  });

  it('has a face for every standard view: six octagons, twelve rectangles, eight hexagons', () => {
    const { faces } = seenFrom('isometric');
    expect(new Set(faces.map((face) => face.view))).toEqual(new Set(STANDARD_VIEWS));
    expect(faces).toHaveLength(STANDARD_VIEWS.length);
    for (const face of faces) {
      const sides = STANDARD_VIEW_DIRECTIONS[face.view].filter((component) => component !== 0).length;
      expect(face.outline).toHaveLength([8, 4, 6][sides - 1] ?? 0);
    }
  });

  it.each(STANDARD_VIEWS)('shows the face of %s in front, around its centre, when seen from there', (view) => {
    const { faces, middle } = seenFrom(view);
    const face = faceOf(faces, view);
    expect(face.place).toBe('front');
    expect(selectorViewAt(faces, middle, false)).toBe(view);
    // Head-on, the face is drawn as it is: symmetric about the centre of the cube.
    const { left, right, top, bottom } = extent([face.outline]);
    expect((left + right) / 2).toBeCloseTo(middle.x, PRECISION);
    expect((top + bottom) / 2).toBeCloseTo(middle.y, PRECISION);
  });

  it('draws the faces seen from outside the other way round than those seen from inside, all with an area', () => {
    for (const view of STANDARD_VIEWS) {
      // A little off the view, so that no face is seen exactly edge on.
      const { cube, pose } = seenFrom(view);
      const faces = cube.faces(orbit(pose, 7, 4, cube.center), WIDE);
      for (const face of faces) {
        const way = turning(face.outline);
        expect(Math.abs(way)).toBeGreaterThan(0);
        expect(way > 0).toBe(face.place !== 'front');
      }
    }
  });

  it('puts the sides seen from inside apart from the cube, where they show beside it', () => {
    const { faces, middle } = seenFrom('front');
    const placed = (place: SelectorFace['place']) =>
      new Set(faces.filter((face) => face.place === place).map((face) => face.view));
    expect(placed('apart')).toEqual(new Set(['back', 'left', 'right', 'top', 'bottom']));
    expect(placed('front')).toEqual(
      new Set([
        'front',
        'frontLeft',
        'frontRight',
        'frontTop',
        'frontBottom',
        'isometric',
        'isometricFrontLeftTop',
        'isometricFrontRightBottom',
        'isometricFrontLeftBottom',
      ]),
    );
    expect(placed('back').size).toBe(STANDARD_VIEWS.length - 5 - 9);
    const cube = extent(faces.filter((face) => face.place !== 'apart').map((face) => face.outline));
    const left = extent([faceOf(faces, 'left').outline]);
    const right = extent([faceOf(faces, 'right').outline]);
    const top = extent([faceOf(faces, 'top').outline]);
    const bottom = extent([faceOf(faces, 'bottom').outline]);
    // Each of the four sides around the view is a strip clear of the cube, which the pointer can reach.
    expect(left.right).toBeLessThan(cube.left);
    expect(right.left).toBeGreaterThan(cube.right);
    expect(top.bottom).toBeLessThan(cube.top);
    expect(bottom.top).toBeGreaterThan(cube.bottom);
    expect(left.right - left.left).toBeGreaterThan(1);
    expect(selectorViewAt(faces, { x: (left.left + left.right) / 2, y: middle.y }, false)).toBe('left');
    expect(selectorViewAt(faces, { x: middle.x, y: (bottom.top + bottom.bottom) / 2 }, false)).toBe('bottom');
    // The side at the back is farther away and therefore drawn smaller than the one in front, which covers it.
    const front = extent([faceOf(faces, 'front').outline]);
    const back = extent([faceOf(faces, 'back').outline]);
    expect(back.right - back.left).toBeLessThan(front.right - front.left);
    expect(back.left).toBeGreaterThan(front.left);
  });

  it('orders the faces from the farthest to the nearest: apart, the back of the cube, its front', () => {
    for (const view of STANDARD_VIEWS) {
      const order = seenFrom(view).faces.map((face) => ['apart', 'back', 'front'].indexOf(face.place));
      expect(order).toEqual(order.toSorted((a, b) => a - b));
    }
  });

  it('keeps its centre where the camera shows it and grows with the zoom', () => {
    const cube = new SelectorCube(MODEL);
    const pose: CameraPose = { ...INITIAL_POSE, target: [100, -30, 0], height: 400 };
    const middle = new ScreenProjection(pose, WIDE).point(cube.center);
    expect(selectorViewAt(cube.faces(pose, WIDE), middle, false)).toBe('isometric');
    const near = { ...pose, height: pose.height / 2 };
    expect(widthOf(cube.faces(near, WIDE), 'isometric')).toBeCloseTo(
      2 * widthOf(cube.faces(pose, WIDE), 'isometric'),
      PRECISION,
    );
  });

  it.each(STANDARD_VIEWS)('fits every face into the view with the margin of a fit when opened from %s', (view) => {
    for (const viewport of VIEWPORTS) {
      const { faces } = seenFrom(view, viewport);
      const { left, right, top, bottom } = extent(faces.map((face) => face.outline));
      // Centred, and the tighter of the two directions filled up to the margin.
      expect((left + right) / 2).toBeCloseTo(viewport.width / 2, PRECISION);
      expect((top + bottom) / 2).toBeCloseTo(viewport.height / 2, PRECISION);
      const filled = Math.max((right - left) / viewport.width, (bottom - top) / viewport.height);
      expect(filled).toBeCloseTo(1 / FIT_MARGIN, PRECISION);
    }
  });
});

describe('selectorViewAt', () => {
  it.each(OPPOSITE)('reaches behind the face of %s to the side at the back, %s', (view, opposite) => {
    const { faces, middle } = seenFrom(view);
    expect(selectorViewAt(faces, middle, false)).toBe(view);
    expect(selectorViewAt(faces, middle, true)).toBe(opposite);
  });

  it('reaches behind a face on the front of the cube to the one on its back', () => {
    const { faces } = seenFrom('front');
    // Seen from the front, the face between back and left lies behind the one between front and left.
    const { left, right, top, bottom } = extent([faceOf(faces, 'backLeft').outline]);
    const at = { x: (left + right) / 2, y: (top + bottom) / 2 };
    expect(selectorViewAt(faces, at, false)).toBe('frontLeft');
    expect(selectorViewAt(faces, at, true)).toBe('backLeft');
  });

  it('finds nothing beside the faces, on a border or without faces', () => {
    const { faces } = seenFrom('isometric');
    expect(selectorViewAt(faces, { x: 1, y: 1 }, false)).toBeNull();
    expect(selectorViewAt(faces, { x: 1, y: 1 }, true)).toBeNull();
    expect(selectorViewAt([], { x: 1, y: 1 }, false)).toBeNull();
    const square: SelectorFace = {
      view: 'front',
      place: 'front',
      outline: [
        { x: 0, y: 0 },
        { x: 10, y: 0 },
        { x: 10, y: 10 },
        { x: 0, y: 10 },
      ],
    };
    expect(selectorViewAt([square], { x: 5, y: 5 }, false)).toBe('front');
    expect(selectorViewAt([square], { x: 10, y: 5 }, false)).toBeNull();
    expect(selectorViewAt([square], { x: 11, y: 5 }, false)).toBeNull();
    // A face seen edge on has no area and covers nothing.
    const flat: SelectorFace = { ...square, outline: square.outline.map((corner) => ({ x: corner.x, y: 0 })) };
    expect(selectorViewAt([flat], { x: 5, y: 0 }, false)).toBeNull();
  });

  it('takes the nearest of the faces under a position: the last one given', () => {
    const outline = [
      { x: 0, y: 0 },
      { x: 10, y: 0 },
      { x: 0, y: 10 },
    ];
    const faces: readonly SelectorFace[] = [
      { view: 'back', place: 'apart', outline },
      { view: 'backTop', place: 'back', outline },
      { view: 'front', place: 'front', outline },
    ];
    expect(selectorViewAt(faces, { x: 2, y: 2 }, false)).toBe('front');
    expect(selectorViewAt(faces, { x: 2, y: 2 }, true)).toBe('backTop');
  });
});

describe('paintViewSelector', () => {
  it('fills every face once: those apart stronger than those on the cube, the highlighted one last', () => {
    const { faces } = seenFrom('front');
    const { context, fills } = recorder();
    paintViewSelector(context, faces, 'left', VIEW_COLORS.light);
    expect(fills).toHaveLength(faces.length);
    const plain = faces.filter((face) => face.view !== 'left');
    expect(fills.slice(0, -1)).toEqual(
      plain.map((face) => ({
        style: cssColor(VIEW_COLORS.light.selector, face.place === 'apart' ? SELECTOR_APART_OPACITY : SELECTOR_OPACITY),
        at: face.outline[0] ?? null,
      })),
    );
    expect(fills.at(-1)).toEqual({
      style: cssColor(SELECTOR_HOVER_COLOR, SELECTOR_HOVER_OPACITY),
      at: faceOf(faces, 'left').outline[0] ?? null,
    });
  });

  it('highlights nothing without a view', () => {
    const { faces } = seenFrom('front');
    const { context, fills } = recorder();
    paintViewSelector(context, faces, null, VIEW_COLORS.light);
    expect(fills).toHaveLength(faces.length);
    expect(fills.some((fill) => fill.style === cssColor(SELECTOR_HOVER_COLOR, SELECTOR_HOVER_OPACITY))).toBe(false);
  });
});

describe('the cube of an empty scene', () => {
  it('is drawn at the origin with every face inside the fitted view', () => {
    const cube = new SelectorCube([]);
    const pose = cube.fit(INITIAL_POSE.orientation, WIDE);
    const { left, right, top, bottom } = extent(cube.faces(pose, WIDE).map((face) => face.outline));
    expect(left).toBeGreaterThan(0);
    expect(right).toBeLessThan(WIDE.width);
    expect(top).toBeGreaterThan(0);
    expect(bottom).toBeLessThan(WIDE.height);
  });
});
