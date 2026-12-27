// The view selector: a cube around the model with its edges and corners cut off, which has one face for every standard
// view. The face of a view is the one seen head-on from the view's direction: six octagons for the sides of the model,
// twelve rectangles between two sides, eight hexagons between three. This module is its geometry (the faces, where
// they lie for a camera, their outlines on the screen, the face under a screen position) and how it is drawn.
//
// Two things make every face reachable from every direction. The selector has a perspective of its own, with the eye
// `EYE_DISTANCE` away, although the model is drawn orthographically: seen along an axis, the four sides around the view
// would otherwise be seen edge on. And the sides that are seen from inside (those turned away from the eye) lie apart
// from the cube, moved outwards along their normals, so that they show beside the cube instead of behind it.
import type { ScreenPoint, StandardView, Vec3 } from './api';
import { check } from './bug';
import type { CameraBasis, CameraPose, Viewport } from './camera/camera';
import {
  cameraBasis,
  fitPose,
  INITIAL_HEIGHT,
  MIN_FIT_HEIGHT,
  orientationBasis,
  pixelSize,
  ScreenProjection,
  STANDARD_VIEW_DIRECTIONS,
  STANDARD_VIEWS,
} from './camera/camera';
import { boundsCenter, boundsDiagonal, BoundsBuilder } from './math/bounds';
import type { Quat } from './math/quat';
import { add, addScaled, cross, dot, length, normalize, scale, sub, ZERO } from './math/vec3';
import {
  cssColor,
  SELECTOR_APART_OPACITY,
  SELECTOR_HOVER_COLOR,
  SELECTOR_HOVER_OPACITY,
  SELECTOR_HOVER_WIDTH,
  SELECTOR_OPACITY,
  SELECTOR_OUTLINE_OPACITY,
  SELECTOR_OUTLINE_WIDTH,
  type ViewColors,
} from './render/palette';

/**
 * How much of the cube is cut off along each of its edges, in half-sizes of the cube and measured on both sides the
 * edge joins: a fifth. A side keeps four fifths of its width, the face between two sides is wide enough to hit (a
 * sixth of a side seen head-on), and the corners come out as regular hexagons.
 */
const CUT = 0.2;

/**
 * The distances of the corners of the faces from the centre along the three axes, in half-sizes, largest first: a
 * corner has each of them along one axis. The plane of a side lies at the first; the cut of an edge takes `CUT` off
 * the second, the cut of a corner `CUT` more off the third.
 */
const LEVELS: readonly [number, number, number] = [1, 1 - CUT, 1 - 2 * CUT];

/**
 * The distance of the eye from the centre of the selector, in half-sizes: ten times the width of the cube. Near enough
 * that a side seen edge on by an orthographic camera opens to a strip a twentieth of its width, which can be seen and
 * hit; far enough that the cube still reads as the box of the orthographic model (its near side is drawn a twentieth
 * larger, its far side a twentieth smaller).
 */
const EYE_DISTANCE = 20;

/**
 * How far a side seen from inside lies apart from the cube at least, in half-sizes: far enough to clear the cube's
 * silhouette when the side is seen edge on, near enough to belong to the cube.
 */
const APART_BASE = 0.15;

/**
 * How much farther a side lies apart when it is turned fully away from the eye, in half-sizes; in between, in
 * proportion to the cosine of the angle between its normal and the view. The farther behind the cube a side lies, the
 * farther it has to move for a part of it to show beside the cube.
 */
const APART_TURNED = 0.5;

/**
 * The half-size of the selector of an empty scene, in millimetres: a quarter of the height the view shows before
 * anything is fitted, so that the selector fills about that view.
 */
const EMPTY_HALF_SIZE = INITIAL_HEIGHT / 4;

/**
 * The smallest half-size of the selector, in millimetres: a quarter of the smallest height a fit shows, so that the
 * selector of a model the size of a point still fills most of the view fitted to it.
 */
const MIN_HALF_SIZE = MIN_FIT_HEIGHT / 4;

/** An axis of the cube, or the index of a level. */
type Index = 0 | 1 | 2;

/** The axes of the cube. */
const AXES: readonly Index[] = [0, 1, 2];

/** Every assignment of the three levels to the three axes: the level of the x, the y and the z axis. */
const LEVEL_ORDERS: readonly (readonly [Index, Index, Index])[] = [
  [0, 1, 2],
  [0, 2, 1],
  [1, 0, 2],
  [1, 2, 0],
  [2, 0, 1],
  [2, 1, 0],
];

/** The two directions along an axis. */
const SIGNS: readonly number[] = [-1, 1];

/**
 * A face of the selector in the cube's own coordinates: the centre at the origin, the half-size as the unit, the axes
 * those of the world. Invariant: the corners lie in the plane at `distance` along `normal` and form a convex polygon,
 * counterclockwise seen from outside.
 */
interface Face {
  readonly view: StandardView;
  /** The unit normal, pointing away from the cube: the direction the view is seen from. */
  readonly normal: Vec3;
  /** The distance of the face's plane from the centre. */
  readonly distance: number;
  readonly corners: readonly Vec3[];
  /** Whether the face is one of the six sides of the cube, which lie apart when seen from inside. */
  readonly side: boolean;
}

/**
 * The corners of the face that is seen head-on from `direction`, counterclockwise seen from there. The 48 corners of
 * the selector are the points with one of the levels along each axis, in either direction. A face between n sides has
 * those that lie, along the axes of its sides, on its side of the centre at one of the n largest levels: eight for a
 * side, four between two sides, six between three.
 */
function cornersOf(direction: Vec3): readonly Vec3[] {
  const sides = direction.filter((component) => component !== 0).length;
  const corners: Vec3[] = [];
  for (const levels of LEVEL_ORDERS) {
    for (const x of SIGNS) {
      for (const y of SIGNS) {
        for (const z of SIGNS) {
          const signs: Vec3 = [x, y, z];
          const onFace = AXES.every((axis) =>
            direction[axis] === 0 ? levels[axis] >= sides : levels[axis] < sides && signs[axis] === direction[axis],
          );
          if (onFace) {
            corners.push([x * LEVELS[levels[0]], y * LEVELS[levels[1]], z * LEVELS[levels[2]]]);
          }
        }
      }
    }
  }
  const [first] = corners;
  check(first !== undefined, 'every standard view has a face with corners');
  // Around the face's middle, by the angle from the first corner towards the normal's left: counterclockwise.
  const normal = normalize(direction);
  const middle = scale(
    corners.reduce((sum, corner) => add(sum, corner), ZERO),
    1 / corners.length,
  );
  const ahead = normalize(sub(first, middle));
  const left = cross(normal, ahead);
  const angle = (corner: Vec3): number => {
    const from = sub(corner, middle);
    return Math.atan2(dot(from, left), dot(from, ahead));
  };
  return corners.toSorted((a, b) => angle(a) - angle(b));
}

/** The faces of the selector: one for each standard view, seen head-on from the view's direction. */
const FACES: readonly Face[] = STANDARD_VIEWS.map((view) => {
  const direction = STANDARD_VIEW_DIRECTIONS[view];
  const corners = cornersOf(direction);
  const [first] = corners;
  check(first !== undefined, 'every standard view has a face with corners');
  const normal = normalize(direction);
  return { view, normal, distance: dot(first, normal), corners, side: length(direction) === 1 };
});

/**
 * Where a face lies for the eye. `front`: on the cube, its outside seen. `back`: on the cube, seen from inside through
 * the faces in front. `apart`: a side seen from inside, moved outwards from the cube.
 */
export type SelectorFacePlace = 'front' | 'back' | 'apart';

/** The order in which the places are drawn: what lies apart is behind the cube, the cube's back behind its front. */
const DRAW_ORDER: Readonly<Record<SelectorFacePlace, number>> = { apart: 0, back: 1, front: 2 };

/** A face of the selector on the screen. */
export interface SelectorFace {
  readonly view: StandardView;
  readonly place: SelectorFacePlace;
  /** Its outline in CSS pixels: a convex polygon, flat (without area) when the face is seen edge on. */
  readonly outline: readonly ScreenPoint[];
}

/** A face as the eye sees it, before it is put on a screen. */
interface SeenFace {
  readonly face: Face;
  readonly place: SelectorFacePlace;
  /**
   * Its corners in the plane through the centre across the view, where the perspective puts them: along the camera's
   * right and up, in half-sizes.
   */
  readonly corners: readonly (readonly [number, number])[];
  /** How far the middle of the face lies in front of the centre, towards the eye, in half-sizes. */
  readonly depth: number;
}

/**
 * The faces as an eye `EYE_DISTANCE` in front of the centre sees them, in the order they are drawn: farthest first.
 * A ray from the eye meets what lies apart only after it has left the cube (the eye is on the inner side of the plane
 * a side was moved from), and the back of the cube after its front; faces of the same place do not overlap, except
 * sides apart, which are ordered by their depth.
 */
function seenFaces(basis: CameraBasis): readonly SeenFace[] {
  const { right, up, back } = basis;
  return FACES.map((face): SeenFace => {
    const towards = dot(face.normal, back);
    // The eye sees the outside of a face when it lies beyond the face's plane.
    const outside = towards * EYE_DISTANCE > face.distance;
    const place: SelectorFacePlace = outside ? 'front' : face.side ? 'apart' : 'back';
    const moved = place === 'apart' ? APART_BASE + APART_TURNED * Math.max(0, -towards) : 0;
    const corners = face.corners.map((corner): readonly [number, number] => {
      const point = addScaled(corner, face.normal, moved);
      const enlarged = EYE_DISTANCE / (EYE_DISTANCE - dot(point, back));
      return [dot(point, right) * enlarged, dot(point, up) * enlarged];
    });
    return { face, place, corners, depth: (face.distance + moved) * towards };
  }).toSorted((a, b) => DRAW_ORDER[a.place] - DRAW_ORDER[b.place] || a.depth - b.depth);
}

/**
 * The cube of the selector in the world. Invariant: `halfSize` is positive and finite, `center` finite; established by
 * the constructor.
 */
export class SelectorCube {
  /** The centre of the cube, in world coordinates. */
  readonly center: Vec3;
  /** Half the width of the cube before its edges are cut, in millimetres. */
  readonly halfSize: number;

  /**
   * The cube around `points`: centred on their box, its half-size half the box's diagonal, so that the model stays
   * inside the cube however it is turned; at least `MIN_HALF_SIZE`. Without points the cube of an empty scene, about
   * the origin.
   *
   * # Preconditions
   * The coordinates are finite.
   *
   * # Errors
   * Throws `ViewerBug` for a coordinate that is not finite.
   *
   * # Cost
   * O(n) for n points.
   */
  constructor(points: readonly Vec3[]) {
    const builder = new BoundsBuilder();
    for (const point of points) {
      check(point.every(Number.isFinite), 'the points the view selector surrounds are finite');
      builder.addPoint(...point);
    }
    const bounds = builder.build();
    this.center = bounds === null ? ZERO : boundsCenter(bounds);
    this.halfSize = bounds === null ? EMPTY_HALF_SIZE : Math.max(MIN_HALF_SIZE, boundsDiagonal(bounds) / 2);
  }

  /**
   * The faces on the screen of a camera, in the order they are drawn: farthest first, so that the last face under a
   * position is the nearest. The centre of the cube is where the camera shows it; a length across the view through
   * the centre is as long as the camera shows it there.
   *
   * # Preconditions
   * `pose` is a camera pose and `viewport` has a positive size.
   *
   * # Cost
   * Constant: 26 faces of at most eight corners.
   */
  faces(pose: CameraPose, viewport: Viewport): readonly SelectorFace[] {
    const middle = new ScreenProjection(pose, viewport).point(this.center);
    const pixels = this.halfSize / pixelSize(pose, viewport);
    return seenFaces(cameraBasis(pose)).map(({ face, place, corners }) => ({
      view: face.view,
      place,
      outline: corners.map(([x, y]) => ({ x: middle.x + x * pixels, y: middle.y - y * pixels })),
    }));
  }

  /**
   * The pose with the given orientation that shows the whole selector, the sides apart from it included, with the
   * margin of a fit. The corners are fitted where the selector's perspective shows them across the view through its
   * centre, with the general fit.
   *
   * # Preconditions
   * `orientation` is a unit quaternion and `viewport` has a positive size.
   *
   * # Cost
   * Constant.
   */
  fit(orientation: Quat, viewport: Viewport): CameraPose {
    const basis = orientationBasis(orientation);
    const shown = seenFaces(basis).flatMap(({ corners }) =>
      corners.map(([x, y]) =>
        addScaled(addScaled(this.center, basis.right, x * this.halfSize), basis.up, y * this.halfSize),
      ),
    );
    return fitPose(orientation, shown, viewport);
  }
}

/** Whether a convex polygon on the screen covers a position; one without area, and its border, cover nothing. */
function covers(outline: readonly ScreenPoint[], at: ScreenPoint): boolean {
  let turn = 0;
  for (const [index, from] of outline.entries()) {
    const to = outline[(index + 1) % outline.length];
    check(to !== undefined, 'an index modulo the length of an outline is one of its corners');
    // On which side of the border from one corner to the next the position lies: the same for all inside.
    const side = Math.sign((to.x - from.x) * (at.y - from.y) - (to.y - from.y) * (at.x - from.x));
    if (side === 0 || (turn !== 0 && side !== turn)) {
      return false;
    }
    turn = side;
  }
  return turn !== 0;
}

/**
 * The view of the face under a screen position, or none beside the faces: of the nearest face, or with `behind` of the
 * nearest that is seen from inside (at the back of the cube or apart from it), which a face in front may cover.
 *
 * # Preconditions
 * `faces` are in the order [`SelectorCube.faces`] gives them: farthest first.
 *
 * # Cost
 * O(corners of the faces), no allocation.
 */
export function selectorViewAt(faces: readonly SelectorFace[], at: ScreenPoint, behind: boolean): StandardView | null {
  const hit = faces.findLast((face) => !(behind && face.place === 'front') && covers(face.outline, at));
  return hit?.view ?? null;
}

/** What drawing the selector needs of a 2D context. */
export type SelectorContext = Pick<
  CanvasRenderingContext2D,
  | 'save'
  | 'restore'
  | 'beginPath'
  | 'moveTo'
  | 'lineTo'
  | 'closePath'
  | 'fill'
  | 'stroke'
  | 'fillStyle'
  | 'strokeStyle'
  | 'lineWidth'
  | 'lineJoin'
>;

/** Lays the outline of a face as the current path. */
function trace(context: SelectorContext, outline: readonly ScreenPoint[]): void {
  context.beginPath();
  for (const [index, corner] of outline.entries()) {
    if (index === 0) {
      context.moveTo(corner.x, corner.y);
    } else {
      context.lineTo(corner.x, corner.y);
    }
  }
  context.closePath();
}

/**
 * Draws the faces of the selector as panes of glass with borders in the colours of the theme, `colors`, in the order
 * given: those on the cube faint, so that the model shows through its front and its back, the sides apart from it
 * stronger, as they lie on the background.
 * The face of `highlighted` is drawn last, in the colour of the hover, so that no other border crosses its own.
 *
 * # Preconditions
 * `faces` are in the order [`SelectorCube.faces`] gives them; the context draws in CSS pixels.
 *
 * # Cost
 * O(corners of the faces), no allocation.
 */
export function paintViewSelector(
  context: SelectorContext,
  faces: readonly SelectorFace[],
  highlighted: StandardView | null,
  colors: Pick<ViewColors, 'selector' | 'selectorOutline'>,
): void {
  context.save();
  context.lineJoin = 'round';
  context.lineWidth = SELECTOR_OUTLINE_WIDTH;
  context.strokeStyle = cssColor(colors.selectorOutline, SELECTOR_OUTLINE_OPACITY);
  for (const face of faces) {
    if (face.view === highlighted) {
      continue;
    }
    trace(context, face.outline);
    context.fillStyle = cssColor(colors.selector, face.place === 'apart' ? SELECTOR_APART_OPACITY : SELECTOR_OPACITY);
    context.fill();
    context.stroke();
  }
  const face = faces.find((candidate) => candidate.view === highlighted);
  if (face !== undefined) {
    trace(context, face.outline);
    context.fillStyle = cssColor(SELECTOR_HOVER_COLOR, SELECTOR_HOVER_OPACITY);
    context.fill();
    context.lineWidth = SELECTOR_HOVER_WIDTH;
    context.strokeStyle = cssColor(SELECTOR_HOVER_COLOR);
    context.stroke();
  }
  context.restore();
}
