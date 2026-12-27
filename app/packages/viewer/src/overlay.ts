// The 2D overlay above the model: the viewer's own markers (dots on emphasized vertices, the labels of the base
// planes, the origin of the world, the points and frames of debug values) and the painters of the UI, each frame, with a projection from world or frame
// coordinates to the screen. Lines of the model, sketch curves and debug values among them, are drawn by the
// renderer.
import type { NameId } from '@purrametric/protocol';

import type { AxisLabels, OverlayContext, OverlayPainter, ScreenPoint, StandardView, Theme, Vec3 } from './api';
import type { ScreenProjection } from './camera/camera';
import { paintDebugMarkers } from './debug-overlay';
import { EMPHASIS_NONE, entryFor } from './emphasis';
import type { Frame } from './math/frame';
import { frameToWorld } from './math/frame';
import { paintErrorMarker, paintOriginAxes } from './marks';
import { X_AXIS, Y_AXIS, Z_AXIS } from './math/vec3';
import {
  AXIS_COLORS,
  BASE_PLANE_BORDER,
  CONSTRUCTION_POINT_LINE,
  CONSTRUCTION_POINT_RADIUS,
  cssColor,
  originCssColor,
  PLANE_LABEL_FONT,
  PLANE_LABEL_INSET,
  PLANE_LABEL_MIN_FACING,
  TRIAD_AXIS_PIXELS,
  TRIAD_LABEL_FONT,
  TRIAD_LABEL_GAP,
  TRIAD_LINE_WIDTH,
  TRIAD_MARGIN,
  VERTEX_DOT_RADIUS,
  VIEW_COLORS,
} from './render/palette';
import type { DebugGeometry } from './scene/debug-geometry';
import { planeCorners, type PlaneShape } from './scene/plane-shapes';
import type { PickPoint } from './scene/view-geometry';
import { paintViewSelector, type SelectorFace } from './view-selector';

/** The view selector as a frame shows it. */
export interface ShownSelector {
  /** Its faces on the screen, farthest first. */
  readonly faces: readonly SelectorFace[];
  /** The view whose face is drawn in the colour of the hover, or none. */
  readonly highlighted: StandardView | null;
}

/** The label of a shown base plane: its shape, its text and the emphasis code it is drawn in. */
export interface PlaneLabel {
  readonly shape: PlaneShape;
  readonly text: string;
  readonly code: number;
}

/** What the overlay of a frame shows besides the painters. */
export interface OverlayScene {
  readonly vertices: readonly PickPoint[];
  /** The points to pick, which show as dots whether emphasized or not; none if no field takes them. */
  readonly pickablePoints: readonly PickPoint[];
  /** The construction points of the view, which always show, as rings. */
  readonly constructionPoints: readonly PickPoint[];
  /** The emphasis code of a name. */
  readonly codeOf: (name: NameId) => number;
  /** The debug values, or none. */
  readonly debug: DebugGeometry | null;
  /** The world size of one CSS pixel. */
  readonly pixel: number;
  /** Whether the origin of the world is drawn. */
  readonly originShown: boolean;
  /** The labels of the shown base planes. */
  readonly planeLabels: readonly PlaneLabel[];
  /** The labels of the triad's axes x, y and z, in the UI's language, or none to draw them without. */
  readonly axisLabels: AxisLabels | null;
  /** The places of errors to mark, in world coordinates. */
  readonly errorMarkers: readonly Vec3[];
  /** The view selector, or none while it is not shown. */
  readonly selector: ShownSelector | null;
}

/** The axes of the world, along which the origin mark points. */
const WORLD_AXES: readonly Vec3[] = [X_AXIS, Y_AXIS, Z_AXIS];

/** What drawing the triad needs of a 2D context. */
export type TriadContext = Pick<
  CanvasRenderingContext2D,
  | 'save'
  | 'restore'
  | 'beginPath'
  | 'moveTo'
  | 'lineTo'
  | 'stroke'
  | 'fillText'
  | 'lineWidth'
  | 'lineCap'
  | 'font'
  | 'textAlign'
  | 'textBaseline'
  | 'strokeStyle'
  | 'fillStyle'
>;

/**
 * Draws the triad of the world's axes in the bottom left corner of the view, turned with the view: each axis in its
 * colour, [`TRIAD_AXIS_PIXELS`] long when it lies across the view, with its label beyond its end; the axes farther
 * from the viewer first, so that the nearer ones cover them.
 *
 * # Preconditions
 * `height` is the height of the overlay in CSS pixels; `pixel` the world size of one CSS pixel.
 */
export function paintTriad(
  context: TriadContext,
  projection: ScreenProjection,
  pixel: number,
  labels: AxisLabels | null,
  height: number,
): void {
  const center = { x: TRIAD_MARGIN + TRIAD_AXIS_PIXELS, y: height - TRIAD_MARGIN - TRIAD_AXIS_PIXELS };
  const zero = projection.point([0, 0, 0]);
  const length = TRIAD_AXIS_PIXELS * pixel;
  const axes = WORLD_AXES.map((axis, index) => {
    const end = projection.point([axis[0] * length, axis[1] * length, axis[2] * length]);
    return { index, dx: end.x - zero.x, dy: end.y - zero.y, depth: projection.depth(axis[0], axis[1], axis[2]) };
  }).toSorted((a, b) => a.depth - b.depth);
  context.save();
  context.lineWidth = TRIAD_LINE_WIDTH;
  context.lineCap = 'round';
  context.font = TRIAD_LABEL_FONT;
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  for (const { index, dx, dy } of axes) {
    const color = cssColor(AXIS_COLORS[index] ?? AXIS_COLORS[0]);
    const end = { x: center.x + dx, y: center.y + dy };
    context.strokeStyle = color;
    context.beginPath();
    context.moveTo(center.x, center.y);
    context.lineTo(end.x, end.y);
    context.stroke();
    const label = labels?.[index];
    if (label !== undefined) {
      const shown = Math.hypot(dx, dy);
      const gap = shown === 0 ? 0 : TRIAD_LABEL_GAP / shown;
      context.fillStyle = color;
      context.fillText(label, end.x + dx * gap, end.y + dy * gap);
    }
  }
  context.restore();
}

/** What drawing the labels of the planes needs of a 2D context. */
export type PlaneLabelContext = Pick<
  CanvasRenderingContext2D,
  'save' | 'restore' | 'fillText' | 'font' | 'textAlign' | 'textBaseline' | 'fillStyle'
>;

/**
 * Draws the label of every plane in the corner of its square nearest the top left of the view (the least sum of the
 * screen coordinates), [`PLANE_LABEL_INSET`] pixels inside it towards the plane's middle, in the colour of the plane's
 * border by its emphasis. A plane seen nearly edge on (its normal less than [`PLANE_LABEL_MIN_FACING`] towards the
 * viewer) gets no label, which would lie on a line.
 *
 * # Cost
 * O(labels), no allocation besides the corners of each plane.
 */
export function paintPlaneLabels(
  context: PlaneLabelContext,
  projection: ScreenProjection,
  labels: readonly PlaneLabel[],
): void {
  context.save();
  context.font = PLANE_LABEL_FONT;
  for (const { shape, text, code } of labels) {
    const origin = frameToWorld(shape.frame, [0, 0, 0]);
    const normal = frameToWorld(shape.frame, [0, 0, 1]);
    const facing =
      projection.depth(normal[0], normal[1], normal[2]) - projection.depth(origin[0], origin[1], origin[2]);
    if (Math.abs(facing) < PLANE_LABEL_MIN_FACING) {
      continue;
    }
    const corners = planeCorners(shape).map((corner) => projection.point(corner));
    const middle = projection.point(origin);
    const corner = corners.reduce((best, candidate) =>
      candidate.x + candidate.y < best.x + best.y ? candidate : best,
    );
    const inward = { x: Math.sign(middle.x - corner.x), y: Math.sign(middle.y - corner.y) };
    const [r, g, b] = entryFor(BASE_PLANE_BORDER, code);
    context.fillStyle = cssColor([r, g, b]);
    // The text extends from the corner into the plane: to the side of the middle, horizontally and vertically.
    context.textAlign = inward.x < 0 ? 'right' : 'left';
    context.textBaseline = inward.y < 0 ? 'bottom' : 'top';
    context.fillText(text, corner.x + inward.x * PLANE_LABEL_INSET, corner.y + inward.y * PLANE_LABEL_INSET);
  }
  context.restore();
}

/** Draws the origin of the world: its three axes with arrows, [`ORIGIN_AXIS_PIXELS`] long across the view. */
function paintWorldOrigin(overlay: OverlayContext): void {
  const { context, pixel, theme } = overlay;
  paintOriginAxes(context, pixel, (point) => overlay.project(point), WORLD_AXES, originCssColor(theme));
}

/**
 * The screen position of a point given in world coordinates, or in those of `frame` if one is given; none if it lies
 * behind the camera (more than `reach` towards the viewer from the target).
 */
export function projectForOverlay(
  projection: ScreenProjection,
  reach: number,
  point: Vec3,
  frame?: Frame,
): ScreenPoint | null {
  const p = frame === undefined ? point : frameToWorld(frame, point);
  if (projection.depth(p[0], p[1], p[2]) > reach) {
    return null;
  }
  return projection.point(p);
}

/**
 * The overlay context of a frame drawn in `theme`, projecting with [`projectForOverlay`]; `occluded` answers for the
 * frame's camera.
 */
export function overlayContext(
  context: CanvasRenderingContext2D,
  projection: ScreenProjection,
  reach: number,
  pixel: number,
  occluded: (point: Vec3) => boolean,
  theme: Theme,
): OverlayContext {
  return {
    context,
    project: (point, frame) => projectForOverlay(projection, reach, point, frame),
    pixel,
    occluded,
    theme,
  };
}

/** Transparent black, which the overlay is cleared to. */
const TRANSPARENT = 'rgb(0 0 0 / 0)';

/**
 * Clears the whole overlay by drawing transparent over it with the composite operation `copy`, which replaces every
 * pixel. A fill is drawing, so a frame that draws nothing else (e.g. the first after a sketch is closed) still clears
 * the frame before it.
 */
function clearOverlay(context: CanvasRenderingContext2D): void {
  context.save();
  context.setTransform(1, 0, 0, 1, 0, 0);
  context.globalCompositeOperation = 'copy';
  context.fillStyle = TRANSPARENT;
  context.fillRect(0, 0, context.canvas.width, context.canvas.height);
  context.restore();
}

/**
 * Clears the overlay and draws a frame of it: dots on the emphasized vertices and the points to pick, the labels of
 * the base planes, the triad of the axes, the origin of the world if shown, the markers of the debug values, then the painters in the order they were
 * added, each with its own state of the 2D context, the view selector over all of them, as it surrounds the model, and
 * last the marker of the place of an error, which nothing covers. Everything is drawn in CSS pixels, each `pixelRatio`
 * device pixels of the canvas. A marker behind the camera is left out.
 *
 * # Preconditions
 * `overlay` draws on the overlay's canvas with `projection`, the projection of the frame; `scene.pixel` is the world
 * size of one CSS pixel in it.
 *
 * # Cost
 * O(v) for v vertices and points to pick, plus the markers of the debug values and the painters.
 */
export function paintOverlay(
  overlay: OverlayContext,
  pixelRatio: number,
  projection: ScreenProjection,
  scene: OverlayScene,
  painters: Iterable<OverlayPainter>,
): void {
  const { context } = overlay;
  const colors = VIEW_COLORS[overlay.theme];
  clearOverlay(context);
  context.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
  context.save();
  for (const vertex of scene.vertices) {
    const code = scene.codeOf(vertex.name);
    if (code === EMPHASIS_NONE) {
      continue;
    }
    const s = projection.point(vertex.point);
    context.fillStyle = cssColor(entryFor(colors.sketchStroke, code));
    context.beginPath();
    context.arc(s.x, s.y, VERTEX_DOT_RADIUS, 0, 2 * Math.PI);
    context.fill();
  }
  for (const point of scene.pickablePoints) {
    const s = projection.point(point.point);
    context.fillStyle = cssColor(entryFor(colors.sketchStroke, scene.codeOf(point.name)));
    context.beginPath();
    context.arc(s.x, s.y, VERTEX_DOT_RADIUS, 0, 2 * Math.PI);
    context.fill();
  }
  for (const point of scene.constructionPoints) {
    const s = projection.point(point.point);
    context.strokeStyle = cssColor(entryFor(colors.sketchStroke, scene.codeOf(point.name)));
    context.lineWidth = CONSTRUCTION_POINT_LINE;
    context.beginPath();
    context.arc(s.x, s.y, CONSTRUCTION_POINT_RADIUS, 0, 2 * Math.PI);
    context.stroke();
  }
  context.restore();
  paintPlaneLabels(context, projection, scene.planeLabels);
  paintTriad(context, projection, scene.pixel, scene.axisLabels, context.canvas.height / pixelRatio);
  if (scene.originShown) {
    paintWorldOrigin(overlay);
  }
  if (scene.debug !== null) {
    paintDebugMarkers(context, projection, scene.pixel, scene.debug);
  }
  for (const painter of painters) {
    context.save();
    painter(overlay);
    context.restore();
  }
  if (scene.selector !== null) {
    paintViewSelector(context, scene.selector.faces, scene.selector.highlighted, colors);
  }
  for (const place of scene.errorMarkers) {
    const marked = overlay.project(place);
    if (marked !== null) {
      paintErrorMarker(context, marked);
    }
  }
}
