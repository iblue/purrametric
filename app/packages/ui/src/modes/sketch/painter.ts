// Draws the open sketch on the viewer's overlay: regions, the sketch's origin with its axes, entities, points, the
// labels of constraints and dimensions, and the preview of the active tool. Drawing projects everything onto the
// screen, so the painter records the projected sketch as the screen index that hit tests and snapping use.
import type { FrameView, NameId, Revived, SketchEntityView, SketchView, SnapPointView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { emphasisCssColor, ORIGIN_COLOR, paintOriginAxes, strokeScreenPath, vec3 } from '@purrametric/viewer/api';
import type { OverlayContext, ScreenPoint } from '@purrametric/viewer/api';

import { BADGE_SIZE, constraintSymbol, drawBadge, inferenceSymbol } from './badges';
import { DIMENSION_COLORS, paintDimension } from './dimension-painter';
import { isDimension, type ValueConstraint } from './dimensions';
import { gridLines, gridStep, type PlaneBounds } from './grid';
import { constrainedNames, type ViewConstraint } from './sketch-model';
import { freeBox } from './screen-index';
import type {
  ScreenBox,
  ScreenCurve,
  ScreenIndex,
  ScreenLabel,
  ScreenMidpoint,
  ScreenOrigin,
  ScreenSketchPoint,
  ScreenSnapPoint,
} from './screen-index';
import type { Snap, SnapTarget } from './snap';
import { inPlane, type WorkPlane, workPlaneAt } from './space';
import type { ToolPreview } from './tools';

/**
 * Colours of the sketch, as in common sketchers: blue is under-defined, black fully defined, purple taken from the
 * model (it follows the model and is defined by it). There is no colour of conflict: the kernel refuses contradicting
 * constraints, so a sketch never has any. Hover and selection take the colours of emphasis of the 3D view, so that an
 * object shows them alike in the sketch and in the model.
 */
export const SKETCH_COLORS = {
  under: '#1d5fd1',
  full: '#111418',
  derived: '#8a3fd1',
  hover: emphasisCssColor('hover'),
  selected: emphasisCssColor('selected'),
  preview: '#1d5fd1',
  inference: '#e0a100',
  grid: 'rgba(90, 100, 115, 0.22)',
  region: 'rgba(29, 95, 209, 0.08)',
  label: '#1a1a1a',
  labelBackground: 'rgba(255, 255, 255, 0.85)',
} as const;

/** Width of a curve in CSS pixels. */
export const CURVE_WIDTH = 1.5;

/** Width of a hovered or selected curve: wide enough to stand out from its neighbours. */
export const EMPHASIS_WIDTH = 3;

/** Side of the square drawn for a point, in CSS pixels. */
export const POINT_SIZE = 5;

/** Dash pattern of construction geometry and previews, in CSS pixels. */
export const DASH: readonly number[] = [6, 4];

/** Font of the labels. */
export const LABEL_FONT = '11px system-ui, sans-serif';

/** Height of a label's box in CSS pixels: the font size and some air. */
export const LABEL_HEIGHT = 15;

/** Space around a label's text in its box, in CSS pixels. */
export const LABEL_PADDING = 3;

/** Space between labels that would cover each other and are moved side by side, in CSS pixels. */
export const LABEL_GAP = 2;

/** How far in pixels a label sits beside what it labels, so that it does not hide the curve. */
export const LABEL_OFFSET = 12;

/** Half the size of the mark of what the pointer snapped to, in CSS pixels: larger than a point, which it surrounds. */
export const SNAP_MARK_RADIUS = 6;

/** Width of the mark of what the pointer snapped to and of its guides, in CSS pixels. */
export const SNAP_MARK_WIDTH = 1.5;

/** Width of the lines of the grid, in CSS pixels: hairlines, behind everything. */
export const GRID_WIDTH = 0.5;

/** The texts the painter writes, from the translations. Symbols are drawings (see `drawBadge`), no text. */
export interface SketchLabels {
  /** The text of a dimension with its value and unit. */
  dimension(constraint: ValueConstraint): string;
  /** The name of a work plane of a 3D sketch. */
  workPlane(plane: WorkPlane): string;
}

/** The work plane of a 3D sketch at the pointer, drawn as a small square in it with its name. */
export interface WorkPlaneMark {
  readonly plane: WorkPlane;
  /** Where the pointer is on it, in the sketch's coordinates. */
  readonly at: SketchPosition;
}

/** The side of the square that shows the work plane at the pointer, in CSS pixels: about a badge and a half. */
export const WORK_PLANE_MARK_PX = 24;

/** What to draw. */
export interface SketchPaint {
  readonly sketch: Revived<SketchView>;
  readonly frame: Revived<FrameView>;
  readonly selection: ReadonlySet<NameId>;
  /**
   * The hovered object; a hovered constraint also emphasizes the objects it constrains, as hover does them, so that the
   * user sees what it relates (from its label in the view or its row in a list).
   */
  readonly hover: NameId | null;
  readonly preview: ToolPreview;
  readonly labels: SketchLabels;
  /**
   * Whether the sketch's origin is drawn (its x and y axes from (0, 0), in the colours of hover and selection when
   * it is hovered or selected) and can be hit and snapped to; hidden, it is neither.
   */
  readonly originShown: boolean;
  /** The points the kernel offers to snap to. */
  readonly snapPoints: readonly Revived<SnapPointView>[];
  /** What the pointer snapped to, if the tool uses it. */
  readonly snap: Snap | null;
  /** The part of the plane the view shows, to draw the grid in; none without a grid. */
  readonly grid: PlaneBounds | null;
  /** The work plane at the pointer in a 3D sketch while a tool places positions on it; none otherwise. */
  readonly workPlane: WorkPlaneMark | null;
  /** The unit direction towards the viewer in the sketch's coordinates: +z in a planar sketch (see `DimensionPaint`). */
  readonly facing: SketchPosition;
}

/**
 * Draws the sketch and returns where it lies on the screen.
 *
 * # Preconditions
 * `frame` is the sketch's frame.
 *
 * # Cost
 * O(polyline points + constraints) projections and draw calls; one array per curve for its screen points.
 */
export function paintSketch(overlay: OverlayContext, paint: SketchPaint): ScreenIndex {
  const { context } = overlay;
  const project = (position: SketchPosition) => overlay.project(position, paint.frame);
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  drawRegions(context, paint.sketch, project);
  if (paint.grid) {
    drawGrid(overlay, paint.grid, project);
  }
  const hovered = hoveredNames(paint.sketch, paint.hover);
  const origin = paint.sketch.origin;
  let originMark: ScreenOrigin | null = null;
  if (paint.originShown) {
    const emphasized = paint.selection.has(origin) || paint.preview.picked.includes(origin);
    originMark = drawOrigin(
      overlay,
      project,
      origin,
      hovered.has(origin) ? SKETCH_COLORS.hover : emphasized ? SKETCH_COLORS.selected : ORIGIN_COLOR,
    );
  }
  // A preview of the kernel is drawn in the preview's colours and stays out of the index, or the pointer would snap to
  // what it is about to create.
  const previewed = new Set(paint.sketch.previewed ? paint.sketch.created.flat() : []);
  const curves: ScreenCurve[] = [];
  const midpoints: ScreenMidpoint[] = [];
  const positions = new Map(paint.sketch.points.map((point) => [point.name, point.position]));
  for (const entity of paint.sketch.entities) {
    if (entity.geometry.type === 'point') {
      continue;
    }
    const { screen, positions: along } = polylineOf(entity, project);
    if (previewed.has(entity.name)) {
      stroke(context, screen, SKETCH_COLORS.preview, CURVE_WIDTH, true);
      continue;
    }
    curves.push({ name: entity.name, screen, positions: along });
    const emphasized = paint.selection.has(entity.name) || paint.preview.picked.includes(entity.name);
    const color = hovered.has(entity.name)
      ? SKETCH_COLORS.hover
      : emphasized
        ? SKETCH_COLORS.selected
        : entity.derivation !== null
          ? SKETCH_COLORS.derived
          : entity.defined
            ? SKETCH_COLORS.full
            : SKETCH_COLORS.under;
    stroke(
      context,
      screen,
      color,
      emphasized || hovered.has(entity.name) ? EMPHASIS_WIDTH : CURVE_WIDTH,
      entity.construction,
    );
    if (entity.geometry.type === 'line') {
      const start = positions.get(entity.geometry.start);
      const end = positions.get(entity.geometry.end);
      const middle: SketchPosition | null =
        start && end ? [(start[0] + end[0]) / 2, (start[1] + end[1]) / 2, (start[2] + end[2]) / 2] : null;
      const at = middle && project(middle);
      if (middle && at) {
        midpoints.push({ line: entity.name, screen: at, position: middle });
      }
    }
  }
  const points: ScreenSketchPoint[] = [];
  for (const point of paint.sketch.points) {
    const at = project(point.position);
    if (!at || (point.name === origin && !paint.originShown)) {
      continue;
    }
    if (previewed.has(point.name)) {
      drawPoint(context, at, SKETCH_COLORS.preview);
      continue;
    }
    points.push({ name: point.name, screen: at, position: point.position });
    if (point.name === origin) {
      continue;
    }
    const emphasized = paint.selection.has(point.name) || paint.preview.picked.includes(point.name);
    const color = hovered.has(point.name)
      ? SKETCH_COLORS.hover
      : emphasized
        ? SKETCH_COLORS.selected
        : point.derivation !== null
          ? SKETCH_COLORS.derived
          : point.defined
            ? SKETCH_COLORS.full
            : SKETCH_COLORS.under;
    drawPoint(context, at, color);
  }
  const screenOf = anchorOnScreen(points, curves);
  const labels: ScreenLabel[] = [];
  const moved = paint.preview.movedLabel;
  for (const constraint of paint.sketch.constraints) {
    if (previewed.has(constraint.name)) {
      continue;
    }
    const { dimension } = constraint;
    if (dimension && isDimension(constraint.constraint)) {
      const lit = hovered.has(constraint.name);
      const selected = paint.selection.has(constraint.name);
      const label: SketchPosition | null =
        moved?.constraint === constraint.name
          ? moved.label
          : dimension.label && vec3.add(dimension.anchor, dimension.label);
      const box = paintDimension(context, project, overlay.pixel, {
        dimension,
        text: paint.labels.dimension(constraint.constraint),
        label,
        color: lit ? DIMENSION_COLORS.hover : selected ? DIMENSION_COLORS.selected : DIMENSION_COLORS.normal,
        selected,
        outlined: lit || selected,
        opposite: constraint.constraint.type === 'angle',
        facing: paint.facing,
      });
      if (box) {
        labels.push({ constraint: constraint.name, box });
      }
      continue;
    }
    const at = screenOf(constraint.constraint);
    if (!at) {
      continue;
    }
    // Labels near one spot (e.g. of several constraints on one entity) line up instead of covering each other or a
    // dimension.
    const placed = labels.map((label) => label.box);
    const ink = hovered.has(constraint.name)
      ? SKETCH_COLORS.hover
      : paint.selection.has(constraint.name)
        ? SKETCH_COLORS.selected
        : SKETCH_COLORS.label;
    if (isDimension(constraint.constraint)) {
      const text = paint.labels.dimension(constraint.constraint);
      labels.push({ constraint: constraint.name, box: drawLabel(context, text, at, ink, placed) });
      continue;
    }
    const symbol = constraintSymbol(constraint.constraint);
    if (symbol !== null) {
      const box = freeBox(at, BADGE_SIZE, BADGE_SIZE, LABEL_GAP, placed);
      drawBadge(context, symbol, box, { ink, paper: SKETCH_COLORS.labelBackground });
      labels.push({ constraint: constraint.name, box });
    }
  }
  drawPreview(context, paint.preview, project);
  if (paint.workPlane) {
    drawWorkPlane(context, paint.workPlane, paint.labels, project, overlay.pixel);
  }
  if (paint.snap) {
    drawSnap(context, paint.snap, project);
  }
  const placing = paint.preview.dimension;
  if (placing && isDimension(placing.candidate.constraint)) {
    paintDimension(context, project, overlay.pixel, {
      dimension: placing.candidate.dimension,
      text: paint.labels.dimension(placing.candidate.constraint),
      label: placing.label,
      color: DIMENSION_COLORS.preview,
      selected: false,
      outlined: true,
      opposite: placing.candidate.constraint.type === 'angle',
      facing: paint.facing,
    });
  }
  context.restore();
  const snapPoints: ScreenSnapPoint[] = [];
  // A point is found where it is seen, which for the middle of a curve off the plane is not where it snaps to.
  for (const { position, seen, kind } of paint.snapPoints) {
    const screen = project(seen);
    if (screen) {
      snapPoints.push({ offered: kind, screen, position });
    }
  }
  return { points, curves, midpoints, snapPoints, labels, origin: originMark };
}

type Project = (position: SketchPosition) => ScreenPoint | null;

/**
 * The names the hover emphasizes: the hovered object, and for a constraint of the sketch also the objects it
 * constrains; none without a hover.
 *
 * # Cost
 * O(constraints) to find a hovered constraint.
 */
export function hoveredNames(sketch: Revived<SketchView>, hover: NameId | null): ReadonlySet<NameId> {
  if (hover === null) {
    return new Set();
  }
  const constraint = sketch.constraints.find((candidate) => candidate.name === hover);
  return new Set([hover, ...(constraint ? constrainedNames(constraint.constraint) : [])]);
}

/** The axes of a sketch's origin: its x and y axes. */
const SKETCH_AXES: readonly SketchPosition[] = [
  [1, 0, 0],
  [0, 1, 0],
];

/**
 * Draws the sketch's origin in `color`: its x and y axes from (0, 0), as the viewer draws the origin of the world, and
 * returns its mark on the screen.
 */
function drawOrigin(overlay: OverlayContext, project: Project, name: NameId, color: string): ScreenOrigin | null {
  const mark = paintOriginAxes(overlay.context, overlay.pixel, (point) => project(point), SKETCH_AXES, color);
  return mark && { name, screen: mark.origin, ends: mark.ends };
}

function drawRegions(context: CanvasRenderingContext2D, sketch: Revived<SketchView>, project: Project): void {
  context.fillStyle = SKETCH_COLORS.region;
  for (const region of sketch.regions) {
    const { positions, triangles } = region;
    context.beginPath();
    for (let i = 0; i + 2 < triangles.length; i += 3) {
      const corners = [triangles[i], triangles[i + 1], triangles[i + 2]].map((index) =>
        index === undefined
          ? null
          : project([positions[3 * index] ?? 0, positions[3 * index + 1] ?? 0, positions[3 * index + 2] ?? 0]),
      );
      const [a, b, c] = corners;
      if (!a || !b || !c) {
        continue;
      }
      context.moveTo(a.x, a.y);
      context.lineTo(b.x, b.y);
      context.lineTo(c.x, c.y);
      context.closePath();
    }
    context.fill();
  }
}

/**
 * The screen points of an entity's polylines (three floats per point, in the sketch's coordinates), one after the other
 * with a break (none) between them: a text has one per contour.
 */
/** The polylines of an entity one after the other with a break (none) between them, on the screen and in the sketch. */
function polylineOf(
  entity: Revived<SketchEntityView>,
  project: Project,
): { readonly screen: ScreenCurve['screen']; readonly positions: readonly (SketchPosition | null)[] } {
  const screen: (ScreenPoint | null)[] = [];
  const positions: (SketchPosition | null)[] = [];
  for (const polyline of entity.polylines) {
    if (screen.length > 0) {
      screen.push(null);
      positions.push(null);
    }
    for (let i = 0; i + 2 < polyline.length; i += 3) {
      const position: SketchPosition = [polyline[i] ?? 0, polyline[i + 1] ?? 0, polyline[i + 2] ?? 0];
      screen.push(project(position));
      positions.push(position);
    }
  }
  return { screen, positions };
}

/** Draws a point as a small square. */
function drawPoint(context: CanvasRenderingContext2D, at: ScreenPoint, color: string): void {
  context.fillStyle = color;
  context.fillRect(at.x - POINT_SIZE / 2, at.y - POINT_SIZE / 2, POINT_SIZE, POINT_SIZE);
}

function stroke(
  context: CanvasRenderingContext2D,
  screen: readonly (ScreenPoint | null)[],
  color: string,
  width: number,
  dashed: boolean,
): void {
  context.strokeStyle = color;
  context.lineWidth = width;
  context.setLineDash(dashed ? DASH : []);
  strokeScreenPath(context, screen);
  context.setLineDash([]);
}

/** Where the label of a constraint goes: beside the average of the objects it constrains. */
function anchorOnScreen(points: readonly ScreenSketchPoint[], curves: readonly ScreenCurve[]) {
  const pointAt = new Map(points.map((point) => [point.name, point.screen]));
  const curveAt = new Map(
    curves.map((curve) => [curve.name, curve.screen[Math.floor(curve.screen.length / 2)] ?? null]),
  );
  return (constraint: ViewConstraint): ScreenPoint | null => {
    const spots = constrainedNames(constraint)
      .map((name) => pointAt.get(name) ?? curveAt.get(name) ?? null)
      .filter((spot): spot is ScreenPoint => spot !== null);
    if (spots.length === 0) {
      return null;
    }
    const x = spots.reduce((sum, spot) => sum + spot.x, 0) / spots.length;
    const y = spots.reduce((sum, spot) => sum + spot.y, 0) / spots.length;
    return { x: x + LABEL_OFFSET, y: y - LABEL_OFFSET };
  };
}

/**
 * Draws a label centred on a screen point, or moved right beside the placed boxes it would cover (see `freeBox`), and
 * returns its box.
 */
function drawLabel(
  context: CanvasRenderingContext2D,
  text: string,
  at: ScreenPoint,
  color: string,
  placed: readonly ScreenBox[],
): ScreenBox {
  context.font = LABEL_FONT;
  const width = context.measureText(text).width + 2 * LABEL_PADDING;
  const box = freeBox(at, width, LABEL_HEIGHT, LABEL_GAP, placed);
  context.fillStyle = SKETCH_COLORS.labelBackground;
  context.fillRect(box.left, box.top, width, LABEL_HEIGHT);
  context.fillStyle = color;
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  context.fillText(text, (box.left + box.right) / 2, (box.top + box.bottom) / 2);
  return box;
}

function drawPreview(context: CanvasRenderingContext2D, preview: ToolPreview, project: Project) {
  for (const segment of preview.segments) {
    stroke(context, segment.map(project), SKETCH_COLORS.preview, CURVE_WIDTH, true);
  }
  for (const at of preview.points.map(project).filter((point): point is ScreenPoint => point !== null)) {
    drawPoint(context, at, SKETCH_COLORS.preview);
  }
}

/** Draws the lines of the grid in a part of the plane, or nothing where there would be too many to tell apart. */
function drawGrid(overlay: OverlayContext, bounds: PlaneBounds, project: Project): void {
  const step = gridStep(overlay.pixel);
  const xs = gridLines(bounds.minX, bounds.maxX, step);
  const ys = gridLines(bounds.minY, bounds.maxY, step);
  if (!xs || !ys) {
    return;
  }
  for (const x of xs) {
    stroke(
      overlay.context,
      [project([x, bounds.minY, 0]), project([x, bounds.maxY, 0])],
      SKETCH_COLORS.grid,
      GRID_WIDTH,
      false,
    );
  }
  for (const y of ys) {
    stroke(
      overlay.context,
      [project([bounds.minX, y, 0]), project([bounds.maxX, y, 0])],
      SKETCH_COLORS.grid,
      GRID_WIDTH,
      false,
    );
  }
}

/** Traces the mark of what the pointer snapped to around a screen point. */
function traceSnapMark(context: CanvasRenderingContext2D, target: SnapTarget, { x, y }: ScreenPoint): void {
  const r = SNAP_MARK_RADIUS;
  const polygon = (corners: readonly (readonly [number, number])[]) => {
    corners.forEach(([dx, dy], i) => (i === 0 ? context.moveTo(x + dx, y + dy) : context.lineTo(x + dx, y + dy)));
    context.closePath();
  };
  const circle = (radius: number) => {
    context.moveTo(x + radius, y);
    context.arc(x, y, radius, 0, 2 * Math.PI);
  };
  const triangle = () =>
    polygon([
      [0, -r],
      [r, r],
      [-r, r],
    ]);
  const kind = target.kind === 'offered' ? target.offered.type : target.kind;
  switch (kind) {
    case 'point':
      polygon([
        [-r, -r],
        [r, -r],
        [r, r],
        [-r, r],
      ]);
      break;
    case 'midpoint':
    case 'arcMiddle':
      triangle();
      break;
    case 'curve':
      circle(r / 2);
      break;
    case 'intersection':
      context.moveTo(x - r, y - r);
      context.lineTo(x + r, y + r);
      context.moveTo(x + r, y - r);
      context.lineTo(x - r, y + r);
      break;
    case 'quadrant':
      polygon([
        [0, -r],
        [r, 0],
        [0, r],
        [-r, 0],
      ]);
      break;
    case 'tangent':
      circle(r);
      context.moveTo(x - r, y - r);
      context.lineTo(x + r, y - r);
      break;
    case 'foot':
      context.moveTo(x - r, y + r);
      context.lineTo(x + r, y + r);
      context.moveTo(x, y + r);
      context.lineTo(x, y - r);
      break;
    case 'center':
      circle(r);
      context.moveTo(x - r / 2, y);
      context.lineTo(x + r / 2, y);
      context.moveTo(x, y - r / 2);
      context.lineTo(x, y + r / 2);
      break;
    case 'free':
      break;
  }
}

/** Draws the work plane at the pointer: a square in it of [`WORK_PLANE_MARK_PX`] on the screen, and its name. */
function drawWorkPlane(
  context: CanvasRenderingContext2D,
  { plane, at }: WorkPlaneMark,
  labels: SketchLabels,
  project: Project,
  pixel: number,
): void {
  const half = (WORK_PLANE_MARK_PX * pixel) / 2;
  const corners = [
    [-1, -1],
    [1, -1],
    [1, 1],
    [-1, 1],
    [-1, -1],
  ].map(([u = 0, v = 0]) => project(inPlane(workPlaneAt(plane, at), [u * half, v * half])));
  stroke(context, corners, SKETCH_COLORS.inference, SNAP_MARK_WIDTH, false);
  const corner = corners[2];
  if (corner) {
    context.font = LABEL_FONT;
    context.fillStyle = SKETCH_COLORS.inference;
    context.fillText(labels.workPlane(plane), corner.x + LABEL_GAP, corner.y - LABEL_GAP);
  }
}

/** Draws what the pointer snapped to: its mark, the dashed guides it lies on, and the badges of what it implies. */
function drawSnap(context: CanvasRenderingContext2D, snap: Snap, project: Project): void {
  const at = project(snap.position);
  if (!at) {
    return;
  }
  for (const from of snap.guideOrigins) {
    stroke(context, [project(from), at], SKETCH_COLORS.inference, SNAP_MARK_WIDTH, true);
  }
  context.strokeStyle = SKETCH_COLORS.inference;
  context.lineWidth = SNAP_MARK_WIDTH;
  context.beginPath();
  traceSnapMark(context, snap.target, at);
  context.stroke();
  const symbols = [
    ...(snap.inference ? [inferenceSymbol(snap.inference.kind)] : []),
    ...snap.alignments.map(({ axis }) => inferenceSymbol(axis)),
    ...snap.paths.map(({ straight }) => inferenceSymbol(straight ? 'collinear' : 'tangent')),
  ];
  // The badges in a row beside the pointer, each moved past the one before.
  const placed: ScreenBox[] = [];
  const beside = { x: at.x + LABEL_OFFSET, y: at.y + LABEL_OFFSET };
  for (const symbol of symbols) {
    const box = freeBox(beside, BADGE_SIZE, BADGE_SIZE, LABEL_GAP, placed);
    drawBadge(context, symbol, box, { ink: SKETCH_COLORS.inference, paper: SKETCH_COLORS.labelBackground });
    placed.push(box);
  }
}
