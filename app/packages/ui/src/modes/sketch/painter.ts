// Draws the open sketch on the viewer's overlay: regions, the sketch's origin with its axes, entities, points, the labels
// of constraints and dimensions, and the preview of the active tool. Drawing projects everything onto the screen, so the painter records the
// projected sketch as the screen index that hit tests and snapping use.
import type { FrameView, NameId, Revived, SketchEntityView, SketchView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { ORIGIN_AXIS_PIXELS, ORIGIN_COLOR, originAxisEnd, paintOriginMark } from '@purrametric/viewer';
import type { OverlayContext, ScreenPoint } from '@purrametric/viewer/api';

import { DIMENSION_COLORS, paintDimension } from './dimension-painter';
import { isDimension, type ValueConstraint } from './dimensions';
import type { ViewConstraint } from './sketch-model';
import type {
  ScreenCurve,
  ScreenIndex,
  ScreenLabel,
  ScreenMidpoint,
  ScreenOrigin,
  ScreenSketchPoint,
} from './screen-index';
import type { Inference } from './snap';
import type { PreviewArc, ToolPreview } from './tools';

/**
 * Colours of the sketch, as in common sketchers: blue is under-defined, black fully defined, red in conflict, purple
 * taken from the model (it follows the model and is defined by it).
 */
export const SKETCH_COLORS = {
  under: '#1d5fd1',
  full: '#111418',
  derived: '#8a3fd1',
  conflict: '#d1242f',
  hover: '#ff8a00',
  selected: '#00a2ff',
  preview: '#1d5fd1',
  inference: '#e0a100',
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

/** How far in pixels a label sits beside what it labels, so that it does not hide the curve. */
export const LABEL_OFFSET = 12;

/** Segments of a full circle when an arc is previewed; at 64 a circle of a few hundred pixels looks round. */
export const ARC_STEPS_PER_TURN = 64;

/** The texts the painter writes, from the translations. */
export interface SketchLabels {
  /** The symbol of a geometric constraint, or none to draw no label. */
  glyph(constraint: ViewConstraint): string | null;
  /** The text of a dimension with its value and unit. */
  dimension(constraint: ValueConstraint): string;
  /** The symbol of an alignment with the anchor. */
  inference(kind: Inference): string;
}

/** What to draw. */
export interface SketchPaint {
  readonly sketch: Revived<SketchView>;
  readonly frame: Revived<FrameView>;
  readonly selection: ReadonlySet<NameId>;
  readonly hover: NameId | null;
  readonly preview: ToolPreview;
  readonly labels: SketchLabels;
  /**
   * Whether the sketch's origin is drawn (its x and y axes from (0, 0), in the colours of hover and selection when
   * it is hovered or selected) and can be hit and snapped to; hidden, it is neither.
   */
  readonly originShown: boolean;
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
  const conflicting = new Set(paint.sketch.conflicting);
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  drawRegions(context, paint.sketch, project);
  const origin = paint.sketch.origin;
  let originMark: ScreenOrigin | null = null;
  if (paint.originShown) {
    const emphasized = paint.selection.has(origin) || paint.preview.picked.includes(origin);
    originMark = drawOrigin(
      overlay,
      project,
      origin,
      origin === paint.hover ? SKETCH_COLORS.hover : emphasized ? SKETCH_COLORS.selected : ORIGIN_COLOR,
    );
  }
  const curves: ScreenCurve[] = [];
  const midpoints: ScreenMidpoint[] = [];
  const positions = new Map(paint.sketch.points.map((point) => [point.name, point.position]));
  for (const entity of paint.sketch.entities) {
    if (entity.geometry.type === 'point') {
      continue;
    }
    const screen = polylineOnScreen(entity, project);
    curves.push({ name: entity.name, screen });
    const emphasized = paint.selection.has(entity.name) || paint.preview.picked.includes(entity.name);
    const color =
      entity.name === paint.hover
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
      emphasized || entity.name === paint.hover ? EMPHASIS_WIDTH : CURVE_WIDTH,
      entity.construction,
    );
    if (entity.geometry.type === 'line') {
      const start = positions.get(entity.geometry.start);
      const end = positions.get(entity.geometry.end);
      const middle: SketchPosition | null = start && end ? [(start[0] + end[0]) / 2, (start[1] + end[1]) / 2, 0] : null;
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
    points.push({ name: point.name, screen: at, position: point.position });
    if (point.name === origin) {
      continue;
    }
    const emphasized = paint.selection.has(point.name) || paint.preview.picked.includes(point.name);
    const color =
      point.name === paint.hover
        ? SKETCH_COLORS.hover
        : emphasized
          ? SKETCH_COLORS.selected
          : point.derivation !== null
            ? SKETCH_COLORS.derived
            : point.defined
              ? SKETCH_COLORS.full
              : SKETCH_COLORS.under;
    context.fillStyle = color;
    context.fillRect(at.x - POINT_SIZE / 2, at.y - POINT_SIZE / 2, POINT_SIZE, POINT_SIZE);
  }
  const screenOf = anchorOnScreen(points, curves);
  const labels: ScreenLabel[] = [];
  const moved = paint.preview.movedLabel;
  for (const constraint of paint.sketch.constraints) {
    const { dimension } = constraint;
    if (dimension && isDimension(constraint.constraint)) {
      const hovered = constraint.name === paint.hover;
      const selected = paint.selection.has(constraint.name);
      const label: SketchPosition | null =
        moved?.constraint === constraint.name
          ? moved.label
          : dimension.label && [dimension.anchor[0] + dimension.label[0], dimension.anchor[1] + dimension.label[1], 0];
      const box = paintDimension(context, project, overlay.pixel, {
        dimension,
        text: paint.labels.dimension(constraint.constraint),
        label,
        color: conflicting.has(constraint.name)
          ? DIMENSION_COLORS.conflict
          : hovered
            ? DIMENSION_COLORS.hover
            : selected
              ? DIMENSION_COLORS.selected
              : DIMENSION_COLORS.normal,
        selected,
        outlined: hovered || selected,
        opposite: constraint.constraint.type === 'angle',
      });
      if (box) {
        labels.push({ constraint: constraint.name, box });
      }
      continue;
    }
    const text = isDimension(constraint.constraint)
      ? paint.labels.dimension(constraint.constraint)
      : paint.labels.glyph(constraint.constraint);
    const at = text === null ? null : screenOf(constraint.constraint);
    if (text === null || !at) {
      continue;
    }
    const color = conflicting.has(constraint.name)
      ? SKETCH_COLORS.conflict
      : paint.selection.has(constraint.name) || constraint.name === paint.hover
        ? SKETCH_COLORS.selected
        : SKETCH_COLORS.label;
    labels.push({ constraint: constraint.name, box: drawLabel(context, text, at, color) });
  }
  drawPreview(context, paint.preview, project, paint.labels);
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
    });
  }
  context.restore();
  return { points, curves, midpoints, labels, origin: originMark };
}

type Project = (position: SketchPosition) => ScreenPoint | null;

/**
 * Draws the sketch's origin in `color`: its x and y axes from (0, 0), as the viewer draws the origin of the world, and
 * returns its mark on the screen.
 */
function drawOrigin(overlay: OverlayContext, project: Project, name: NameId, color: string): ScreenOrigin | null {
  const origin = project([0, 0, 0]);
  if (!origin) {
    return null;
  }
  const length = ORIGIN_AXIS_PIXELS * overlay.pixel;
  const ends = [project([length, 0, 0]), project([0, length, 0])]
    .map((end) => (end === null ? null : originAxisEnd(origin, end)))
    .filter((end): end is ScreenPoint => end !== null);
  paintOriginMark(overlay.context, origin, ends, color);
  return { name, screen: origin, ends };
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

/** The screen points of an entity's polyline (three floats per point, in the sketch's coordinates). */
function polylineOnScreen(entity: Revived<SketchEntityView>, project: Project): ScreenPoint[] {
  const { polyline } = entity;
  const screen: ScreenPoint[] = [];
  for (let i = 0; i + 2 < polyline.length; i += 3) {
    const at = project([polyline[i] ?? 0, polyline[i + 1] ?? 0, polyline[i + 2] ?? 0]);
    if (at) {
      screen.push(at);
    }
  }
  return screen;
}

function stroke(
  context: CanvasRenderingContext2D,
  screen: readonly ScreenPoint[],
  color: string,
  width: number,
  dashed: boolean,
): void {
  const [first, ...rest] = screen;
  if (!first) {
    return;
  }
  context.strokeStyle = color;
  context.lineWidth = width;
  context.setLineDash(dashed ? DASH : []);
  context.beginPath();
  context.moveTo(first.x, first.y);
  for (const point of rest) {
    context.lineTo(point.x, point.y);
  }
  context.stroke();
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

/** The names a constraint refers to: every field except its kind and its value. */
function constrainedNames(constraint: ViewConstraint): readonly NameId[] {
  return Object.entries(constraint)
    .filter(([key, value]) => key !== 'type' && key !== 'value' && typeof value === 'number')
    .map(([, value]) => Number(value));
}

/** Draws a label centred on a screen point and returns its box. */
function drawLabel(context: CanvasRenderingContext2D, text: string, at: ScreenPoint, color: string) {
  context.font = LABEL_FONT;
  const width = context.measureText(text).width + 2 * LABEL_PADDING;
  const box = {
    left: at.x - width / 2,
    top: at.y - LABEL_HEIGHT / 2,
    right: at.x + width / 2,
    bottom: at.y + LABEL_HEIGHT / 2,
  };
  context.fillStyle = SKETCH_COLORS.labelBackground;
  context.fillRect(box.left, box.top, width, LABEL_HEIGHT);
  context.fillStyle = color;
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  context.fillText(text, at.x, at.y);
  return box;
}

/** Positions along a previewed arc. */
function arcPositions(arc: PreviewArc): SketchPosition[] {
  const steps = Math.max(1, Math.ceil((Math.abs(arc.sweep) / (2 * Math.PI)) * ARC_STEPS_PER_TURN));
  const positions: SketchPosition[] = [];
  for (let i = 0; i <= steps; i++) {
    const angle = arc.from + (arc.sweep * i) / steps;
    positions.push([arc.center[0] + arc.radius * Math.cos(angle), arc.center[1] + arc.radius * Math.sin(angle), 0]);
  }
  return positions;
}

function drawPreview(context: CanvasRenderingContext2D, preview: ToolPreview, project: Project, labels: SketchLabels) {
  const onScreen = (positions: readonly SketchPosition[]) =>
    positions.map(project).filter((point): point is ScreenPoint => point !== null);
  for (const [a, b] of preview.segments) {
    stroke(context, onScreen([a, b]), SKETCH_COLORS.preview, CURVE_WIDTH, true);
  }
  for (const arc of preview.arcs) {
    stroke(context, onScreen(arcPositions(arc)), SKETCH_COLORS.preview, CURVE_WIDTH, true);
  }
  context.fillStyle = SKETCH_COLORS.preview;
  for (const at of onScreen(preview.points)) {
    context.fillRect(at.x - POINT_SIZE / 2, at.y - POINT_SIZE / 2, POINT_SIZE, POINT_SIZE);
  }
  const inference = preview.inference;
  const at = inference && project(inference.at);
  if (inference && at) {
    drawLabel(
      context,
      labels.inference(inference.kind),
      { x: at.x + LABEL_OFFSET, y: at.y + LABEL_OFFSET },
      SKETCH_COLORS.inference,
    );
  }
}
