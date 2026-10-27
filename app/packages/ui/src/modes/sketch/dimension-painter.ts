// Draws a dimension of the sketch as the kernel measured it: extension lines, the dimension line with an arrow at each
// end and its text in a box at the label, a radius or diameter with its leader, an angle as an arc between its rays.
// The layout is made in the sketch's coordinates from the points the kernel sent, with gaps and offsets of a size on
// the screen (`pixel` per CSS pixel), and then projected, so that it holds in any view; arrows and text are drawn in
// pixels.
import type { DimensionView, Revived } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { emphasisCssColor, fillArrowHead } from '@purrametric/viewer/api';
import type { ScreenPoint } from '@purrametric/viewer/api';

import type { ScreenBox } from './screen-index';

/**
 * The colours of dimensions: dark when plain, blue while placed, and when hovered, selected or in conflict the colours
 * of emphasis of the 3D view, as the geometry.
 */
export const DIMENSION_COLORS = {
  normal: '#1a1a1a',
  preview: '#1d5fd1',
  hover: emphasisCssColor('hover'),
  selected: emphasisCssColor('selected'),
  conflict: emphasisCssColor('error'),
} as const;

/** The width of the lines of a dimension, in CSS pixels: thinner than the geometry, which they must not hide. */
export const DIMENSION_LINE_WIDTH = 1;

/** How far an extension line reaches past the dimension line, in CSS pixels. */
export const EXTENSION_OVERSHOOT_PX = 3;

/** The font of a dimension's text. */
export const DIMENSION_FONT = '600 12px "Segoe UI", system-ui, sans-serif';

/** The space left and right of the text in its box, in CSS pixels. */
export const DIMENSION_BOX_PADDING = 5;

/** The height of the box of a dimension's text, in CSS pixels: the font and some air. */
export const DIMENSION_BOX_HEIGHT = 18;

/** How far the text sits below the middle of its box, in CSS pixels: the font's ascent outweighs its descent. */
export const DIMENSION_TEXT_DROP = 0.5;

/** The fill of the box of a dimension's text: nearly opaque, so the text reads over the geometry. */
export const DIMENSION_BOX_FILL = 'rgba(255, 255, 255, 0.88)';

/** The fill of the box of a selected dimension. */
export const DIMENSION_BOX_FILL_SELECTED = 'rgba(220, 240, 255, 0.95)';

/** The border of the box of a dimension that is neither hovered nor selected. */
export const DIMENSION_BOX_BORDER = 'rgba(0, 0, 0, 0.15)';

/** How far a label the user has not placed sits from what it dimensions, in CSS pixels. */
export const DEFAULT_LABEL_PX = 24;

/** The segments of the arc of an angle per full turn: smooth for arcs of a few hundred pixels. */
export const ANGLE_ARC_STEPS_PER_TURN = 64;

/** How far the rays of an angle reach beyond its arc, as a share of the arc's radius. */
export const ANGLE_RAY_REACH = 1.05;

/** A dimension to draw: as the kernel measured it, its text, where its label is, and how it looks. */
export interface DimensionPaint {
  readonly dimension: Revived<DimensionView>;
  readonly text: string;
  /** Where the label is, in the sketch's coordinates; none for a label not placed, drawn beside the dimension. */
  readonly label: SketchPosition | null;
  readonly color: string;
  /** Whether it is selected: a tinted box. */
  readonly selected: boolean;
  /** Whether its box is outlined in its colour (hovered or selected). */
  readonly outlined: boolean;
  /** Whether an angle may be drawn in the sector opposite the measured one (an angle between lines, not of an arc). */
  readonly opposite: boolean;
}

type Project = (position: SketchPosition) => ScreenPoint | null;
type Planar = readonly [number, number];

const add = (a: Planar, b: Planar): Planar => [a[0] + b[0], a[1] + b[1]];
const sub = (a: Planar, b: Planar): Planar => [a[0] - b[0], a[1] - b[1]];
const scale = (a: Planar, s: number): Planar => [a[0] * s, a[1] * s];
const dot = (a: Planar, b: Planar) => a[0] * b[0] + a[1] * b[1];
const cross = (a: Planar, b: Planar) => a[0] * b[1] - a[1] * b[0];
const norm = (a: Planar) => Math.hypot(a[0], a[1]);
const unit = (a: Planar, fallback: Planar): Planar => (norm(a) === 0 ? fallback : scale(a, 1 / norm(a)));
const rotate = (a: Planar, angle: number): Planar => [
  a[0] * Math.cos(angle) - a[1] * Math.sin(angle),
  a[0] * Math.sin(angle) + a[1] * Math.cos(angle),
];
const at = (p: Planar): SketchPosition => [p[0], p[1], 0];
const X: Planar = [1, 0];

/**
 * Draws a dimension and returns the box of its text, for hit tests; none if its label lies behind the camera.
 *
 * # Preconditions
 * `pixel` is the size of a CSS pixel in the sketch's coordinates.
 */
export function paintDimension(
  context: CanvasRenderingContext2D,
  project: Project,
  pixel: number,
  paint: DimensionPaint,
): ScreenBox | null {
  context.save();
  context.strokeStyle = paint.color;
  context.fillStyle = paint.color;
  context.lineWidth = DIMENSION_LINE_WIDTH;
  context.lineCap = 'round';
  context.lineJoin = 'round';
  const label = layout(context, project, pixel, paint);
  context.restore();
  const screen = project(at(label));
  return screen && drawText(context, screen, paint);
}

/** Draws the lines and arrows of a dimension and returns where its label is, in the sketch's coordinates. */
function layout(context: CanvasRenderingContext2D, project: Project, pixel: number, paint: DimensionPaint): Planar {
  const { geometry } = paint.dimension;
  const given: Planar | null = paint.label && [paint.label[0], paint.label[1]];
  const line = (from: Planar, to: Planar) => strokeLine(context, project, from, to);
  const arrow = (from: Planar, tip: Planar) => {
    const [f, t] = [project(at(from)), project(at(tip))];
    if (f && t) {
      fillArrowHead(context, f, t);
    }
  };
  switch (geometry.type) {
    case 'linear': {
      const [a, b] = [geometry.a, geometry.b];
      const u = geometry.axis ?? unit(sub(b, a), X);
      const n: Planar = [-u[1], u[0]];
      const label = given ?? add(scale(add(a, b), 0.5), scale(n, DEFAULT_LABEL_PX * pixel));
      const da = add(a, scale(n, dot(sub(label, a), n)));
      const db = add(b, scale(n, dot(sub(label, b), n)));
      for (const [foot, end] of [
        [a, da],
        [b, db],
      ] as const) {
        const reach = dot(sub(end, foot), n);
        if (reach !== 0) {
          line(foot, add(end, scale(n, Math.sign(reach) * EXTENSION_OVERSHOOT_PX * pixel)));
        }
      }
      // The dimension line, reaching to the label where it lies beyond an end.
      const t = dot(sub(label, da), u);
      const span = dot(sub(db, da), u);
      line(add(da, scale(u, Math.min(0, span, t))), add(da, scale(u, Math.max(0, span, t))));
      if (span !== 0) {
        arrow(db, da);
        arrow(da, db);
      }
      return label;
    }
    case 'radial': {
      const { center, radius, diameter } = geometry;
      const label = given ?? add(center, scale(rotate(X, Math.PI / 4), radius + DEFAULT_LABEL_PX * pixel));
      const d = unit(sub(label, center), X);
      const rim = add(center, scale(d, radius));
      const outside = norm(sub(label, center)) > radius;
      if (diameter) {
        const opposite = sub(center, scale(d, radius));
        line(opposite, outside ? label : rim);
        arrow(center, rim);
        arrow(center, opposite);
      } else {
        line(center, outside ? label : rim);
        arrow(center, rim);
      }
      return label;
    }
    case 'angular': {
      const { vertex, sweep } = geometry;
      const middle = rotate(geometry.from, sweep / 2);
      const label = given ?? add(vertex, scale(middle, 2 * DEFAULT_LABEL_PX * pixel));
      const w = sub(label, vertex);
      const turned = Math.atan2(cross(geometry.from, w), dot(geometry.from, w));
      const inMeasured = sweep >= 0 ? turned >= 0 && turned <= sweep : turned <= 0 && turned >= sweep;
      const from = paint.opposite && !inMeasured ? scale(geometry.from, -1) : geometry.from;
      const radius = Math.max(norm(w), DEFAULT_LABEL_PX * pixel);
      const steps = Math.max(2, Math.ceil((Math.abs(sweep) / (2 * Math.PI)) * ANGLE_ARC_STEPS_PER_TURN));
      const arc = Array.from({ length: steps + 1 }, (_, i) =>
        add(vertex, scale(rotate(from, (sweep * i) / steps), radius)),
      );
      strokePolyline(context, project, arc);
      line(vertex, add(vertex, scale(from, radius * ANGLE_RAY_REACH)));
      line(vertex, add(vertex, scale(rotate(from, sweep), radius * ANGLE_RAY_REACH)));
      const [first, second] = [arc[0], arc[1]];
      const [last, beforeLast] = [arc[steps], arc[steps - 1]];
      if (first && second && last && beforeLast) {
        arrow(second, first);
        arrow(beforeLast, last);
      }
      return label;
    }
  }
}

function strokeLine(context: CanvasRenderingContext2D, project: Project, from: Planar, to: Planar): void {
  strokePolyline(context, project, [from, to]);
}

function strokePolyline(context: CanvasRenderingContext2D, project: Project, points: readonly Planar[]): void {
  const screen = points.map((p) => project(at(p))).filter((s): s is ScreenPoint => s !== null);
  const [first, ...rest] = screen;
  if (!first) {
    return;
  }
  context.beginPath();
  context.moveTo(first.x, first.y);
  for (const point of rest) {
    context.lineTo(point.x, point.y);
  }
  context.stroke();
}

/** Draws the text of a dimension in its box at the label and returns the box. */
function drawText(context: CanvasRenderingContext2D, center: ScreenPoint, paint: DimensionPaint): ScreenBox {
  context.save();
  context.font = DIMENSION_FONT;
  const width = context.measureText(paint.text).width + 2 * DIMENSION_BOX_PADDING;
  const box: ScreenBox = {
    left: center.x - width / 2,
    top: center.y - DIMENSION_BOX_HEIGHT / 2,
    right: center.x + width / 2,
    bottom: center.y + DIMENSION_BOX_HEIGHT / 2,
  };
  context.fillStyle = paint.selected ? DIMENSION_BOX_FILL_SELECTED : DIMENSION_BOX_FILL;
  context.strokeStyle = paint.outlined ? paint.color : DIMENSION_BOX_BORDER;
  context.lineWidth = DIMENSION_LINE_WIDTH;
  context.fillRect(box.left, box.top, width, DIMENSION_BOX_HEIGHT);
  context.strokeRect(box.left, box.top, width, DIMENSION_BOX_HEIGHT);
  context.fillStyle = paint.color;
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  context.fillText(paint.text, center.x, center.y + DIMENSION_TEXT_DROP);
  context.restore();
  return box;
}
