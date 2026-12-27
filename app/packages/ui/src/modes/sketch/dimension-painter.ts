// Draws a dimension of the sketch as the kernel measured it: extension lines, the dimension line with an arrow at each
// end and its text in a box at the label, a radius or diameter with its leader, an angle as an arc between its rays.
// The layout is made in the sketch's coordinates from the points the kernel sent (in a 3D sketch in the plane of each
// dimension), with gaps and offsets of a size on the screen (`pixel` per CSS pixel), and then projected, so that it
// holds in any view; arrows and text are drawn in pixels.
import type { DimensionView, Revived } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { emphasisCssColor, fillArrowHead, strokeScreenPath, vec3 } from '@purrametric/viewer/api';
import type { OverlayContext, ScreenPoint, Theme } from '@purrametric/viewer/api';

import { paintCasing } from './casing';
import {
  across,
  dimensionPlane,
  inSectorAbout,
  linearDirection,
  linearOffset,
  turnAbout,
  unitOr,
} from './dimension-geometry';
import { sampleArc } from './planar';
import type { SketchDrawing } from './projection';
import type { ScreenBox } from './screen-index';

/** The colours of dimensions, and of the boxes of their texts, in a theme. */
export interface DimensionColors {
  /** A plain dimension. */
  readonly normal: string;
  /** A dimension being placed. */
  readonly preview: string;
  readonly hover: string;
  readonly selected: string;
  /** The fill of the box of a text: nearly opaque, so that the text reads over the geometry. */
  readonly box: string;
  /** The fill of the box of a selected dimension. */
  readonly selectedBox: string;
  /** The border of the box of a dimension that is neither hovered nor selected. */
  readonly boxBorder: string;
}

/**
 * The colours of dimensions by theme: when plain that of a text on the background, blue while placed, and when hovered
 * or selected the colours of emphasis of the 3D view, as the geometry.
 */
export const DIMENSION_COLORS: Readonly<Record<Theme, DimensionColors>> = {
  light: {
    normal: '#1a1a1a',
    preview: '#1d5fd1',
    hover: emphasisCssColor('hover'),
    selected: emphasisCssColor('selected'),
    box: 'rgba(255, 255, 255, 0.88)',
    selectedBox: 'rgba(220, 240, 255, 0.95)',
    boxBorder: 'rgba(0, 0, 0, 0.15)',
  },
  dark: {
    normal: '#e6ebf2',
    preview: '#4a93ff',
    hover: emphasisCssColor('hover'),
    selected: emphasisCssColor('selected'),
    box: 'rgba(30, 36, 45, 0.88)',
    selectedBox: 'rgba(22, 48, 82, 0.95)',
    boxBorder: 'rgba(255, 255, 255, 0.2)',
  },
};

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

/** How far a label the user has not placed sits from what it dimensions, in CSS pixels. */
export const DEFAULT_LABEL_PX = 24;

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
  /**
   * The unit direction towards the viewer in the sketch's coordinates, which the plane of a distance without a label
   * faces (see `linearOffset`): +z in a planar sketch.
   */
  readonly facing: SketchPosition;
}

/**
 * Draws a dimension, its lines on their casing, and returns the box of its text, for hit tests; none if its label lies
 * behind the camera.
 *
 * # Preconditions
 * The pixel of `overlay` is the size of a CSS pixel in the sketch's coordinates.
 */
export function paintDimension(
  overlay: Pick<OverlayContext, 'context' | 'pixel' | 'theme'>,
  drawing: SketchDrawing,
  paint: DimensionPaint,
): ScreenBox | null {
  const { context, pixel } = overlay;
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  paintCasing(overlay, DIMENSION_LINE_WIDTH, () => layout(context, drawing, pixel, paint, true));
  context.strokeStyle = paint.color;
  context.fillStyle = paint.color;
  context.lineWidth = DIMENSION_LINE_WIDTH;
  const label = layout(context, drawing, pixel, paint, false);
  context.restore();
  const screen = drawing.point(label);
  return screen && paintValueLabel(overlay, screen, paint);
}

/**
 * Draws the lines and arrows of a dimension and returns where its label is, in the sketch's coordinates.
 *
 * A distance has its dimension line through the label along its direction, and an extension line from each point to
 * it; without a label the label lies off its middle in the direction of [`linearOffset`]. A radius and an angle lie in
 * the plane across their normal, with the label seen in it along the normal. The arrows are filled, and `outlined` with
 * the line of the context too, as their casing.
 */
function layout(
  context: CanvasRenderingContext2D,
  drawing: SketchDrawing,
  pixel: number,
  paint: DimensionPaint,
  outlined: boolean,
): SketchPosition {
  const { geometry } = paint.dimension;
  const given = paint.label;
  const line = (from: SketchPosition, to: SketchPosition) => strokeScreenPath(context, drawing.path([from, to]));
  const arrow = (from: SketchPosition, tip: SketchPosition) => {
    const [f, t] = [drawing.point(from), drawing.point(tip)];
    if (f && t && fillArrowHead(context, f, t) && outlined) {
      context.stroke();
    }
  };
  switch (geometry.type) {
    case 'linear': {
      const { a, b } = geometry;
      const u = linearDirection(geometry);
      const label =
        given ?? vec3.addScaled(vec3.lerp(a, b, 0.5), linearOffset(geometry, paint.facing), DEFAULT_LABEL_PX * pixel);
      const da = vec3.addScaled(label, u, vec3.dot(vec3.sub(a, label), u));
      const db = vec3.addScaled(label, u, vec3.dot(vec3.sub(b, label), u));
      for (const [foot, end] of [
        [a, da],
        [b, db],
      ] as const) {
        const reach = vec3.sub(end, foot);
        const length = vec3.length(reach);
        if (length !== 0) {
          line(foot, vec3.addScaled(end, reach, (EXTENSION_OVERSHOOT_PX * pixel) / length));
        }
      }
      // The dimension line, reaching to the label where it lies beyond an end.
      const t = vec3.dot(vec3.sub(label, da), u);
      const span = vec3.dot(vec3.sub(db, da), u);
      line(vec3.addScaled(da, u, Math.min(0, span, t)), vec3.addScaled(da, u, Math.max(0, span, t)));
      if (span !== 0) {
        arrow(db, da);
        arrow(da, db);
      }
      return label;
    }
    case 'radial': {
      const { center, radius, diameter, normal } = geometry;
      const start = dimensionPlane(geometry, paint.facing).x;
      const label =
        given ?? vec3.addScaled(center, turnAbout(start, normal, Math.PI / 4), radius + DEFAULT_LABEL_PX * pixel);
      const offset = across(vec3.sub(label, center), normal);
      const d = unitOr(offset, start);
      const rim = vec3.addScaled(center, d, radius);
      const seen = vec3.add(center, offset);
      const outside = vec3.length(offset) > radius;
      if (diameter) {
        const opposite = vec3.addScaled(center, d, -radius);
        line(opposite, outside ? seen : rim);
        arrow(center, rim);
        arrow(center, opposite);
      } else {
        line(center, outside ? seen : rim);
        arrow(center, rim);
      }
      return label;
    }
    case 'angular': {
      const { vertex, sweep, normal } = geometry;
      const middle = turnAbout(geometry.from, normal, sweep / 2);
      const label = given ?? vec3.addScaled(vertex, middle, 2 * DEFAULT_LABEL_PX * pixel);
      const w = across(vec3.sub(label, vertex), normal);
      const inMeasured = inSectorAbout(w, geometry.from, sweep, normal);
      const from = paint.opposite && !inMeasured ? vec3.scale(geometry.from, -1) : geometry.from;
      const radius = Math.max(vec3.length(w), DEFAULT_LABEL_PX * pixel);
      const arc = sampleArc(sweep, (angle) => vec3.addScaled(vertex, turnAbout(from, normal, angle), radius));
      strokeScreenPath(context, drawing.path(arc));
      line(vertex, vec3.addScaled(vertex, from, radius * ANGLE_RAY_REACH));
      line(vertex, vec3.addScaled(vertex, turnAbout(from, normal, sweep), radius * ANGLE_RAY_REACH));
      const [first, second] = [arc[0], arc[1]];
      const [last, beforeLast] = [arc.at(-1), arc.at(-2)];
      if (first && second && last && beforeLast) {
        arrow(second, first);
        arrow(beforeLast, last);
      }
      return label;
    }
  }
}

/**
 * The width of the box of a value's label with `text`, in CSS pixels; its height is `DIMENSION_BOX_HEIGHT`.
 *
 * # Preconditions
 * None.
 */
export function valueLabelWidth(context: CanvasRenderingContext2D, text: string): number {
  context.save();
  context.font = DIMENSION_FONT;
  const width = context.measureText(text).width + 2 * DIMENSION_BOX_PADDING;
  context.restore();
  return width;
}

/** How a value's label looks: its text, its colour, whether its box is tinted as selected and outlined. */
export type ValueLabelPaint = Pick<DimensionPaint, 'text' | 'color' | 'selected' | 'outlined'>;

/**
 * Draws the text of a value in its box centred at `center`, as a dimension's label, and returns the box: the labels of
 * the dimensions of a sketch, and of the lengths and angles of a feature in the 3D view.
 *
 * # Preconditions
 * None.
 */
export function paintValueLabel(
  { context, theme }: Pick<OverlayContext, 'context' | 'theme'>,
  center: ScreenPoint,
  paint: ValueLabelPaint,
): ScreenBox {
  const colors = DIMENSION_COLORS[theme];
  const width = valueLabelWidth(context, paint.text);
  context.save();
  const box: ScreenBox = {
    left: center.x - width / 2,
    top: center.y - DIMENSION_BOX_HEIGHT / 2,
    right: center.x + width / 2,
    bottom: center.y + DIMENSION_BOX_HEIGHT / 2,
  };
  context.fillStyle = paint.selected ? colors.selectedBox : colors.box;
  context.strokeStyle = paint.outlined ? paint.color : colors.boxBorder;
  context.lineWidth = DIMENSION_LINE_WIDTH;
  context.fillRect(box.left, box.top, width, DIMENSION_BOX_HEIGHT);
  context.strokeRect(box.left, box.top, width, DIMENSION_BOX_HEIGHT);
  context.fillStyle = paint.color;
  context.font = DIMENSION_FONT;
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  context.fillText(paint.text, center.x, center.y + DIMENSION_TEXT_DROP);
  context.restore();
  return box;
}
