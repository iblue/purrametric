// Draws the open sketch on the viewer's overlay: regions, the sketch's origin with its axes, entities, points, the
// labels of constraints and dimensions, and the preview of the active tool; for a Surface Sketch also the turns of its
// flat beside the main turn, which the viewer draws as faces, with every curve and point on each. Drawing projects
// everything onto the screen, so the painter records the projected sketch as the screen index that hit tests and
// snapping use.
import type {
  FrameView,
  InstanceIndex,
  LaidFacesView,
  NameId,
  Revived,
  SketchEntityView,
  SketchPointView,
  SketchView,
  SnapPointView,
  SurfaceSketchView,
} from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import {
  emphasisCssColor,
  originCssColor,
  paintOriginAxes,
  regionFillCssColor,
  strokeScreenPath,
  vec3,
} from '@purrametric/viewer/api';
import type { OverlayContext, ScreenPoint, Theme } from '@purrametric/viewer/api';

import { MARK_HOVER_COLOR, markColor, paintKnob, paintRing } from '../knob';
import { BADGE_SIZE, type BadgeColors, constraintSymbol, drawBadge, inferenceSymbol } from './badges';
import { CASING_RIM, paintCasing } from './casing';
import { DIMENSION_COLORS, paintDimension } from './dimension-painter';
import { onTurn, turnsShown } from './flat';
import {
  clipOnScreen,
  insidePolygon,
  planeProjection,
  type Project,
  type SketchDrawing,
  wrappedProjection,
} from './projection';
import { isDimension, type ValueConstraint } from './dimensions';
import { gridLines, gridStep, type PlaneBounds } from './grid';
import {
  constrainedNames,
  isFixed,
  legsOf,
  lookupSketch,
  sharedEnd,
  type SketchLookup,
  type ViewConstraint,
} from './sketch-model';
import { freeBox, middleOfPath } from './screen-index';
import type {
  ScreenBox,
  ScreenCurve,
  ScreenIndex,
  ScreenLabel,
  ScreenMarker,
  ScreenMidpoint,
  ScreenOrigin,
  ScreenSketchPoint,
  ScreenSnapPoint,
} from './screen-index';
import type { Snap, SnapTarget } from './snap';
import { inPlane, type WorkPlane, workPlaneAt } from './space';
import type { ToolPreview } from './tools';
import type { Wrapping } from './wrap';

/** The colours of the sketch in a theme. */
export interface SketchColors {
  /** What is not fully defined yet. */
  readonly under: string;
  /** What is fully defined. */
  readonly full: string;
  /** What is taken from the model. */
  readonly derived: string;
  readonly hover: string;
  readonly selected: string;
  readonly preview: string;
  /** What the pointer snapped to and what that implies. */
  readonly inference: string;
  readonly grid: string;
  readonly region: string;
  readonly label: string;
  readonly labelBackground: string;
  /** The turns of the flat of a Surface Sketch beside the main turn: nearer to the background than the Faces, plain. */
  readonly shadow: string;
  /** The Edges of the main turn of the flat between its Faces and where it ends, and the cut of turns about a point. */
  readonly flatEdge: string;
}

/**
 * The colours of the sketch by theme, as in common sketchers: blue is under-defined, black (white on a dark background)
 * fully defined, purple taken from the model (it follows the model and is defined by it). There is no colour of
 * conflict: the kernel refuses contradicting constraints, so a sketch never has any. Hover and selection take the
 * colours of emphasis of the 3D view, so that an object shows them alike in the sketch and in the model; so do the
 * regions, which the 3D view draws where the sketch lies on Faces that hide what is behind them.
 */
export const SKETCH_COLORS: Readonly<Record<Theme, SketchColors>> = {
  light: {
    under: '#1d5fd1',
    full: '#111418',
    derived: '#8a3fd1',
    hover: emphasisCssColor('hover'),
    selected: emphasisCssColor('selected'),
    preview: '#1d5fd1',
    inference: '#e0a100',
    grid: 'rgba(90, 100, 115, 0.22)',
    region: regionFillCssColor('light'),
    label: '#1a1a1a',
    labelBackground: 'rgba(255, 255, 255, 0.85)',
    shadow: 'rgba(120, 132, 150, 0.16)',
    flatEdge: '#5b6573',
  },
  dark: {
    under: '#4a93ff',
    full: '#eef2f7',
    derived: '#c08bf5',
    hover: emphasisCssColor('hover'),
    selected: emphasisCssColor('selected'),
    preview: '#4a93ff',
    inference: '#f0b429',
    grid: 'rgba(160, 175, 195, 0.2)',
    region: regionFillCssColor('dark'),
    label: '#e6ebf2',
    labelBackground: 'rgba(30, 36, 45, 0.85)',
    shadow: 'rgba(150, 165, 185, 0.16)',
    flatEdge: '#9aa7b8',
  },
};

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

/** Width of the Edges of the flat of a Surface Sketch and of its cut, in CSS pixels: as a curve, so that both are seen. */
export const FLAT_EDGE_WIDTH = 1;

/** The texts the painter writes, from the translations. Symbols are drawings (see `drawBadge`), no text. */
export interface SketchLabels {
  /**
   * The text of a dimension with its value and unit, of the sketch or offered on references; marked with Σ if it
   * follows an expression of variables (`driven`).
   */
  dimension(constraint: Pick<ValueConstraint, 'type' | 'value'>, driven: boolean): string;
  /** The name of a work plane of a 3D sketch. */
  workPlane(plane: WorkPlane): string;
  /** The label of a turn of the flat of a Surface Sketch, e.g. +1. */
  turn(turn: number): string;
}

/** The work plane of a 3D sketch at the pointer, drawn as a small square in it with its name. */
export interface WorkPlaneMark {
  readonly plane: WorkPlane;
  /** Where the pointer is on it, in the sketch's coordinates. */
  readonly at: SketchPosition;
}

/** The side of the square that shows the work plane at the pointer, in CSS pixels: about a badge and a half. */
export const WORK_PLANE_MARK_PX = 24;

/** The marker of an instance of the pattern whose page is open: a knob, or a ring where the instance is skipped. */
export interface InstanceMark {
  readonly index: Revived<InstanceIndex>;
  /** Where it stands, in the sketch's coordinates. */
  readonly position: SketchPosition;
  readonly skipped: boolean;
  /** Whether the pointer is on it. */
  readonly pointed: boolean;
}

/** What to draw. */
export interface SketchPaint {
  readonly sketch: Revived<SketchView>;
  readonly frame: Revived<FrameView>;
  readonly selection: ReadonlySet<NameId>;
  /**
   * The hovered object; a hovered constraint also emphasizes the objects it constrains, as hover does them, and a
   * derivation the objects it made, so that the user sees what it relates or made (from its label in the view or its
   * row in a list).
   */
  readonly hover: NameId | null;
  readonly preview: ToolPreview;
  /** The markers of the instances of the pattern whose page is open; none without one. */
  readonly markers: readonly InstanceMark[];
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
  /**
   * For a Surface Sketch, its Faces laid into the flat, which the sketch shows with the turns of its flat; none for
   * another sketch.
   */
  readonly laid: Revived<LaidFacesView> | null;
  /** For a Surface Sketch drawn wrapped, how it lies on its Faces; none for a sketch drawn in its plane. */
  readonly wrapped: WrappedPaint | null;
  /**
   * The share from 0 to 1 by which the turns beside the main one (their Faces and labels) and the copies drawn on other
   * turns are shown: 1 but while they fade in after Unwrap or out before Wrap.
   */
  readonly shadows: number;
}

/** A Surface Sketch drawn wrapped on its Faces (see `wrappedProjection`). */
export interface WrappedPaint {
  /** Its Faces laid into the flat. */
  readonly wrapping: Wrapping;
  /**
   * The place of the pointer in the flat, whose turn each object is found on: the copy nearest it; none while the Faces
   * move, when each object is drawn as itself.
   */
  readonly place: SketchPosition | null;
}

/**
 * Draws the sketch and returns where it lies on the screen.
 *
 * # Preconditions
 * `frame` is the sketch's frame.
 *
 * # Cost
 * O(polyline points + constraints) projections and draw calls, times the turns shown in a plane; wrapped, each point
 * is found in the laid mesh and tested against the faces in front of it (see `wrappedProjection`). One array per copy
 * of a curve for its screen points.
 */
export function paintSketch(overlay: OverlayContext, paint: SketchPaint): ScreenIndex {
  const { context, theme } = overlay;
  const colors = SKETCH_COLORS[theme];
  const dimensionColors = DIMENSION_COLORS[theme];
  const project = (position: SketchPosition) => overlay.project(position, paint.frame);
  // Every turn is drawn alike, so the order of the turns (the main one first) does not show.
  const turns = turnsShown(paint.sketch);
  const { wrapped } = paint;
  const projection = wrapped
    ? wrappedProjection(wrapped.wrapping, turns, wrapped.place, {
        project: (point) => overlay.project(point),
        occluded: (point) => overlay.occluded(point),
      })
    : planeProjection(project, turns);
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  const surface = paint.sketch.surface;
  if (projection.inPlane && surface) {
    if (paint.laid) {
      // The Faces on the turns beside the main one, each within its clip; the viewer draws the main turn as faces.
      const { laid } = paint;
      faded(context, paint.shadows, () => {
        for (const turn of turns.filter((other) => other.turn !== 0)) {
          withinClip(context, clipOnScreen(turn, project), () =>
            fillOutlines(context, laid, colors.shadow, (p) => project(onTurn(turn, p))),
          );
        }
      });
      drawFlatEdges(context, laid, colors.flatEdge, project);
    }
    drawCut(context, surface, colors.flatEdge, project);
  }
  if (projection.inPlane) {
    // The regions lie on the Faces, which every turn shows: each turn draws them within its clip, those beside the
    // main one faded as their Faces are. Wrapped and on the way, the view draws them on the Faces.
    for (const turn of turns) {
      faded(context, turn.turn === 0 ? 1 : paint.shadows, () =>
        withinClip(context, clipOnScreen(turn, project), () =>
          drawRegions(context, paint.sketch, colors.region, (position) => project(onTurn(turn, position))),
        ),
      );
    }
  }
  if (paint.grid && projection.inPlane) {
    drawGrid(overlay, paint.grid, project);
  }
  const hovered = hoveredNames(paint.sketch, paint.hover);
  const origin = paint.sketch.origin;
  let originMark: ScreenOrigin | null = null;
  if (paint.originShown) {
    const emphasized = paint.selection.has(origin) || paint.preview.picked.includes(origin);
    originMark = drawOrigin(
      overlay,
      projection,
      origin,
      hovered.has(origin) ? colors.hover : emphasized ? colors.selected : originCssColor(theme),
    );
  }
  // What a preview of the kernel adds to the sketch is drawn in the preview's colours and stays out of the index, or
  // the pointer would snap to what it is about to create: what the operations of the preview make, and the reference
  // geometry the kernel takes for them from an object outside the sketch, e.g. the point of a vertex under the pointer.
  const previewed = new Set(paint.sketch.previewed);
  const legs = legsOf(paint.sketch);
  const lookup = lookupSketch(paint.sketch);
  const curves: ScreenCurve[] = [];
  const midpoints: ScreenMidpoint[] = [];
  const points: ScreenSketchPoint[] = [];
  const positions = new Map(paint.sketch.points.map((point) => [point.name, point.position]));
  // The objects the kernel made as copies of others on another turn lie where the copies of those are drawn, and are
  // drawn and found as those.
  const entities = paint.sketch.entities.filter((entity) => entity.copy === null && entity.geometry.type !== 'point');
  const sketchPoints = paint.sketch.points.filter((point) => point.copy === null);
  const emphasis = (name: NameId) =>
    hovered.has(name) ? 'hover' : paint.selection.has(name) || paint.preview.picked.includes(name) ? 'selected' : null;
  // Every copy of every curve, all alike, each with how it is drawn.
  const drawn = entities.map((entity) => {
    const added = previewed.has(entity.name);
    const lit = added ? null : emphasis(entity.name);
    return {
      entity,
      copies: projection.copies(polylinesOf(entity)),
      color: added ? colors.preview : colorOf(entity, lit, lookup, colors),
      width: lit ? EMPHASIS_WIDTH : CURVE_WIDTH,
      dashed: added || entity.construction,
    };
  });
  // The casings, over them the curves, and the points over those.
  for (const { copies, width, dashed } of drawn) {
    for (const copy of copies) {
      paintCasing(overlay, width, () =>
        faded(context, copy.turn === 0 ? 1 : paint.shadows, () =>
          withinClip(context, copy.clip, () => strokePath(context, copy.screen, dashed)),
        ),
      );
    }
  }
  for (const { entity, copies, color, width, dashed } of drawn) {
    for (const copy of copies) {
      faded(context, copy.turn === 0 ? 1 : paint.shadows, () =>
        withinClip(context, copy.clip, () => stroke(context, copy.screen, color, width, dashed)),
      );
      if (!previewed.has(entity.name)) {
        curves.push({
          name: entity.name,
          turn: copy.turn,
          screen: copy.screen.map((at) => (found(at, copy.clip) ? at : null)),
          stroke: entity.geometry.type === 'text',
          leg: legs.has(entity.name),
          positions: copy.positions,
        });
      }
    }
    if (entity.geometry.type === 'line' && !previewed.has(entity.name)) {
      const start = positions.get(entity.geometry.start);
      const end = positions.get(entity.geometry.end);
      const middle: SketchPosition | null =
        start && end ? [(start[0] + end[0]) / 2, (start[1] + end[1]) / 2, (start[2] + end[2]) / 2] : null;
      for (const copy of middle ? projection.pointCopies(middle) : []) {
        if (copy.screen && found(copy.screen, copy.clip)) {
          midpoints.push({ line: entity.name, turn: copy.turn, screen: copy.screen, position: copy.position });
        }
      }
    }
  }
  for (const point of sketchPoints) {
    if (point.name === origin && !paint.originShown) {
      continue;
    }
    for (const copy of projection.pointCopies(point.position)) {
      const at = copy.screen;
      if (!at) {
        continue;
      }
      faded(context, copy.turn === 0 ? 1 : paint.shadows, () =>
        withinClip(context, copy.clip, () => {
          if (previewed.has(point.name)) {
            drawPoint(overlay, at, colors.preview);
          } else if (point.name !== origin || copy.turn !== 0) {
            // The origin draws itself as its axes on the main turn.
            drawPoint(overlay, at, colorOf(point, emphasis(point.name), lookup, colors));
          }
        }),
      );
      if (!previewed.has(point.name) && found(at, copy.clip)) {
        points.push({ name: point.name, turn: copy.turn, screen: at, position: copy.position });
      }
    }
  }
  if (surface && projection.inPlane) {
    faded(context, paint.shadows, () => drawTurnLabels(context, surface, paint.labels, colors, project));
  }
  const heldAt = placesHeld(paint.sketch, points, curves);
  // A label is found before a point: on a point it would keep the pointer from taking hold of that.
  const pointBoxes = points.map(({ screen }) => pointBox(screen));
  const labels: ScreenLabel[] = [];
  const moved = paint.preview.movedLabel;
  // What a preview adds shows its dimensions, which say what the numbers of the tool measure, and nothing to click on.
  for (const { constraint, dimension } of paint.sketch.constraints.filter(({ name }) => previewed.has(name))) {
    if (dimension && isDimension(constraint)) {
      paintDimension(overlay, projection, {
        dimension,
        text: paint.labels.dimension(constraint, false),
        label: dimension.label && vec3.add(dimension.anchor, dimension.label),
        color: dimensionColors.preview,
        selected: false,
        outlined: false,
        opposite: constraint.type === 'angle',
        facing: paint.facing,
      });
    }
  }
  // The dimensions first: each has its place, and the badges make way for them.
  const constraints = paint.sketch.constraints
    .filter(({ name }) => !previewed.has(name))
    .toSorted((a, b) => Number(a.dimension === null) - Number(b.dimension === null));
  for (const constraint of constraints) {
    const { dimension } = constraint;
    if (dimension && isDimension(constraint.constraint)) {
      const lit = hovered.has(constraint.name);
      const selected = paint.selection.has(constraint.name);
      const label: SketchPosition | null =
        moved?.constraint === constraint.name
          ? moved.label
          : dimension.label && vec3.add(dimension.anchor, dimension.label);
      const box = paintDimension(overlay, projection, {
        dimension,
        text: paint.labels.dimension(constraint.constraint, dimension.expression !== null),
        label,
        color: lit ? dimensionColors.hover : selected ? dimensionColors.selected : dimensionColors.normal,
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
    const ink = hovered.has(constraint.name)
      ? colors.hover
      : paint.selection.has(constraint.name)
        ? colors.selected
        : colors.label;
    for (const place of heldAt(constraint.constraint)) {
      const at = { x: place.x + LABEL_OFFSET, y: place.y - LABEL_OFFSET };
      // Labels near one spot (e.g. of several constraints on one entity) line up instead of covering each other, a
      // dimension or a point.
      const placed = [...labels.map((label) => label.box), ...pointBoxes];
      if (isDimension(constraint.constraint)) {
        // The kernel measures no dimension of this kind: its value stands once, at the first place.
        const text = paint.labels.dimension(constraint.constraint, false);
        labels.push({
          constraint: constraint.name,
          box: drawLabel(context, text, at, { ink, paper: colors.labelBackground }, placed),
        });
        break;
      }
      const symbol = constraintSymbol(constraint.constraint);
      if (symbol !== null) {
        const box = freeBox(at, BADGE_SIZE, BADGE_SIZE, LABEL_GAP, placed);
        drawBadge(context, symbol, box, { ink, paper: colors.labelBackground });
        labels.push({ constraint: constraint.name, box });
      }
    }
  }
  drawPreview(overlay, paint.preview, colors.preview, projection);
  const markers: ScreenMarker[] = [];
  for (const { index, position, skipped, pointed } of paint.markers) {
    const screen = projection.point(position);
    if (screen) {
      (skipped ? paintRing : paintKnob)(context, screen, pointed ? MARK_HOVER_COLOR : markColor(theme));
      markers.push({ index, screen });
    }
  }
  if (paint.workPlane) {
    drawWorkPlane(overlay, paint.workPlane, paint.labels, project);
  }
  if (paint.snap) {
    drawSnap(overlay, paint.snap, colors, projection);
  }
  const placing = paint.preview.dimension;
  if (placing && isDimension(placing.candidate.constraint)) {
    paintDimension(overlay, projection, {
      dimension: placing.candidate.dimension,
      text: paint.labels.dimension(placing.candidate.constraint, false),
      label: placing.label,
      color: dimensionColors.preview,
      selected: false,
      outlined: true,
      opposite: placing.candidate.constraint.type === 'angle',
      facing: paint.facing,
    });
  }
  context.restore();
  const snapPoints: ScreenSnapPoint[] = [];
  // A point is found where it is seen, which for the middle of a curve off the plane is not where it snaps to; and only
  // where its turn is drawn (see `SketchProjection.offered`).
  for (const { position, seen, kind, turn } of paint.snapPoints) {
    const screen = projection.offered(seen, turn);
    if (screen) {
      snapPoints.push({ offered: kind, turn, screen, seen, position });
    }
  }
  return {
    points: mainTurnFirst(points),
    curves: mainTurnFirst(curves),
    midpoints: mainTurnFirst(midpoints),
    snapPoints: mainTurnFirst(snapPoints),
    labels,
    markers,
    origin: originMark,
  };
}

/**
 * The entries of the index, those of the main turn before the others and otherwise in their order, so that where a
 * copy lies on an object, the object is found as itself (see `ScreenIndex`).
 */
function mainTurnFirst<T extends { readonly turn: number }>(entries: readonly T[]): readonly T[] {
  return [...entries.filter(({ turn }) => turn === 0), ...entries.filter(({ turn }) => turn !== 0)];
}

/** Whether what is drawn at `at` within the clip `clip` is found there by the pointer: drawn, and inside the clip. */
function found(at: ScreenPoint | null, clip: readonly ScreenPoint[] | null): boolean {
  return at !== null && (clip === null || insidePolygon(clip, at));
}

/** The polylines of an entity (three floats per point, in the sketch's coordinates): a text has one per contour. */
function polylinesOf(entity: Revived<SketchEntityView>): readonly (readonly SketchPosition[])[] {
  return entity.polylines.map((polyline) => {
    const points: SketchPosition[] = [];
    for (let i = 0; i + 2 < polyline.length; i += 3) {
      points.push([polyline[i] ?? 0, polyline[i + 1] ?? 0, polyline[i + 2] ?? 0]);
    }
    return points;
  });
}

/**
 * The names the hover emphasizes: the hovered object, for a constraint of the sketch also the objects it constrains,
 * and for a derivation the points and entities it made; none without a hover.
 *
 * # Cost
 * O(constraints) to find a hovered constraint, O(points + entities) for a derivation.
 */
export function hoveredNames(sketch: Revived<SketchView>, hover: NameId | null): ReadonlySet<NameId> {
  if (hover === null) {
    return new Set();
  }
  const constraint = sketch.constraints.find((candidate) => candidate.name === hover);
  const made = [...sketch.points, ...sketch.entities].filter(({ derivation }) => derivation === hover);
  return new Set([
    hover,
    ...(constraint ? constrainedNames(constraint.constraint) : []),
    ...made.map(({ name }) => name),
  ]);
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
function drawOrigin(overlay: OverlayContext, drawing: SketchDrawing, name: NameId, color: string): ScreenOrigin | null {
  const mark = paintOriginAxes(overlay.context, overlay.pixel, (point) => drawing.point(point), SKETCH_AXES, color);
  return mark && { name, screen: mark.origin, ends: mark.ends };
}

/**
 * The colour of `colors` for a point or an entity, lit by hover or selection, in the colour of what is taken from the
 * model, or of how it is defined.
 */
function colorOf(
  object: Revived<SketchEntityView> | Revived<SketchPointView>,
  lit: 'hover' | 'selected' | null,
  lookup: SketchLookup,
  colors: SketchColors,
): string {
  return lit === 'hover'
    ? colors.hover
    : lit === 'selected'
      ? colors.selected
      : object.derivation !== null && isFixed(object.name, lookup)
        ? colors.derived
        : object.defined
          ? colors.full
          : colors.under;
}

/** Draws with `draw` at the share `shown` (from 0 to 1) of the opacity it draws with. */
function faded(context: CanvasRenderingContext2D, shown: number, draw: () => void): void {
  context.save();
  context.globalAlpha *= shown;
  draw();
  context.restore();
}

/** Draws with `draw` inside the polygon `clip` on the screen, or everywhere without one. */
function withinClip(context: CanvasRenderingContext2D, clip: readonly ScreenPoint[] | null, draw: () => void): void {
  if (!clip) {
    draw();
    return;
  }
  context.save();
  context.beginPath();
  clip.forEach(({ x, y }, i) => (i === 0 ? context.moveTo(x, y) : context.lineTo(x, y)));
  context.closePath();
  context.clip();
  draw();
  context.restore();
}

/**
 * Fills the outlines of the laid Faces in `color`, each Face even-odd, its points of the flat placed on the screen by
 * `place`.
 */
function fillOutlines(
  context: CanvasRenderingContext2D,
  laid: Revived<LaidFacesView>,
  color: string,
  place: (p: SketchPosition) => ScreenPoint | null,
): void {
  context.fillStyle = color;
  for (const face of laid.faces) {
    context.beginPath();
    for (const chain of face.outline) {
      let started = false;
      for (const index of chain) {
        const at = place([face.flat[2 * index] ?? 0, face.flat[2 * index + 1] ?? 0, 0]);
        if (!at) {
          started = false;
          continue;
        }
        if (started) {
          context.lineTo(at.x, at.y);
        } else {
          context.moveTo(at.x, at.y);
          started = true;
        }
      }
      context.closePath();
    }
    context.fill('evenodd');
  }
}

/** The points of a polyline of the flat (`x, y` per point) on the screen. */
function flatPolyline(polyline: Float32Array, project: Project): (ScreenPoint | null)[] {
  const screen: (ScreenPoint | null)[] = [];
  for (let i = 0; i + 1 < polyline.length; i += 2) {
    screen.push(project([polyline[i] ?? 0, polyline[i + 1] ?? 0, 0]));
  }
  return screen;
}

/** Draws the Edges of the main turn in `color`: those between two of its Faces solid, those where it ends dashed. */
function drawFlatEdges(
  context: CanvasRenderingContext2D,
  laid: Revived<LaidFacesView>,
  color: string,
  project: Project,
): void {
  for (const join of laid.joins) {
    stroke(context, flatPolyline(join, project), color, FLAT_EDGE_WIDTH, false);
  }
  for (const end of laid.ends) {
    stroke(context, flatPolyline(end, project), color, FLAT_EDGE_WIDTH, true);
  }
}

/** With turns about a point, draws the cut beyond which the flat does not reach in `color`, solid. */
function drawCut(
  context: CanvasRenderingContext2D,
  surface: Revived<SurfaceSketchView>,
  color: string,
  project: Project,
): void {
  const { cut } = surface;
  if (cut) {
    const [from, to] = cut;
    stroke(context, [project([from[0], from[1], 0]), project([to[0], to[1], 0])], color, FLAT_EDGE_WIDTH, false);
  }
}

/** Writes the label of every turn beside the main one at its middle. */
function drawTurnLabels(
  context: CanvasRenderingContext2D,
  view: Revived<SurfaceSketchView>,
  labels: SketchLabels,
  colors: SketchColors,
  project: Project,
): void {
  for (const turn of view.turns) {
    const at = turn.label && project([turn.label[0], turn.label[1], 0]);
    if (at) {
      drawLabel(context, labels.turn(turn.turn), at, { ink: colors.flatEdge, paper: colors.labelBackground }, []);
    }
  }
}

/**
 * Fills the regions of a sketch in `color`, each as one path of its triangles, their points placed on the screen by
 * `project`; a triangle with a corner off the screen is left out. Filling closes every triangle: closing each explicitly would cost
 * the canvas time that grows with the square of the triangles in the path.
 *
 * # Cost
 * O(t) for the t triangles of the regions.
 */
function drawRegions(
  context: CanvasRenderingContext2D,
  sketch: Revived<SketchView>,
  color: string,
  project: Project,
): void {
  context.fillStyle = color;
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
    }
    context.fill();
  }
}

/** The square a point is drawn as. */
function pointBox({ x, y }: ScreenPoint): ScreenBox {
  const half = POINT_SIZE / 2;
  return { left: x - half, top: y - half, right: x + half, bottom: y + half };
}

/** Draws a point as a small square, on its casing. */
function drawPoint(overlay: OverlayContext, at: ScreenPoint, color: string): void {
  const { context } = overlay;
  const { left, top } = pointBox(at);
  paintCasing(overlay, POINT_SIZE, () =>
    context.fillRect(left - CASING_RIM, top - CASING_RIM, POINT_SIZE + 2 * CASING_RIM, POINT_SIZE + 2 * CASING_RIM),
  );
  context.fillStyle = color;
  context.fillRect(left, top, POINT_SIZE, POINT_SIZE);
}

/** Strokes a path on the screen in the colour and the width set on the context. */
function strokePath(context: CanvasRenderingContext2D, screen: readonly (ScreenPoint | null)[], dashed: boolean): void {
  context.setLineDash(dashed ? DASH : []);
  strokeScreenPath(context, screen);
  context.setLineDash([]);
}

/** Strokes a path on the screen in a colour and a width, without a casing. */
function stroke(
  context: CanvasRenderingContext2D,
  screen: readonly (ScreenPoint | null)[],
  color: string,
  width: number,
  dashed: boolean,
): void {
  context.strokeStyle = color;
  context.lineWidth = width;
  strokePath(context, screen, dashed);
}

/** Strokes dashed paths on the screen in a colour and a width, on their casings. */
function strokeDashedOnCasing(
  overlay: OverlayContext,
  paths: readonly (readonly (ScreenPoint | null)[])[],
  color: string,
  width: number,
): void {
  paintCasing(overlay, width, () => {
    for (const path of paths) {
      strokePath(overlay.context, path, true);
    }
  });
  for (const path of paths) {
    stroke(overlay.context, path, color, width, true);
  }
}

/** The entries of an index by name, each object as it is drawn on the main turn, or else on the first it is drawn on. */
function firstByName<T extends { readonly name: NameId; readonly turn: number }>(
  entries: readonly T[],
): ReadonlyMap<NameId, T> {
  const byName = new Map<NameId, T>();
  for (const entry of mainTurnFirst(entries)) {
    if (!byName.has(entry.name)) {
      byName.set(entry.name, entry);
    }
  }
  return byName;
}

/** The relations of two curves that say how they run on where they meet. */
const WHERE_CURVES_MEET: ReadonlySet<ViewConstraint['type']> = new Set([
  'tangent',
  'curvatureContinuous',
  'g3',
  'perpendicular',
  'collinear',
]);

/**
 * Where a constraint holds, on the screen, for its badges: at each point it names; if it names curves alone, at the end
 * two of them share where it says how they meet there (see `WHERE_CURVES_MEET`), else in the middle of each; of equal
 * distances in the middle of each distance. An object that cannot move, taken from the model or the origin, bears no
 * badge beside one that can; on several turns an object bears it on the main one. Empty for a constraint of which
 * nothing is drawn.
 *
 * # Cost
 * O(points + entities + curves drawn) once, then O(objects of the constraint), and O(points of the curves it names) alone.
 */
function placesHeld(
  sketch: Revived<SketchView>,
  points: readonly ScreenSketchPoint[],
  curves: readonly ScreenCurve[],
): (constraint: ViewConstraint) => readonly ScreenPoint[] {
  const lookup = lookupSketch(sketch);
  const pointOf = firstByName(points);
  const curveOf = firstByName(curves);
  /** The end two curves share, if the constraint holds there. */
  const meeting = (constraint: ViewConstraint): NameId | null => {
    const [a, b] = constrainedNames(constraint).map((name) => lookup.entity(name)?.geometry);
    return WHERE_CURVES_MEET.has(constraint.type) && a && b ? sharedEnd(a, b) : null;
  };
  /** The middle between two points, where both are seen. */
  const between = (a: NameId, b: NameId): readonly ScreenPoint[] => {
    const [p, q] = [pointOf.get(a)?.screen, pointOf.get(b)?.screen];
    return p && q ? [{ x: (p.x + q.x) / 2, y: (p.y + q.y) / 2 }] : [];
  };
  return (constraint) => {
    if (constraint.type === 'equalDistance') {
      return [...between(constraint.a, constraint.b), ...between(constraint.c, constraint.d)];
    }
    const corner = meeting(constraint);
    const names = corner === null ? constrainedNames(constraint) : [corner];
    const named = names.some((name) => pointOf.has(name)) ? names.filter((name) => pointOf.has(name)) : names;
    const movable = named.filter((name) => !isFixed(name, lookup));
    return (movable.length > 0 ? movable : named).flatMap((name) => {
      const at = pointOf.get(name)?.screen ?? middleOfPath(curveOf.get(name)?.screen ?? []);
      return at ? [at] : [];
    });
  };
}

/**
 * Draws a label in the ink of `colors` on their paper, centred on a screen point, or moved right beside the placed
 * boxes it would cover (see `freeBox`), and returns its box.
 */
function drawLabel(
  context: CanvasRenderingContext2D,
  text: string,
  at: ScreenPoint,
  colors: BadgeColors,
  placed: readonly ScreenBox[],
): ScreenBox {
  context.font = LABEL_FONT;
  const width = context.measureText(text).width + 2 * LABEL_PADDING;
  const box = freeBox(at, width, LABEL_HEIGHT, LABEL_GAP, placed);
  context.fillStyle = colors.paper;
  context.fillRect(box.left, box.top, width, LABEL_HEIGHT);
  context.fillStyle = colors.ink;
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  context.fillText(text, (box.left + box.right) / 2, (box.top + box.bottom) / 2);
  return box;
}

/** Draws the segments, dashed, and the points of the preview of a tool in `color`. */
function drawPreview(overlay: OverlayContext, preview: ToolPreview, color: string, drawing: SketchDrawing) {
  strokeDashedOnCasing(
    overlay,
    preview.segments.map((segment) => drawing.path(segment)),
    color,
    CURVE_WIDTH,
  );
  for (const at of preview.points
    .map((p) => drawing.point(p))
    .filter((point): point is ScreenPoint => point !== null)) {
    drawPoint(overlay, at, color);
  }
}

/** Draws the lines of the grid in a part of the plane, or nothing where there would be too many to tell apart. */
function drawGrid(overlay: OverlayContext, bounds: PlaneBounds, project: Project): void {
  const { grid } = SKETCH_COLORS[overlay.theme];
  const step = gridStep(overlay.pixel);
  const xs = gridLines(bounds.minX, bounds.maxX, step);
  const ys = gridLines(bounds.minY, bounds.maxY, step);
  if (!xs || !ys) {
    return;
  }
  for (const x of xs) {
    stroke(overlay.context, [project([x, bounds.minY, 0]), project([x, bounds.maxY, 0])], grid, GRID_WIDTH, false);
  }
  for (const y of ys) {
    stroke(overlay.context, [project([bounds.minX, y, 0]), project([bounds.maxX, y, 0])], grid, GRID_WIDTH, false);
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
    case 'outermost':
    case 'pierce':
    case 'placed':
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
  { context, pixel, theme }: OverlayContext,
  { plane, at }: WorkPlaneMark,
  labels: SketchLabels,
  project: Project,
): void {
  const color = SKETCH_COLORS[theme].inference;
  const half = (WORK_PLANE_MARK_PX * pixel) / 2;
  const corners = [
    [-1, -1],
    [1, -1],
    [1, 1],
    [-1, 1],
    [-1, -1],
  ].map(([u = 0, v = 0]) => project(inPlane(workPlaneAt(plane, at), [u * half, v * half])));
  stroke(context, corners, color, SNAP_MARK_WIDTH, false);
  const corner = corners[2];
  if (corner) {
    context.font = LABEL_FONT;
    context.fillStyle = color;
    context.fillText(labels.workPlane(plane), corner.x + LABEL_GAP, corner.y - LABEL_GAP);
  }
}

/** Draws what the pointer snapped to: its mark, the dashed guides it lies on, and the badges of what it implies. */
function drawSnap(overlay: OverlayContext, snap: Snap, colors: SketchColors, drawing: SketchDrawing): void {
  const { context } = overlay;
  const at = drawing.point(snap.position);
  if (!at) {
    return;
  }
  strokeDashedOnCasing(
    overlay,
    snap.guideOrigins.map((from) => drawing.path([from, snap.position])),
    colors.inference,
    SNAP_MARK_WIDTH,
  );
  const mark = () => {
    context.beginPath();
    traceSnapMark(context, snap.target, at);
    context.stroke();
  };
  paintCasing(overlay, SNAP_MARK_WIDTH, mark);
  context.strokeStyle = colors.inference;
  context.lineWidth = SNAP_MARK_WIDTH;
  mark();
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
    drawBadge(context, symbol, box, { ink: colors.inference, paper: colors.labelBackground });
    placed.push(box);
  }
}
