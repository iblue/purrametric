// The colours of the view (background, edges, ghost, base planes, regions, sketches, the tints of emphasis) and the
// widths of its lines. Colours are sRGB with components in [0, 1]; the four-component ones carry their opacity last.
// Widths are in CSS pixels.
import type { Vec3 } from '../api';
import type { EmphasisTable } from '../emphasis';
import { rgb } from './materials';

/** An sRGB colour with opacity. */
export type Rgba = readonly [number, number, number, number];

/** Fully opaque. */
const OPAQUE = 1;

/** The colour of the hover on faces, edges and sketches: a warm orange that stands out from the cool model. */
const HOVER: Vec3 = [1, 0.6, 0.18];
/** The colour of the selection on faces: a clear blue, distinct from the hover. */
const SELECTED: Vec3 = [0.22, 0.56, 1];
/** The colour of errors on faces: a signal red. */
const ERROR: Vec3 = [0.93, 0.2, 0.14];

/**
 * The width of every emphasized line (edges, borders of base planes, sketch curves): wider than any plain line, so that
 * hover and selection show by their width as well as by their colour.
 */
const EMPHASIZED_WIDTH = 2.2;

/** The background at the top of the view: a cool light grey-blue, like a studio wall in the distance. */
export const BACKGROUND_TOP: Vec3 = rgb(0xcfd8e4);
/** The background at the bottom of the view: nearly white, like a lit studio floor. */
export const BACKGROUND_BOTTOM: Vec3 = rgb(0xfbfcfd);

/** The tints mixed into a face's shaded colour, by emphasis (none: no tint). */
export const FACE_TINT: EmphasisTable<Vec3> = [[0, 0, 0], HOVER, SELECTED, ERROR];

/**
 * How much of the tint a face shows head-on, by emphasis; towards its silhouette it shows [`FACE_TINT_GRAZING`] more,
 * so that a curved face reads as one object.
 */
export const FACE_TINT_WEIGHT: EmphasisTable<number> = [0, 0.36, 0.42, 0.42];

/** How much more tint a face shows where it is seen edge on. */
export const FACE_TINT_GRAZING = 0.25;

/** The model's edges by emphasis: nearly black when plain, so that they draw the shape without dominating it. */
export const EDGE_COLORS: EmphasisTable<Rgba> = [
  [0.1, 0.12, 0.16, OPAQUE],
  [1, 0.5, 0, OPAQUE],
  [0.1, 0.45, 1, OPAQUE],
  [0.82, 0.1, 0.06, OPAQUE],
];

/**
 * The width of the model's edges by emphasis: a little over a pixel when plain, so that the antialiased line reads as
 * solid and not as grey, and a little under a plain sketch curve, which is drawn over the model.
 */
export const EDGE_WIDTHS: EmphasisTable<number> = [1.25, EMPHASIZED_WIDTH, EMPHASIZED_WIDTH, EMPHASIZED_WIDTH];

/** The faces of the ghost view: an amber that reads as "not the model" on the grey solids. */
export const GHOST_FACE: Vec3 = [0.98, 0.72, 0.2];

/** The edges of the ghost view: a darker amber. */
export const GHOST_EDGE: Rgba = [0.78, 0.46, 0, OPAQUE];

/** The width of the ghost's edges: those of the plain edges of the model. */
export const GHOST_EDGE_WIDTH = EDGE_WIDTHS[0];

/** The opacity of the ghost's faces where nothing of the active view hides them. */
export const GHOST_OPACITY_FRONT = 0.45;

/** The opacity of the ghost's faces seen through the active view: faint, but its shape still shows. */
export const GHOST_OPACITY_BEHIND = 0.14;

/** The colour of a base plane without emphasis: a light blue, like a construction plane on paper. */
const PLANE: Vec3 = [0.45, 0.66, 0.92];

/** The fill of the base planes by emphasis: translucent, more so when plain, so that the model shows through. */
export const BASE_PLANE_FILL: EmphasisTable<Rgba> = [
  [...PLANE, 0.1],
  [...HOVER, 0.22],
  [...SELECTED, 0.28],
  [...ERROR, 0.28],
];

/** The border of the base planes by emphasis. */
export const BASE_PLANE_BORDER: EmphasisTable<Rgba> = [
  [...PLANE, 0.55],
  [...HOVER, OPAQUE],
  [...SELECTED, OPAQUE],
  [...ERROR, OPAQUE],
];

/** The width of the borders of the base planes by emphasis: one pixel when plain, below the model's edges. */
export const BASE_PLANE_BORDER_WIDTHS: EmphasisTable<number> = [
  1,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
];

/** The plain colour of sketch curves: a dark slate, distinct from the black edges of the model. */
const SKETCH: Vec3 = rgb(0x3d4b63);

/** The fill of sketch regions by emphasis: barely visible when plain, clear when hovered or selected. */
export const REGION_FILL: EmphasisTable<Rgba> = [
  [...SKETCH, 0.08],
  [...HOVER, 0.3],
  [...SELECTED, 0.35],
  [...ERROR, 0.35],
];

/** The stroke of sketch curves and the dots of emphasized vertices by emphasis. */
export const SKETCH_STROKE: EmphasisTable<Vec3> = [SKETCH, rgb(0xff8a00), rgb(0x00a2ff), rgb(0xd0342c)];

/** The width of a sketch curve in CSS pixels by emphasis: thin when plain, thicker when emphasized. */
export const SKETCH_STROKE_WIDTH: EmphasisTable<number> = [1.4, EMPHASIZED_WIDTH, EMPHASIZED_WIDTH, EMPHASIZED_WIDTH];

/** The radius of the dot that marks an emphasized vertex, in CSS pixels: larger than the edges' width. */
export const VERTEX_DOT_RADIUS = 4;

/** The colours of a table, fully opaque. */
export function opaque(table: EmphasisTable<Vec3>): EmphasisTable<Rgba> {
  const [none, hover, selected, error] = table;
  return [
    [...none, OPAQUE],
    [...hover, OPAQUE],
    [...selected, OPAQUE],
    [...error, OPAQUE],
  ];
}

/** The largest value of a CSS colour channel. */
const CSS_CHANNEL_MAX = 255;

/** A colour component as a CSS channel value. */
function cssChannel(x: number): number {
  return Math.round(x * CSS_CHANNEL_MAX);
}

/** The CSS colour string of a colour, for the 2D overlay. */
export function cssColor(c: Vec3): string {
  return `rgb(${cssChannel(c[0])} ${cssChannel(c[1])} ${cssChannel(c[2])})`;
}
