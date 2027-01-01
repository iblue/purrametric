// The colours of the view (background, edges, base planes, regions, sketches, the tints of emphasis) and the
// widths of its lines. Colours are sRGB with components in [0, 1]; the four-component ones carry their opacity last.
// Widths are in CSS pixels. The colours of what lies on the background follow the theme and are gathered per theme in
// `VIEW_COLORS`; every other colour is the same in both.
import type { ArrowHeadShape, DisplayStyle, Emphasis, Rgba, Theme, Vec3 } from '../api';
import { check } from '../bug';
import { CAGE_VERTEX_CORNER, CAGE_VERTEX_FROZEN, CAGE_VERTEX_ON_PLANE } from '../cage-flags';
import type { EmphasisTable } from '../emphasis';
import { lerp } from '../math/vec3';
import { luminance, PACKED_COLOR_MAX, rgb } from './materials';

export type { Rgba } from '../api';

/** Fully opaque. */
const OPAQUE = 1;

// The colours of emphasis. Every emphasized object shows the same colour, whatever it is (a face's tint, an edge, a
// sketch curve, a region, a base plane), so that hover, selection and errors read alike everywhere; what differs by
// object is only how much of it shows (tint weights, opacities).

/** The colour of the hover: a warm orange that stands out from the cool model. */
const HOVER: Vec3 = [1, 0.6, 0.18];
/** The colour of the selection: a clear blue, distinct from the hover. */
const SELECTED: Vec3 = [0.22, 0.56, 1];
/** The colour of errors: a signal red. */
const ERROR: Vec3 = [0.93, 0.2, 0.14];
/** The colour of what is offered to pick: a green, apart from the hover, the selection and errors. */
const OFFERED: Vec3 = [0.16, 0.64, 0.36];

/**
 * The CSS colour of an emphasis, for what the UI draws on the overlay in the colours of the view: the same in every
 * theme. What is faded has no colour of its own but one near the background (see `ViewColors.edges`).
 */
export function emphasisCssColor(emphasis: Exclude<Emphasis, 'faded'>): string {
  switch (emphasis) {
    case 'hover':
      return cssColor(HOVER);
    case 'selected':
      return cssColor(SELECTED);
    case 'error':
      return cssColor(ERROR);
    case 'offered':
      return cssColor(OFFERED);
  }
}

/**
 * The width of every emphasized line (edges, borders of base planes, sketch curves): wider than any plain line, so that
 * hover and selection show by their width as well as by their colour.
 */
const EMPHASIZED_WIDTH = 2.2;

/**
 * Where the plain background lies on the gradient from the bottom to the top: half way, the colour the gradient shows
 * on average over the height of the view.
 */
const BACKGROUND_PLAIN_SHARE = 0.5;

/**
 * How much of the tint a face shows head-on, by emphasis; towards its silhouette it shows [`FACE_TINT_GRAZING`] more,
 * so that a curved face reads as one object. A faded face shows mostly the background, an offered one a hint of green.
 */
export const FACE_TINT_WEIGHT: EmphasisTable<number> = [0, 0.62, 0.2, 0.36, 0.42, 0.42];

/** How much more tint a face shows where it is seen edge on. */
export const FACE_TINT_GRAZING = 0.25;

/**
 * The plain colour of the model's edges on its faces: nearly black, so that they draw the shape without dominating it.
 */
const EDGE: Vec3 = [0.1, 0.12, 0.16];

/**
 * The width of a plain edge of the model: a little over a pixel, so that the antialiased line reads as solid and not as
 * grey, and a little under a plain sketch curve, which is drawn over the model.
 */
const PLAIN_EDGE_WIDTH = 1.25;

/**
 * The width of the model's edges by emphasis: plain (`PLAIN_EDGE_WIDTH`) without emphasis and faded, wider when
 * emphasized.
 */
export const EDGE_WIDTHS: EmphasisTable<number> = [
  PLAIN_EDGE_WIDTH,
  PLAIN_EDGE_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
];

/**
 * The width of the model's edges by emphasis where the faces are shown without edges: none when plain or faded, so that
 * only the faces show, and that of `EDGE_WIDTHS` when emphasized, so that a hovered or selected edge is still seen.
 */
export const SHADED_EDGE_WIDTHS: EmphasisTable<number> = [
  0,
  0,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
];

/** The width of the model's edges by emphasis in a display style: without plain edges where only faces are shown. */
export function edgeWidths(style: DisplayStyle): EmphasisTable<number> {
  return style === 'shaded' ? SHADED_EDGE_WIDTHS : EDGE_WIDTHS;
}

/**
 * The size of the model on screen from which its edges have the full widths of `EDGE_WIDTHS`, as the share of the
 * view's height its box's diagonal spans: a little below that of a part fitted to the view (about 0.85 for a cube seen
 * isometrically with the fit's margin), for which the widths are chosen.
 */
export const EDGE_FULL_WIDTH_SHARE = 0.6;

/**
 * The smallest factor on the widths of the edges, for a model far smaller than the view: half the widths, so that a
 * plain edge (about 0.6 px, drawn fainter at the narrowest line) still draws the shape but no longer covers small
 * faces.
 */
export const EDGE_MIN_WIDTH_SCALE = 0.5;

/**
 * The factor on the widths of the model's edges for its size on screen: 1 from `EDGE_FULL_WIDTH_SHARE` of the view's
 * height on, then in proportion to the size down to `EDGE_MIN_WIDTH_SCALE`, so that the lines of a model zoomed far
 * out do not fill it. Emphasized widths scale alike and stay wider than plain ones.
 *
 * # Preconditions
 * `viewHeight` > 0; `modelSize` ≥ 0, both in the same unit (the box's diagonal and the world height of the view).
 */
export function edgeWidthScale(modelSize: number, viewHeight: number): number {
  return Math.min(1, Math.max(EDGE_MIN_WIDTH_SCALE, modelSize / viewHeight / EDGE_FULL_WIDTH_SHARE));
}

/**
 * The colour of the sides of the triangles of the faces' meshes: a dark steel blue, far from the near-black of the
 * edges, the grey and the yellow of the materials and the colours of emphasis, and darker than the faces, so that it
 * reads on every shading. Translucent, at a little under half: where the triangles are smaller than a few pixels (a
 * fine mesh seen from afar) the sides cover the face, and then they darken it by less than half instead of hiding its
 * shading, so that the face stays one face and the denser regions of its mesh show as darker.
 */
export const TRIANGLE_SIDE_COLOR: Rgba = [...rgb(0x1f4e79), 0.45];

/**
 * The width of the sides of the triangles, in CSS pixels at every zoom: thinner than a plain edge (`EDGE_WIDTHS`) and
 * than the lines of debug values on the model, so that the edges stand out of the mesh and the sides of a fine mesh
 * stay apart. Below a device pixel the lines' shader draws it a device pixel wide and fainter, so it never breaks up.
 */
export const TRIANGLE_SIDE_WIDTH = 0.75;

/**
 * The colour of the caps of a section, where the inside of a solid is seen through the cut: a muted brick red, as the
 * cut faces of a sectioned drawing are often coloured, far from the greys of the model and the colours of emphasis.
 */
export const CAP_COLOR: Vec3 = [0.85, 0.42, 0.35];

/**
 * How much of its opacity a mark of an analysis keeps where faces lie in front of it, if it shows there: little, so
 * that it reads as behind the model.
 */
export const MARK_BEHIND_OPACITY = 0.35;

/** How much of its width a mark of an analysis keeps where faces lie in front of it, if it shows there. */
export const MARK_BEHIND_WIDTH_SHARE = 0.5;

/** The colour of a base plane without emphasis: a light blue, like a construction plane on paper. */
const PLANE: Vec3 = [0.45, 0.66, 0.92];

/**
 * The fill of the base planes by emphasis: translucent, more so when plain and most when faded, so that the model
 * shows through.
 */
export const BASE_PLANE_FILL: EmphasisTable<Rgba> = [
  [...PLANE, 0.1],
  [...PLANE, 0.05],
  [...OFFERED, 0.22],
  [...HOVER, 0.22],
  [...SELECTED, 0.28],
  [...ERROR, 0.28],
];

/** The border of the base planes by emphasis. */
export const BASE_PLANE_BORDER: EmphasisTable<Rgba> = [
  [...PLANE, 0.55],
  [...PLANE, 0.3],
  [...OFFERED, OPAQUE],
  [...HOVER, OPAQUE],
  [...SELECTED, OPAQUE],
  [...ERROR, OPAQUE],
];

/** The width of the borders of the base planes by emphasis: one pixel when plain or faded, below the model's edges. */
export const BASE_PLANE_BORDER_WIDTHS: EmphasisTable<number> = [
  1,
  1,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
];

/** The font of the labels of the base planes: that of the triad's labels, without bold, below the model's weight. */
export const PLANE_LABEL_FONT = '11px system-ui, sans-serif';

/** How far the label of a base plane sits inside the plane from its corner, in CSS pixels along both screen axes. */
export const PLANE_LABEL_INSET = 6;

/**
 * The least cosine between the normal of a base plane and the direction of view at which the plane is labelled: about
 * 80° away from facing the viewer, a plane is seen nearly edge on, and its label would lie on a line.
 */
export const PLANE_LABEL_MIN_FACING = 0.17;

/** The opacity of the fill of a plain sketch region: barely visible. */
const REGION_OPACITY = 0.08;

/** The opacity of the fill of a faded sketch region: half that of a plain one. */
const REGION_FADED_OPACITY = REGION_OPACITY / 2;

/** The fill of an emphasized sketch region: clear, in the colour of the emphasis. */
const REGION_OFFERED: Rgba = [...OFFERED, 0.3];
const REGION_HOVER: Rgba = [...HOVER, 0.3];
const REGION_SELECTED: Rgba = [...SELECTED, 0.35];
const REGION_ERROR: Rgba = [...ERROR, 0.35];

/** The width of a plain sketch curve in CSS pixels: a little over a plain edge of the model, which it is drawn over. */
const PLAIN_SKETCH_WIDTH = 1.4;

/** The width of a sketch curve in CSS pixels by emphasis: thin when plain or faded, thicker when emphasized. */
export const SKETCH_STROKE_WIDTH: EmphasisTable<number> = [
  PLAIN_SKETCH_WIDTH,
  PLAIN_SKETCH_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
  EMPHASIZED_WIDTH,
];

/** The radius of the dot that marks an emphasized vertex, in CSS pixels: larger than the edges' width. */
export const VERTEX_DOT_RADIUS = 4;

/**
 * The radius of the ring that marks a construction point, in CSS pixels: the dot of a vertex, so that a point on a vertex
 * rings it, told apart from the vertex by being a ring.
 */
export const CONSTRUCTION_POINT_RADIUS = VERTEX_DOT_RADIUS;

/** The width of the ring of a construction point, in CSS pixels: that of a plain sketch curve. */
export const CONSTRUCTION_POINT_LINE = SKETCH_STROKE_WIDTH[0];

/**
 * The radius of the ring that marks the place of an error, in CSS pixels: three times the dot of a vertex, so that the
 * ring stands clear around a vertex or a point it marks and is found at a glance in the whole view.
 */
export const ERROR_MARKER_RADIUS = 3 * VERTEX_DOT_RADIUS;

/**
 * How far the cross of the error marker reaches beyond its ring, in CSS pixels: half the radius of the ring, enough to
 * read as a crosshair that points at the place.
 */
export const ERROR_MARKER_ARM = ERROR_MARKER_RADIUS / 2;

/** The width of the ring and the cross of the error marker, in CSS pixels: that of an emphasized line. */
export const ERROR_MARKER_WIDTH = EMPHASIZED_WIDTH;

/** The colours of a table, fully opaque. */
export function opaque(table: EmphasisTable<Vec3>): EmphasisTable<Rgba> {
  const [none, faded, offered, hover, selected, error] = table;
  return [
    [...none, OPAQUE],
    [...faded, OPAQUE],
    [...offered, OPAQUE],
    [...hover, OPAQUE],
    [...selected, OPAQUE],
    [...error, OPAQUE],
  ];
}

/**
 * The colours of debug values, by the index of the value, repeating: saturated hues far from the model's greys and
 * from the colours of emphasis, distinct from each other in order, so that values shown together are told apart.
 */
export const DEBUG_COLORS: readonly Vec3[] = [
  rgb(0xd81b60),
  rgb(0x1e88e5),
  rgb(0x43a047),
  rgb(0x8e24aa),
  rgb(0xf4511e),
  rgb(0x00897b),
];

/** The colour of the debug value at an index: the colours of [`DEBUG_COLORS`] in turn. */
export function debugColor(value: number): Vec3 {
  const color = DEBUG_COLORS[value % DEBUG_COLORS.length];
  check(color !== undefined, `no debug colour for value ${value}`);
  return color;
}

/** The CSS colour of the debug value at an index, for panels that list the values next to the view. */
export function debugCssColor(value: number): string {
  return cssColor(debugColor(value));
}

/**
 * The opacity of the triangles of debug values where no face of the model lies in front: low enough to see the model
 * and other debug shapes through a surface, high enough that its shading shows the shape.
 */
export const DEBUG_OPACITY_FRONT = 0.45;

/**
 * The opacity of the triangles of debug values where a face of the model lies in front: lower than where none does,
 * so that the face in front reads as in front, but not much, since a debug surface is often inside a body (an
 * intersection, a face being built) and must stay readable there.
 */
export const DEBUG_OPACITY_BEHIND = 0.25;

/** The width of the polylines of debug values, in CSS pixels: a little more than a sketch curve, so they stand out. */
export const DEBUG_STROKE_WIDTH = 2;

/**
 * The width of the lines of debug values on the model, in CSS pixels: as thin as a line is drawn without breaking up,
 * because the sides of the mesh of a face lie close together and wider lines would cover the face.
 */
export const DEBUG_ON_MODEL_STROKE_WIDTH = 1;

/**
 * The diameter of the points of debug values on the model, in CSS pixels: three times the width of their lines, so that
 * a point stands out where the sides of a mesh meet, and small enough that the points along a finely sampled edge stay
 * apart.
 */
export const DEBUG_ON_MODEL_DOT_WIDTH = 3 * DEBUG_ON_MODEL_STROKE_WIDTH;

/** The radius of the points of debug values, in CSS pixels: as large as the dot of a vertex. */
export const DEBUG_POINT_RADIUS = VERTEX_DOT_RADIUS;

/** The length of the axes of a debug frame on screen, in CSS pixels: readable at any zoom. */
export const DEBUG_AXIS_PIXELS = 40;

/**
 * The length of the two strokes of the head of a debug arrow on screen, in CSS pixels: five times the stroke width, so
 * that the head reads as one at any zoom; an arrow shorter on screen gets a head as long as itself.
 */
export const DEBUG_ARROW_HEAD_PIXELS = 5 * DEBUG_STROKE_WIDTH;

/** The angle between the shaft of a debug arrow and each stroke of its head, in rad: 30°, as in technical drawings. */
export const DEBUG_ARROW_HEAD_ANGLE = Math.PI / 6;

/**
 * The head of a debug arrow, stroked: its base, where the strokes end, lies the strokes' length times the cosine of
 * their angle back along the shaft and that length times the sine to each side.
 */
export const DEBUG_ARROW_HEAD: ArrowHeadShape = {
  length: DEBUG_ARROW_HEAD_PIXELS * Math.cos(DEBUG_ARROW_HEAD_ANGLE),
  halfWidth: DEBUG_ARROW_HEAD_PIXELS * Math.sin(DEBUG_ARROW_HEAD_ANGLE),
};

/** The length of an axis of the origin on the screen, in CSS pixels, when it lies across the view. */
export const ORIGIN_AXIS_PIXELS = 26;

/** The width of the axes of the origin, in CSS pixels: as wide as a sketch curve. */
export const ORIGIN_LINE_WIDTH = 1.5;

/**
 * The radius of the dot on the origin, in CSS pixels: smaller than the dot of an emphasized vertex, which shows over
 * it.
 */
export const ORIGIN_DOT_RADIUS = 2.5;

/** The length of a filled arrowhead (of the origin's axes and of dimensions), in CSS pixels. */
export const ARROW_HEAD_LENGTH = 9;

/** Half the width of a filled arrowhead at its base, in CSS pixels: a slender head, about 20° to each side. */
export const ARROW_HEAD_HALF_WIDTH = 3.2;

/** The filled arrowhead of the origin's axes and of dimensions. */
export const FILLED_ARROW_HEAD: ArrowHeadShape = { length: ARROW_HEAD_LENGTH, halfWidth: ARROW_HEAD_HALF_WIDTH };

/**
 * The colours of the x, y and z axes, of a debug frame and of the axis triad: red, green and blue, as common in CAD.
 */
export const AXIS_COLORS: readonly [Vec3, Vec3, Vec3] = [rgb(0xe53935), rgb(0x43a047), rgb(0x1e88e5)];

/** The length of an axis of the triad in the corner of the view, in CSS pixels, when it lies across the view. */
export const TRIAD_AXIS_PIXELS = 28;

/** The distance of the triad's axes from the left and bottom edge of the view, in CSS pixels: room for the labels. */
export const TRIAD_MARGIN = 18;

/** The width of the axes of the triad, in CSS pixels. */
export const TRIAD_LINE_WIDTH = 2;

/** The font of the labels of the triad's axes. */
export const TRIAD_LABEL_FONT = 'bold 11px system-ui, sans-serif';

/** How far beyond the end of an axis of the triad its label sits, in CSS pixels. */
export const TRIAD_LABEL_GAP = 8;

/**
 * The opacity of a face on the selector's cube: faint, because the model is seen through two of them (the front and
 * the back of the cube) and must keep its own colours.
 */
export const SELECTOR_OPACITY = 0.08;

/**
 * The opacity of a side that lies apart from the selector's cube: clearly more than `SELECTOR_OPACITY`, so that it
 * reads as a face of its own on the background, where nothing else tells it from the cube.
 */
export const SELECTOR_APART_OPACITY = 0.22;

/** The opacity of the borders of the selector's faces: a little less than the model's edges, which stay the darker. */
export const SELECTOR_OUTLINE_OPACITY = 0.8;

/** The width of the borders of the selector's faces: that of a plain edge of the model (`EDGE_WIDTHS`). */
export const SELECTOR_OUTLINE_WIDTH = 1.25;

/** The colour of the selector's face under the pointer: that of the hover, as everywhere in the view. */
export const SELECTOR_HOVER_COLOR: Vec3 = HOVER;

/** The opacity of the selector's face under the pointer: enough to find it at once, the model still showing through. */
export const SELECTOR_HOVER_OPACITY = 0.45;

/** The width of the border of the selector's face under the pointer: that of every emphasized line. */
export const SELECTOR_HOVER_WIDTH = EMPHASIZED_WIDTH;

/** The largest value of a CSS colour channel. */
const CSS_CHANNEL_MAX = 255;

/** A colour component as a CSS channel value. */
function cssChannel(x: number): number {
  return Math.round(x * CSS_CHANNEL_MAX);
}

/** The CSS colour string of a colour, opaque or with an opacity in [0, 1], for the 2D overlay. */
export function cssColor(c: Vec3, opacity: number = OPAQUE): string {
  const channels = `${cssChannel(c[0])} ${cssChannel(c[1])} ${cssChannel(c[2])}`;
  return opacity === OPAQUE ? `rgb(${channels})` : `rgb(${channels} / ${opacity})`;
}

/** The digits of a CSS hex colour without its `#`: two per channel. */
const CSS_HEX_DIGITS = 6;

/** The base of hexadecimal digits. */
const HEX_BASE = 16;

/** The CSS hex colour `#rrggbb` of a packed 0xRRGGBB colour, e.g. for a colour input. */
export function cssHexColor(packed: number): string {
  return `#${(packed & PACKED_COLOR_MAX).toString(HEX_BASE).padStart(CSS_HEX_DIGITS, '0')}`;
}

/** The packed 0xRRGGBB colour of a CSS hex colour `#rrggbb` (any case), or none for another text. */
export function parseCssHexColor(css: string): number | null {
  return /^#[0-9a-f]{6}$/i.test(css) ? Number.parseInt(css.slice(1), HEX_BASE) : null;
}

/**
 * The colour of a ghost, an unapplied change: a clear teal, the one hue the view has no other meaning for. It stands
 * apart from the cool grey of the model, the light blue of the planes, the blue of the selection and the orange of the
 * hover.
 */
export const GHOST_COLOR: Vec3 = rgb(0x0fb5a6);

/**
 * The opacity of a ghost where it faces the viewer: low, so that the model and its edges stay readable through it, and
 * high enough to tell the ghost on the bright faces of the model.
 */
export const GHOST_OPACITY_FACING = 0.34;

/**
 * The opacity of a ghost where it is seen edge on: far higher than `GHOST_OPACITY_FACING`, as on a glass, so that a
 * curved face reads by its silhouette.
 */
export const GHOST_OPACITY_GRAZING = 0.82;

/**
 * The colour of the context around a part edited in context (the other components of the assembly): the cool grey of
 * the model, lighter, so that the part edited, in its looks, stands out from what surrounds it. Drawn as a ghost is,
 * with its opacities.
 */
export const CONTEXT_COLOR: Vec3 = rgb(0xb4bcc6);

/** The opacity of the edges of the context: half, so that they outline it without weight. */
const CONTEXT_EDGE_OPACITY = 0.5;

/** The opacity of the edges of a ghost: nearly opaque, so that they outline it on any face. */
const GHOST_EDGE_OPACITY = 0.9;

/** The width of the edges of a ghost: that of a plain edge of the model (`EDGE_WIDTHS`), which it stands beside. */
export const GHOST_EDGE_WIDTH = 1.25;

/**
 * The dark and the light of zebra stripes: near black with the cool cast of the view, and white, the highest contrast
 * that still lets the dark show a little shading.
 */
export const ZEBRA_DARK: Vec3 = [0.05, 0.065, 0.1];
export const ZEBRA_LIGHT: Vec3 = [1, 1, 1];

/** The dark ink of contour lines, for light faces, packed: a deep blue, softer than black beside the model's edges. */
export const CONTOUR_INK = 0x12284a;

/** The dark ink of contour lines. */
export const CONTOUR_DARK_INK: Vec3 = rgb(CONTOUR_INK);

/** The light ink of contour lines, for dark faces: a pale blue, the counterpart of the dark one. */
export const CONTOUR_LIGHT_INK: Vec3 = rgb(0xdcebff);

/** What the contrast of two colours adds to both luminances: the light a screen reflects (WCAG 2). */
const CONTRAST_FLARE = 0.05;

/** The contrast of two sRGB colours, from 1 for the same luminance to 21 for black on white (WCAG 2). */
export function contrast(a: Vec3, b: Vec3): number {
  const [x, y] = [luminance(a) + CONTRAST_FLARE, luminance(b) + CONTRAST_FLARE];
  return Math.max(x / y, y / x);
}

/**
 * The luminance of a face from which on contour lines take the dark ink: the one on which both inks have the same
 * contrast, so that the ink taken is always the one that stands out more.
 */
export const CONTOUR_INK_LUMINANCE =
  Math.sqrt((luminance(CONTOUR_DARK_INK) + CONTRAST_FLARE) * (luminance(CONTOUR_LIGHT_INK) + CONTRAST_FLARE)) -
  CONTRAST_FLARE;

/**
 * The colours of the bands under contour lines, from the lowest to the highest height: a muted blue, green, sand and
 * clay, as on a relief map. All are light enough for the dark ink and dark enough to stand out from the background.
 */
export const CONTOUR_BANDS: readonly Vec3[] = [rgb(0x6f9bbd), rgb(0x86b3a0), rgb(0xd6c48c), rgb(0xcf9574)];

/** The CSS colours of the bands under contour lines, from the lowest to the highest height, for their legend. */
export const CONTOUR_BANDS_CSS: readonly string[] = CONTOUR_BANDS.map((c) => cssColor(c));

/**
 * The colours of the two sides of a face: the front, where its normal points to the viewer, in the cool light grey of
 * a plain face, the back in a dark plum, apart from it in hue and in lightness and from the colours of emphasis.
 */
export const SIDE_FRONT: Vec3 = rgb(0xb9c9d9);
export const SIDE_BACK: Vec3 = rgb(0x8f5a7a);

/** The CSS colours of the two sides of a face, for their legend. */
export const SIDE_CSS_COLORS = { front: cssColor(SIDE_FRONT), back: cssColor(SIDE_BACK) } as const;

/** The colours of a draft analysis: drafted towards the pull green, away from it red, in need of draft yellow. */
export const DRAFT_POSITIVE: Vec3 = [0.25, 0.68, 0.36];
export const DRAFT_NEGATIVE: Vec3 = [0.85, 0.27, 0.24];
export const DRAFT_NEEDED: Vec3 = [0.95, 0.78, 0.2];

/** The CSS colours of a draft analysis, for its legend. */
export const DRAFT_CSS_COLORS = {
  positive: cssColor(DRAFT_POSITIVE),
  negative: cssColor(DRAFT_NEGATIVE),
  needed: cssColor(DRAFT_NEEDED),
} as const;

/**
 * The ramp of a curvature map, from its low end to its high end in equal steps: blue, cyan, green, yellow, red, so
 * that 0 of a range around it is green and the signs read as cold and warm.
 */
export const CURVATURE_RAMP: readonly Vec3[] = [
  [0.15, 0.32, 0.92],
  [0.1, 0.72, 0.9],
  [0.2, 0.74, 0.3],
  [0.97, 0.83, 0.15],
  [0.88, 0.18, 0.14],
];

/** The colour of flat regions of a curvature map of the radius, which has no radius there: white. */
export const CURVATURE_FLAT: Vec3 = [0.97, 0.97, 0.97];

/** The colour of faces without curvatures in a curvature map: a neutral grey, apart from every colour of the ramp. */
export const CURVATURE_NONE: Vec3 = [0.62, 0.64, 0.67];

/** The CSS colours of the ramp of a curvature map, from its low end to its high end, for its legend. */
export const CURVATURE_RAMP_CSS: readonly string[] = CURVATURE_RAMP.map((c) => cssColor(c));

/** The CSS colour of flat regions of a curvature map of the radius. */
export const CURVATURE_FLAT_CSS = cssColor(CURVATURE_FLAT);

/** The CSS colour of faces without curvatures in a curvature map. */
export const CURVATURE_NONE_CSS = cssColor(CURVATURE_NONE);

/**
 * The colours of the strain tint of a Surface Sketch, from where the flat changes nothing to where it changes most:
 * the blue-grey of a plain face, so that an unstrained place looks untinted, and a warm orange, so that the strain
 * reads as a warning, apart from the hover, the selection and the error red.
 */
export const STRAIN_NONE: Vec3 = [0.74, 0.79, 0.86];
export const STRAIN_LARGEST: Vec3 = [0.96, 0.5, 0.1];

/** The CSS colours of the strain tint, from no change to the largest, for its legend. */
export const STRAIN_RAMP_CSS: readonly string[] = [cssColor(STRAIN_NONE), cssColor(STRAIN_LARGEST)];

/**
 * The CSS colour of the strain tint at `position` on its ramp, from no change at 0 to the largest at 1 (see
 * `strainPosition`), mixed between its ends as the shader mixes them: for what the overlay tints the same way, e.g. an
 * edited curve by its deviation from its input.
 *
 * # Preconditions
 * `position` lies in [0, 1].
 */
export function strainCssColor(position: number): string {
  // As the shader's mix: each end weighted by its share, so that the ends give their colours exactly.
  const mixed = (i: 0 | 1 | 2) => STRAIN_NONE[i] * (1 - position) + STRAIN_LARGEST[i] * position;
  return cssColor([mixed(0), mixed(1), mixed(2)]);
}

/**
 * How much of the colour of emphasis a face shows in an analysis: more than in the shading (see `FACE_TINT_WEIGHT`),
 * as the analysis's colours are flat and strong.
 */
export const ANALYSIS_TINT_WEIGHT = 0.45;

/**
 * How much of the colour of emphasis a face shows in an analysis that is read by its contrast (zebra stripes, contour
 * lines, the sides of the faces): enough to tell the face, while dark and light stay apart.
 */
export const PATTERN_TINT_WEIGHT = 0.2;

/** The opacity of the ghost of a change in an analysis where the model lies in front of it. */
export const GHOST_ANALYSIS_BEHIND_OPACITY = 0.22;

// The control cage of a SubD (see `CageData`): its lines and dots are scaffolding over or beside the surface, in
// colours apart from the edges of the model, the slate of sketches and the colours of emphasis. The edges and dots of a
// cage carry their own colour and width when they are not emphasized (a style per kind of edge, a ring per tag of a
// vertex); emphasized ones take the colours and widths of emphasis, as everything else does. The colours of its smooth
// edges and of its plain dots follow the theme (see `ViewColors`).

/**
 * The colour of a semi-sharp edge at full sharpness: an orange; a lesser sharpness mixes it with the colour of smooth
 * edges.
 */
export const CAGE_SEMI_SHARP: Vec3 = rgb(0xf57c00);

/** The colour of a crease: a strong magenta, apart from the orange of semi-sharp edges and the red of errors. */
export const CAGE_CREASE: Vec3 = rgb(0xd0215f);

/** The colour of a boundary edge of an open cage: a teal, apart from the others and from the green of what is offered. */
export const CAGE_BOUNDARY: Vec3 = rgb(0x00897b);

/** The width of a smooth edge of a cage, in CSS pixels: a little above a plain edge of the model, which it lies among. */
export const CAGE_EDGE_WIDTH = 1.5;

/**
 * The width of the edges of a cage that are not smooth (creases, boundaries, semi-sharp ones at full sharpness), in
 * CSS pixels: wider than smooth ones, still below the width of emphasis.
 */
export const CAGE_STRONG_EDGE_WIDTH = 2;

/**
 * The width of emphasized edges of a cage, in CSS pixels: wider than any plain edge of the cage, and wider than the
 * emphasis of the model's edges, as the cage's edges lie close together.
 */
export const CAGE_EMPHASIZED_EDGE_WIDTH = 3;

/**
 * The widths of the edges of a cage by emphasis: the entries without emphasis are those that a segment's own width
 * replaces, the others are the emphasized width.
 */
export const CAGE_EDGE_WIDTHS: EmphasisTable<number> = [
  CAGE_EDGE_WIDTH,
  CAGE_EDGE_WIDTH,
  CAGE_EMPHASIZED_EDGE_WIDTH,
  CAGE_EMPHASIZED_EDGE_WIDTH,
  CAGE_EMPHASIZED_EDGE_WIDTH,
  CAGE_EMPHASIZED_EDGE_WIDTH,
];

/**
 * The colour of what moves with the selection of a cage: that of the selection, which moves whole. The colours of a dot
 * and of an edge are mixed towards it by how much they take part, so that the influence of a soft selection fades out
 * from what is selected.
 */
export const CAGE_INFLUENCE: Vec3 = SELECTED;

/**
 * The width of an edge of a cage whose ends move with the selection whole, in CSS pixels: midway between a strong edge
 * and an emphasized one, so that it is seen that it moves and is not taken for a selected one. A lesser influence
 * lies between it and the edge's own width.
 */
export const CAGE_INFLUENCED_EDGE_WIDTH = (CAGE_STRONG_EDGE_WIDTH + CAGE_EMPHASIZED_EDGE_WIDTH) / 2;

/** The factor on the opacity of an element of a cage that is the image of a symmetry: dimmed, but still found. */
export const CAGE_IMAGE_OPACITY = 0.35;

/** The diameter of the dot of a plain vertex of a cage, in CSS pixels. */
export const CAGE_DOT_WIDTH = 5;

/**
 * The diameter of the dot of a vertex that moves with the selection whole, in CSS pixels: twice that of a plain one, still
 * smaller than an emphasized one. A lesser influence lies between it and the plain dot.
 */
export const CAGE_INFLUENCED_DOT_WIDTH = 2 * CAGE_DOT_WIDTH;

/**
 * How far a ring that marks a tag of a vertex reaches beyond the next smaller dot on each side, in CSS pixels: wide
 * enough to be seen as a ring at the smallest zoom, narrow enough that three rings stay below the width of an
 * emphasized dot.
 */
export const CAGE_MARK_RING = 1.5;

/** A tag of a vertex and the ring that marks it (see `CAGE_VERTEX_MARKS`). */
export interface CageVertexMark {
  /** The bit of the tag (see `CAGE_VERTEX_CORNER`). */
  readonly flag: number;
  readonly color: Vec3;
  /** The diameter of the ring, in CSS pixels. */
  readonly width: number;
}

/**
 * The marks of the tags of a vertex, the outermost first: each tag draws its own ring around the dot, the largest ring
 * outermost, so that a vertex with several tags shows each and no tag hides another. A plain dot is the innermost;
 * every ring is two `CAGE_MARK_RING` (one on each side) wider than the next smaller one.
 */
export const CAGE_VERTEX_MARKS: readonly CageVertexMark[] = [
  { flag: CAGE_VERTEX_ON_PLANE, color: rgb(0x1e88e5), width: CAGE_DOT_WIDTH + 6 * CAGE_MARK_RING },
  { flag: CAGE_VERTEX_CORNER, color: CAGE_CREASE, width: CAGE_DOT_WIDTH + 4 * CAGE_MARK_RING },
  { flag: CAGE_VERTEX_FROZEN, color: rgb(0x8d99a6), width: CAGE_DOT_WIDTH + 2 * CAGE_MARK_RING },
];

/**
 * The diameter of an emphasized dot of a cage's vertex, in CSS pixels: twice the pick radius of a vertex, so that the
 * dot shows what a click takes, and larger than the largest ring.
 */
export const CAGE_DOT_EMPHASIZED_WIDTH = 16;

/** The widths of the dots of a cage by emphasis: as for the edges, a dot's own width replaces the plain ones. */
export const CAGE_DOT_WIDTHS: EmphasisTable<number> = [
  CAGE_DOT_WIDTH,
  CAGE_DOT_WIDTH,
  CAGE_DOT_EMPHASIZED_WIDTH,
  CAGE_DOT_EMPHASIZED_WIDTH,
  CAGE_DOT_EMPHASIZED_WIDTH,
  CAGE_DOT_EMPHASIZED_WIDTH,
];

/** No colour at all: a fill that does not show. */
const CLEAR: Rgba = [0, 0, 0, 0];

/**
 * The fill of a face of a cage that is emphasized where the faces are not drawn (the displays that show the surface):
 * as the fill of an emphasized sketch region, none without emphasis and for the dimmed images.
 */
export const CAGE_FACE_FILL: EmphasisTable<Rgba> = [
  CLEAR,
  CLEAR,
  REGION_OFFERED,
  REGION_HOVER,
  REGION_SELECTED,
  REGION_ERROR,
];

/** The colours by which the themes differ, from which `viewColors` makes the tables of the view. */
interface ThemeBase {
  /** The background at the top and at the bottom of the view, between which it runs as a gradient. */
  readonly backgroundTop: Vec3;
  readonly backgroundBottom: Vec3;
  /** Faded lines: near the background, so that they recede. */
  readonly faded: Vec3;
  /** The plain edges of a model without faces, which lie on the background. */
  readonly bareEdge: Vec3;
  /**
   * Plain sketch curves: a slate, distinct from the edges of the model. It reads on the background and on a light face
   * alike, as the curves lie on either.
   */
  readonly sketch: Vec3;
  /** The origin, of the world and of a sketch: red, so that it stands out from model and sketch. */
  readonly origin: Vec3;
  /** The edges of a ghost: a tone of `GHOST_COLOR` that stands out from the ghost and from the background. */
  readonly ghostEdge: Vec3;
  /** The edges of the context: a tone of `CONTEXT_COLOR` that stands out from the background. */
  readonly contextEdge: Vec3;
  /**
   * The faces of the view selector: a slate grey between the borders and the background, so that the faces read as
   * panes of glass on the background and over the model alike.
   */
  readonly selector: Vec3;
  /** A smooth edge of a cage: a muted slate blue, nearer to the background than the edges, so that the cage recedes. */
  readonly cageSmooth: Vec3;
  /** The dot of a vertex of a cage: a slate that stands out from the background more than the edges it joins. */
  readonly cageDot: Vec3;
}

/** The colours of the view in a theme: those that lie on its background, and the background. */
export interface ViewColors {
  readonly backgroundTop: Vec3;
  readonly backgroundBottom: Vec3;
  /**
   * The background in one colour, which every frame is cleared to: what the basic rendering shows, and what the full
   * rendering shows until the program of the gradient is ready. Mixed from the ends of the gradient as the gradient
   * mixes them, in sRGB.
   */
  readonly backgroundPlain: Vec3;
  /** The tints mixed into a face's shaded colour, by emphasis (none: no tint; faded: the background, so it recedes). */
  readonly faceTint: EmphasisTable<Vec3>;
  /** The model's edges on its faces, by emphasis: the plain colour, or that of the emphasis. */
  readonly edges: EmphasisTable<Rgba>;
  /** The model's edges by emphasis where its faces are not drawn, so that the edges lie on the background. */
  readonly bareEdges: EmphasisTable<Rgba>;
  /** The fill of sketch regions by emphasis: barely visible when plain, less when faded, clear when emphasized. */
  readonly regionFill: EmphasisTable<Rgba>;
  /** The stroke of sketch curves and the dots of vertices by emphasis: plain, or the colour of the emphasis. */
  readonly sketchStroke: EmphasisTable<Vec3>;
  readonly origin: Vec3;
  readonly ghostEdge: Rgba;
  readonly contextEdge: Rgba;
  readonly selector: Vec3;
  /** The borders of the selector's faces: as the edges of a model without faces, since they too cross the background. */
  readonly selectorOutline: Vec3;
  readonly cageSmooth: Vec3;
  readonly cageDot: Vec3;
}

/** The colours of the view made from those by which a theme differs. */
function viewColors(base: ThemeBase): ViewColors {
  const { backgroundTop, backgroundBottom, faded, sketch } = base;
  return {
    backgroundTop,
    backgroundBottom,
    backgroundPlain: lerp(backgroundBottom, backgroundTop, BACKGROUND_PLAIN_SHARE),
    faceTint: [[0, 0, 0], backgroundTop, OFFERED, HOVER, SELECTED, ERROR],
    edges: opaque([EDGE, faded, OFFERED, HOVER, SELECTED, ERROR]),
    bareEdges: opaque([base.bareEdge, faded, OFFERED, HOVER, SELECTED, ERROR]),
    regionFill: [
      [...sketch, REGION_OPACITY],
      [...sketch, REGION_FADED_OPACITY],
      REGION_OFFERED,
      REGION_HOVER,
      REGION_SELECTED,
      REGION_ERROR,
    ],
    sketchStroke: [sketch, faded, OFFERED, HOVER, SELECTED, ERROR],
    origin: base.origin,
    ghostEdge: [...base.ghostEdge, GHOST_EDGE_OPACITY],
    contextEdge: [...base.contextEdge, CONTEXT_EDGE_OPACITY],
    selector: base.selector,
    selectorOutline: base.bareEdge,
    cageSmooth: base.cageSmooth,
    cageDot: base.cageDot,
  };
}

/**
 * The colours of the view by theme. The background of the light theme is a cool light grey-blue at the top, like a
 * studio wall in the distance, and nearly white at the bottom, like a lit studio floor; that of the dark theme is the
 * same room at night, a dark slate that is lighter at the bottom. What is dark on the one is light on the other, in the
 * same hue.
 */
export const VIEW_COLORS: Readonly<Record<Theme, ViewColors>> = {
  light: viewColors({
    backgroundTop: rgb(0xcfd8e4),
    backgroundBottom: rgb(0xfbfcfd),
    faded: [0.66, 0.71, 0.78],
    bareEdge: EDGE,
    sketch: rgb(0x3d4b63),
    origin: rgb(0xd1242f),
    ghostEdge: rgb(0x06756b),
    contextEdge: rgb(0x6b7480),
    selector: rgb(0x4a5568),
    cageSmooth: rgb(0x5f6f8f),
    cageDot: rgb(0x2f3b52),
  }),
  dark: viewColors({
    backgroundTop: rgb(0x1b212a),
    backgroundBottom: rgb(0x333c48),
    faded: rgb(0x56616f),
    bareEdge: rgb(0xc6cfdb),
    sketch: rgb(0x6a8cc4),
    origin: rgb(0xf0525c),
    ghostEdge: rgb(0x12a797),
    contextEdge: rgb(0x8f9aa8),
    selector: rgb(0xa3b1c6),
    cageSmooth: rgb(0x8596b8),
    cageDot: rgb(0xd5deec),
  }),
};

/**
 * The CSS colour of a plain sketch region in a theme, for what the UI fills on the overlay, so that a region shows
 * alike on the overlay and in the view.
 */
export function regionFillCssColor(theme: Theme): string {
  const [[r, g, b, opacity]] = VIEW_COLORS[theme].regionFill;
  return cssColor([r, g, b], opacity);
}

/** The CSS colour of the origin in a theme, for the origin of a sketch, which the UI draws on the overlay. */
export function originCssColor(theme: Theme): string {
  return cssColor(VIEW_COLORS[theme].origin);
}
