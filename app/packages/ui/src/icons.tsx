// The icon set: SVG on a 24 × 24 grid. One rule of colour holds for every icon: grey (or the current colour) is what
// exists, the accent is what the command makes or changes.
// - Solids and planes are drawn in isometric projection (edges at 30° to the horizontal, equal lengths along x, y
//   and z) and lit from above: top face light, screen-left face mid, screen-right face dark, outlined in ink.
// - Sketch tools and constraints are flat: reference geometry thin and grey, the created or constrained entity wide and
//   in the accent, points as discs in ink with a halo in the colour of the ground.
// - The controls of the title bar, the views, the feature tree and the debugger are lines in the current colour, so
//   that they also work on the dark title bar, with at most one accent.
// - The operations of features on bodies are flat Venn diagrams: the bodies as circles, the result filled in the
//   accent.
// - A standard view shows the cube with the face it looks at in the middle tone of the accent, whatever its lighting.
// - A preview mode shows the cube as it is shown then: grey without the change, in the accent with it, as a ghost dashed
//   in the teal of the ghosts in the 3D view.
// - Analyses that colour or mark the model (zebra stripes, contour lines, the sides of the faces, curvature, comb) are
//   flat, what the analysis shows in the accent.
// - States have the colours of states in the whole application (confirm, cancel or error, warning).
// The coordinates in the bodies are the artwork; the colours and widths the set shares are the constants below. The
// bodies are constant markup of this module, never user data.
import { memo } from 'react';

// The colours are variables of the style, which gives each its value in the light and in the dark theme; the ones that
// are the same in both are written out. Every colour is either that of lines and marks or that of faces: on a light
// ground faces are pale and lines dark, on a dark ground faces are deep and lines bright. A line drawn in the colour of
// a face, or a mark filled with one, would be lost in one of the themes; only shading within a face is drawn so.

/** The accent colour of the icons: what a command makes or changes. */
const A = 'var(--icon-accent)';

/** The outlines of solids and planes, and the dots of points: a slate, softer than the text. */
const INK = 'var(--icon-ink)';

/** The top face of existing geometry: the lightest of the three greys of faces, lit from above. */
const GREY_LIGHT = 'var(--icon-grey-light)';

/** The screen-left face of existing geometry: the middle grey. */
const GREY_MID = 'var(--icon-grey-mid)';

/** The screen-right face of existing geometry: the darkest grey, turned away from the light. */
const GREY_DARK = 'var(--icon-grey-dark)';

/** The top face of the geometry a command makes, and the fill of flat shapes: the lightest accent of faces. */
const ACCENT_LIGHT = 'var(--icon-accent-light)';

/** The screen-left face of the geometry a command makes: a middle tone of the accent. */
const ACCENT_MID = 'var(--icon-accent-mid)';

/** The screen-right face of the geometry a command makes: a dark tone of the accent. */
const ACCENT_DARK = 'var(--icon-accent-dark)';

/** The light faces of a ghost: the lightest tone for faces of the teal the 3D view draws a ghost in. */
const GHOST_LIGHT = 'var(--icon-ghost-light)';

/** The face of a ghost turned away from the light: a middle tone of that teal. */
const GHOST_MID = 'var(--icon-ghost-mid)';

/** The dashed outline of a ghost: the tone of that teal that stands out most. */
const GHOST_LINE = 'var(--icon-ghost-line)';

/** Reference geometry of sketch icons (what a sketch command starts from): a grey between ink and the ground. */
const REFERENCE = 'var(--icon-reference)';

/** Guides (radii, construction lines, projection rays): nearer to the ground than reference geometry, to stay behind it. */
const GUIDE = 'var(--icon-guide)';

/** The halo around points and the symbols on coloured badges: the ground of the panels. */
const PAPER = 'var(--icon-paper)';

/** Colour of icons that confirm. */
const OK = 'var(--ok)';

/** Colour of icons that cancel or warn of an error. */
const ERR = 'var(--err)';

/** Colour of warnings. */
const WARN = 'var(--warn)';

/** The fill of the warning triangle: a yellow light enough for the dark mark on it, in every theme. */
const WARN_FILL = '#f5c542';

/** The mark on the warning triangle: a dark slate, in every theme, as the yellow under it is the same in all. */
const WARN_MARK = '#2a3442';

/** The reflection of a light on a glossy face: white, in every theme. */
const HIGHLIGHT = '#ffffff';

/** The width of lines in the current colour, in units of the grid: a little over a pixel at the sizes of the app. */
const LINE_WIDTH = 1.6;

/** The width of the outlines of solids and planes: thinner than lines, so that small faces keep their colour. */
const OUTLINE = 1.1;

/** The width of what a sketch command creates: wider than reference geometry, so that it reads first. */
const ACTION = 1.9;

/** The width of guides: the thinnest line of the set. */
const GUIDE_WIDTH = 1;

/** The rim of the parts of a mate: as wide as their fill stays visible inside it at 16 px. */
const PART_RIM = 1.4;

/** A sheet and its copy in front of it in the accent: what Copy puts on the clipboard, and a copy of a component. */
const COPY =
  `<rect x="4" y="4" width="11" height="11" rx="1.5"/>` +
  `<rect x="9" y="9" width="11" height="11" rx="1.5" fill="${ACCENT_LIGHT}" stroke="${A}"/>`;

const BODIES = {
  // A sheet and its copy (see `COPY`).
  copy: COPY,
  // A clipboard, the sheet on it in the accent: what Paste takes from the clipboard.
  paste:
    `<rect x="5" y="4" width="14" height="17" rx="1.5"/>` +
    `<path d="M9 4V2.6H15V4"/>` +
    `<path d="M8.5 10H15.5M8.5 13.5H15.5M8.5 17H12.5" stroke="${A}"/>`,
  new:
    `<path d="M6 3h7.5L18 7.5V20a1 1 0 0 1-1 1H6a1 1 0 0 1-1-1V4a1 1 0 0 1 1-1z"/><path d="M13 3v5h5"/>` +
    `<path d="M11.5 11.5v6M8.5 14.5h6" stroke="${A}" stroke-width="1.8"/>`,
  open:
    `<path d="M3.5 18.5V5.5a1 1 0 0 1 1-1h4.2l2 2h7.3a1 1 0 0 1 1 1V10"/>` +
    `<path d="M3.5 18.5l3-7.2a1 1 0 0 1 .92-.6H21l-3.1 7.2a1 1 0 0 1-.92.6z" fill="${ACCENT_LIGHT}" stroke="` +
    `currentColor"/>`,
  save:
    `<path d="M4 5a1 1 0 0 1 1-1h11.5L20 7.5V19a1 1 0 0 1-1 1H5a1 1 0 0 1-1-1z"/><path d="M8 4v4.5h7V4"/>` +
    `<path d="M7.5 20v-6h9v6" fill="${A}" stroke="${A}"/>`,
  download:
    `<path d="M4.5 14.5v4a1.5 1.5 0 0 0 1.5 1.5h12a1.5 1.5 0 0 0 1.5-1.5v-4"/>` +
    `<path d="M12 4v11M7.5 10.5L12 15l4.5-4.5" stroke="${A}" stroke-width="1.8"/>`,
  exportStep:
    `<path d="M13 20.5H5.5a1 1 0 0 1-1-1v-15a1 1 0 0 1 1-1H13l4.5 4.5v4"/><path d="M12.5 3.5V8h5"/>` +
    `<path d="M10.5 16h10M17 12.5l3.5 3.5-3.5 3.5" stroke="${A}" stroke-width="1.8"/>`,
  // The file of exportStep with its arrow turned: it leads from another system into the file.
  importStep:
    `<path d="M13 20.5H5.5a1 1 0 0 1-1-1v-15a1 1 0 0 1 1-1H13l4.5 4.5v4"/><path d="M12.5 3.5V8h5"/>` +
    `<path d="M20.5 16h-10M14 12.5l-3.5 3.5 3.5 3.5" stroke="${A}" stroke-width="1.8"/>`,
  // The file and the arrow of exportStep, with a strip of three triangles of a mesh in the file.
  exportStl:
    `<path d="M13 20.5H5.5a1 1 0 0 1-1-1v-15a1 1 0 0 1 1-1H13l4.5 4.5v4"/><path d="M12.5 3.5V8h5"/>` +
    `<path d="M6.25 13.5L8.13 9h3.74l1.88 4.5zM8.13 9L10 13.5L11.87 9" fill="${ACCENT_LIGHT}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10.5 16h10M17 12.5l3.5 3.5-3.5 3.5" stroke="${A}" stroke-width="1.8"/>`,
  undo: `<path d="M5 10h9.5a5 5 0 0 1 0 10H9"/><path d="M8.5 6.5L5 10l3.5 3.5"/>`,
  redo: `<path d="M19 10H9.5a5 5 0 0 0 0 10H15"/><path d="M15.5 6.5L19 10l-3.5 3.5"/>`,
  log:
    `<path d="M4 6h3M4 10.5h3M4 15h3M4 19.5h3" stroke="${A}" stroke-width="1.8"/>` +
    `<path d="M10 6h10M10 10.5h8M10 15h10M10 19.5h6"/>`,
  language: `<circle cx="12" cy="12" r="8.5"/><path d="M3.5 12h17M12 3.5c-3 3.2-3 13.8 0 17m0-17c3 3.2 3 13.8 0 17"/>`,
  sketch:
    `<path d="M12 6L24.99 13.5L12 21L-0.99 13.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10.7 15.75L5.5 12.75L10.7 9.75L15.9 12.75L15.9 12.75C17.33 13.58 17.33 14.92 15.9 15.75` +
    `C14.46 16.58 12.14 16.58 10.7 15.75" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M10.7 15.75L5.5 12.75L10.7 9.75L15.9 12.75L15.9 12.75C17.33 13.58 17.33 14.92 15.9 15.75` +
    `C14.46 16.58 12.14 16.58 10.7 15.75Z" fill="${ACCENT_LIGHT}" stroke="none" opacity="0.6"/>` +
    `<path d="M10.7 15.75L5.5 12.75L10.7 9.75L15.9 12.75L15.9 12.75C17.33 13.58 17.33 14.92 15.9 15.75` +
    `C14.46 16.58 12.14 16.58 10.7 15.75" stroke="${A}" stroke-width="${ACTION}"/>`,
  // The plane of a sketch with its closed curve, smaller, and a chain link above it in the accent: a linked copy of a
  // sketch, which shows the geometry of another and follows it.
  linkedSketch:
    `<path d="M10 10L19.53 15.5L10 21L0.47 15.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9 17.6L5.2 15.4L9 13.2L12.8 15.4C13.85 16 13.85 17 12.8 17.6C11.75 18.2 10.05 18.2 9 17.6Z"` +
    ` fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M15.6 8.4L14.4 9.6A2.3 2.3 0 0 1 11.15 6.35L12.35 5.15" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M17.65 6.35L18.85 5.15A2.3 2.3 0 0 0 15.6 1.9L14.4 3.1" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M14.3 7.7L16.9 5.1" stroke="${A}" stroke-width="${ACTION}"/>`,
  // The two halves of a chain link pulled apart, and in the accent the break between them: what follows other geometry
  // no longer does.
  breakLink:
    `<path d="M11.6 16.2L8.8 19A3.6 3.6 0 0 1 3.7 13.9L6.5 11.1" stroke="currentColor" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M12.4 7.8L15.2 5A3.6 3.6 0 0 1 20.3 10.1L17.5 12.9" stroke="currentColor"` +
    ` stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M7.6 7.6L5.6 5.6M16.4 16.4L18.4 18.4" stroke="${A}" stroke-width="${ACTION}"/>`,
  // A small plane of a sketch with its closed curve in grey, an arrow, and the same plane larger in the accent where
  // the arrow points: a sketch moved, copied or linked by a rigid motion.
  transformSketch:
    `<path d="M6 13L11.2 16L6 19L0.8 16Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.4 17.1L3.2 16L5.4 14.9L7.6 16C8.15 16.3 8.15 16.8 7.6 17.1C7 17.4 6 17.4 5.4 17.1Z"` +
    ` stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9.5 12.2L13.5 9.9M11.3 9.85L13.5 9.9L12.45 11.85" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M16 2L23.79 6.5L16 11L8.21 6.5Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M15.1 8.1L11.8 6.5L15.1 4.9L18.4 6.5C19.2 6.95 19.2 7.65 18.4 8.1C17.5 8.55 16 8.55 15.1 8.1Z"` +
    ` stroke="${A}" stroke-width="${ACTION}"/>`,
  // A plane of the part and a curve that leaves it into space, its height dropped to the plane.
  spatialSketch:
    `<path d="M12 11L21.53 16.5L12 22L2.47 16.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.6 14L14.6 3" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.2 1.2"/>` +
    `<path d="M6.8 16.5C13.73 16.5 9.4 5 14.6 3" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="6.8" cy="16.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="14.6" cy="3" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A grey block, a curve of a sketch above it, and its image on the top of the block, the projection rays dropped
  // from its ends: the curve the command makes lies on the faces below the sketch.
  projectCurve:
    `<path d="M12 6L20.66 11L12 16L3.34 11Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 11L12 16L12 21.5L3.34 16.5Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 11L12 16L12 21.5L20.66 16.5Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 6L20.66 11L20.66 16.5L12 21.5L3.34 16.5L3.34 11Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 11L12 16L20.66 11M12 16L12 21.5" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M7.32 4.5L7.32 9.5M16.68 7.5L16.68 12.5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.2 1.2"/>` +
    `<path d="M7.32 4.5C15.46 3.2 8.54 8.8 16.68 7.5" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M7.32 9.5C15.46 8.2 8.54 13.8 16.68 12.5" stroke="${A}" stroke-width="${ACTION}"/>`,
  // The input curve, and the edited curve over its control polygon, pulled up by the control point that was moved.
  editCurve:
    `<path d="M3 18.5Q12 14 21 18.5" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3 18.5L12 3.5L21 18.5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<path d="M3 18.5Q12 3.5 21 18.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M12 9.7V8" stroke="${A}" stroke-width="1.3"/>` +
    `<path d="M12 6L13.6 8.4L10.4 8.4Z" fill="${A}" stroke="none"/>` +
    `<circle cx="3" cy="18.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="21" cy="18.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="12" cy="3.5" r="2.2" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A curved sheet, bent like a cylinder, and a curve drawn on it, which follows its bend.
  surfaceSketch:
    `<path d="M3 9C3 5 9 3.5 12 6.5C15 9.5 21 8 21 4L21 15C21 19 15 20.5 12 17.5C9 14.5 3 16 3 20Z"` +
    ` fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6.5 15.5C8.5 11.5 10.5 10.5 12 12C13.5 13.5 15.5 12.5 17.5 8.5" stroke="${A}"` +
    ` stroke-width="${ACTION}"/>` +
    `<circle cx="6.5" cy="15.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="17.5" cy="8.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // The curved sheet of the Surface Sketch, split along a curve across it into a light and a darker piece.
  splitLine:
    `<path d="M3 9C3 5 9 3.5 12 6.5C15 9.5 21 8 21 4L21 9.5C21 13.5 15 15 12 12C9 9 3 10.5 3 14.5Z"` +
    ` fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3 14.5C3 10.5 9 9 12 12C15 15 21 13.5 21 9.5L21 15C21 19 15 20.5 12 17.5C9 14.5 3 16 3 20Z"` +
    ` fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M3 9C3 5 9 3.5 12 6.5C15 9.5 21 8 21 4L21 15C21 19 15 20.5 12 17.5C9 14.5 3 16 3 20Z"` +
    ` stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3 14.5C3 10.5 9 9 12 12C15 15 21 13.5 21 9.5" stroke="${A}" stroke-width="${ACTION}"/>`,
  // A sheet rolled round on the left and laid flat on the right; the arrow runs from the roll to the flat.
  unwrap:
    `<path d="M3.5 19.5V10A3.25 3.25 0 0 1 10 10V19.5" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M13.5 19.5H21V11H13.5Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9 5H18.5M16 2.5L18.5 5L16 7.5" stroke="${A}" stroke-width="${ACTION}"/>`,
  // The same sheet; the arrow runs from the flat back to the roll.
  wrap:
    `<path d="M3.5 19.5V10A3.25 3.25 0 0 1 10 10V19.5" fill="${GREY_LIGHT}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M13.5 19.5H21V11H13.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18.5 5H9M11.5 2.5L9 5L11.5 7.5" stroke="${A}" stroke-width="${ACTION}"/>`,
  // A sheet laid flat, tinted warm towards its right where the flat changes it most.
  strainTint:
    `<path d="M4 6H20V18H4Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M10 6H20V18H10Z" fill="${WARN_FILL}" stroke="none" opacity="0.55"/>` +
    `<path d="M15 6H20V18H15Z" fill="${WARN_FILL}" stroke="none"/>` +
    `<path d="M4 6H20V18H4Z" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  // The same sheet seen at a corner whose angle the flat changes: the corner with its angle, the change in the accent.
  strainTintAngles:
    `<path d="M4 18H20V6Z" fill="${WARN_FILL}" stroke="none" opacity="0.55"/>` +
    `<path d="M4 18H20V6Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M13 18A9 9 0 0 1 11.4 13" stroke="${A}" stroke-width="${ACTION}"/>`,
  exitSketch:
    `<path d="M10.5 3L23.49 10.5L10.5 18L-2.49 10.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.2 12.75L4 9.75L9.2 6.75L14.4 9.75L14.4 9.75C15.83 10.58 15.83 11.92 14.4 12.75` +
    `C12.96 13.58 10.64 13.58 9.2 12.75Z" fill="${ACCENT_LIGHT}" stroke="none" opacity="0.6"/>` +
    `<path d="M9.2 12.75L4 9.75L9.2 6.75L14.4 9.75L14.4 9.75C15.83 10.58 15.83 11.92 14.4 12.75` +
    `C12.96 13.58 10.64 13.58 9.2 12.75" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="17.5" cy="17.5" r="5.2" fill="${OK}" stroke="${PAPER}" stroke-width="1.2"/>` +
    `<path d="M15 17.6l1.8 1.8 3.4-3.6" stroke="${PAPER}" stroke-width="1.7"/>`,
  extrude:
    `<path d="M12 11.08L23.15 17.52L12 23.96L0.85 17.52Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 7.86L18.37 11.54L12 15.22L5.63 11.54Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M5.63 11.54L12 15.22L12 21.2L5.63 17.52Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M18.37 11.54L12 15.22L12 21.2L18.37 17.52Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 7.86L18.37 11.54L18.37 17.52L12 21.2L5.63 17.52L5.63 11.54Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.63 11.54L12 15.22L18.37 11.54M12 15.22L12 21.2" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 10.53L12 8.39" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M12 5.19L14.1 8.79L9.9 8.79Z" fill="${A}" stroke="none"/>`,
  revolve:
    `<path d="M19.59 16.4C19.59 17.56 18.79 18.68 17.37 19.5L17.37 12C18.79 11.18 19.59 10.06 19.59 8.9Z"` +
    ` fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M6.63 19.5C5.21 18.68 4.41 17.56 4.41 16.4L4.41 8.9C4.41 10.06 5.21 11.18 6.63 12Z"` +
    ` fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M12 16.4L17.37 19.5L17.37 12L12 8.9Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M12 16.4L6.63 19.5L6.63 12L12 8.9Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 8.9L6.63 12C3.67 10.29 3.67 7.51 6.63 5.8C9.6 4.09 14.4 4.09 17.37 5.8` +
    `C20.33 7.51 20.33 10.29 17.37 12Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M19.59 8.9L19.59 16.4C19.59 17.56 18.79 18.68 17.37 19.5L12 16.4L6.63 19.5` +
    `C5.21 18.68 4.41 17.56 4.41 16.4L4.41 8.9" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.37 19.5L17.37 12L12 8.9L6.63 12L6.63 19.5M12 16.4L12 8.9M6.63 12C3.67 10.29 3.67 7.51 6.63 5.8` +
    `C9.6 4.09 14.4 4.09 17.37 5.8C20.33 7.51 20.33 10.29 17.37 12" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 8L12 5.1" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>`,
  sweep:
    `<path d="M7.41 17.15C8.63 16.45 10.28 16.05 12 16.05L12 10.45C10.28 10.45 8.63 10.85 7.41 11.55Z"` +
    ` fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 16.05C13.72 16.05 15.37 16.45 16.59 17.15L16.59 11.55C15.37 10.85 13.72 10.45 12 10.45Z"` +
    ` fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M7.41 17.15L3.43 14.85L3.43 9.25L7.41 11.55Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M16.59 17.15L20.57 14.85L20.57 9.25L16.59 11.55Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M7.41 11.55C9.95 10.09 14.05 10.09 16.59 11.55L20.57 9.25C15.84 6.52 8.16 6.52 3.43 9.25Z"` +
    ` fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.43 9.25L3.43 14.85L7.41 17.15C9.95 15.69 14.05 15.69 16.59 17.15L20.57 14.85L20.57 9.25` +
    `C15.84 6.52 8.16 6.52 3.43 9.25" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M7.41 17.15L7.41 11.55C9.95 10.09 14.05 10.09 16.59 11.55L16.59 17.15M16.59 11.55L20.57 9.25"` +
    ` stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  // A frustum lofted from a large square section below to a small one above.
  loft:
    `<path d="M12 4.5L16.33 7L12 9.5L7.67 7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 17L12 22L12 9.5L7.67 7Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M12 22L20.66 17L16.33 7L12 9.5Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 4.5L16.33 7L20.66 17L12 22L3.34 17L7.67 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M7.67 7L12 9.5L16.33 7M12 9.5L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  boolean:
    `<path d="M8.06 5.98L15.85 10.48L10.22 13.73L2.43 9.23Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M2.43 9.23L10.22 13.73L10.22 20.23L2.43 15.73Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M15.85 10.48L10.22 13.73L10.22 20.23L15.85 16.98Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M8.06 5.98L15.85 10.48L15.85 16.98L10.22 20.23L2.43 15.73L2.43 9.23Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M2.43 9.23L10.22 13.73L15.85 10.48M10.22 13.73L10.22 20.23" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M19.48 8.43C19.48 9.83 17.51 10.97 15.07 10.97C12.64 10.97 10.67 9.83 10.67 8.43L10.67 17.93` +
    `L10.67 17.93C10.67 19.33 12.64 20.47 15.07 20.47C17.51 20.47 19.48 19.33 19.48 17.93Z" fill="${ACCENT_MID}"` +
    ` stroke="none"/><path d="M18.19 10.23C16.47 11.22 13.68 11.22 11.96 10.23C10.23 9.23 10.23 7.62 11.96 6.62` +
    `C13.68 5.63 16.47 5.63 18.19 6.62C19.91 7.62 19.91 9.23 18.19 10.23Z" fill="${ACCENT_LIGHT}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10.67 8.43C10.67 9.83 12.64 10.97 15.07 10.97C17.51 10.97 19.48 9.83 19.48 8.43L19.48 17.93` +
    `C19.48 19.33 17.51 20.47 15.07 20.47C12.64 20.47 10.67 19.33 10.67 17.93Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  mirror:
    `<path d="M7.54 2.91L12.79 5.94L6.75 9.42L1.5 6.39Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M1.5 6.39L6.75 9.42L6.75 15.49L1.5 12.45Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M12.79 5.94L6.75 9.42L6.75 15.49L12.79 12Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M7.54 2.91L12.79 5.94L12.79 12L6.75 15.49L1.5 12.45L1.5 6.39Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M1.5 6.39L6.75 9.42L12.79 5.94M6.75 9.42L6.75 15.49" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M16.99 14.42L7.01 20.18L7.01 9.58L16.99 3.82Z" fill="${GREY_LIGHT}" fill-opacity="0.7"` +
    ` stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.25 8.51L22.5 11.55L16.46 15.03L11.21 12Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M11.21 12L16.46 15.03L16.46 21.09L11.21 18.06Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M22.5 11.55L16.46 15.03L16.46 21.09L22.5 17.61Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M17.25 8.51L22.5 11.55L22.5 17.61L16.46 21.09L11.21 18.06L11.21 12Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11.21 12L16.46 15.03L22.5 11.55M16.46 15.03L16.46 21.09" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  linearPattern:
    `<path d="M4.20 3.00L7.32 4.80L4.20 6.60L1.08 4.80Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M1.08 4.80L4.20 6.60L4.20 10.20L1.08 8.40Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M7.32 4.80L4.20 6.60L4.20 10.20L7.32 8.40Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M4.20 3.00L7.32 4.80L7.32 8.40L4.20 10.20L1.08 8.40L1.08 4.80Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M1.08 4.80L4.20 6.60L7.32 4.80M4.20 6.60L4.20 10.20" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M11.13 7.00L14.25 8.80L11.13 10.60L8.01 8.80Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M8.01 8.80L11.13 10.60L11.13 14.20L8.01 12.40Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M14.25 8.80L11.13 10.60L11.13 14.20L14.25 12.40Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M11.13 7.00L14.25 8.80L14.25 12.40L11.13 14.20L8.01 12.40L8.01 8.80Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.01 8.80L11.13 10.60L14.25 8.80M11.13 10.60L11.13 14.20" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18.06 11.00L21.17 12.80L18.06 14.60L14.94 12.80Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M14.94 12.80L18.06 14.60L18.06 18.20L14.94 16.40Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M21.17 12.80L18.06 14.60L18.06 18.20L21.17 16.40Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M18.06 11.00L21.17 12.80L21.17 16.40L18.06 18.20L14.94 16.40L14.94 12.80Z"` +
    ` stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M14.94 12.80L18.06 14.60L21.17 12.80M18.06 14.60L18.06 18.20" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  circularPattern:
    `<path d="M12 1.5L12 22.5" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<ellipse cx="12" cy="13" rx="8.2" ry="4.7" stroke="${REFERENCE}" stroke-width="${OUTLINE}"` +
    ` stroke-dasharray="1.4 1.2"/>` +
    `<path d="M12.00 5.40L14.51 6.85L12.00 8.30L9.49 6.85Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M9.49 6.85L12.00 8.30L12.00 11.20L9.49 9.75Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M14.51 6.85L12.00 8.30L12.00 11.20L14.51 9.75Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12.00 5.40L14.51 6.85L14.51 9.75L12.00 11.20L9.49 9.75L9.49 6.85Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.49 6.85L12.00 8.30L14.51 6.85M12.00 8.30L12.00 11.20" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.80 10.10L6.31 11.55L3.80 13.00L1.29 11.55Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M1.29 11.55L3.80 13.00L3.80 15.90L1.29 14.45Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M6.31 11.55L3.80 13.00L3.80 15.90L6.31 14.45Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M3.80 10.10L6.31 11.55L6.31 14.45L3.80 15.90L1.29 14.45L1.29 11.55Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M1.29 11.55L3.80 13.00L6.31 11.55M3.80 13.00L3.80 15.90" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M20.20 10.10L22.71 11.55L20.20 13.00L17.69 11.55Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M17.69 11.55L20.20 13.00L20.20 15.90L17.69 14.45Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M22.71 11.55L20.20 13.00L20.20 15.90L22.71 14.45Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M20.20 10.10L22.71 11.55L22.71 14.45L20.20 15.90L17.69 14.45L17.69 11.55Z"` +
    ` stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.69 11.55L20.20 13.00L22.71 11.55M20.20 13.00L20.20 15.90" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12.00 14.80L14.51 16.25L12.00 17.70L9.49 16.25Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M9.49 16.25L12.00 17.70L12.00 20.60L9.49 19.15Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M14.51 16.25L12.00 17.70L12.00 20.60L14.51 19.15Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12.00 14.80L14.51 16.25L14.51 19.15L12.00 20.60L9.49 19.15L9.49 16.25Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.49 16.25L12.00 17.70L14.51 16.25M12.00 17.70L12.00 20.60" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  massProperties:
    `<path d="M12.00 4.00L18.93 8.00L12.00 12.00L5.07 8.00Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.07 8.00L12.00 12.00L12.00 20.00L5.07 16.00Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M18.93 8.00L12.00 12.00L12.00 20.00L18.93 16.00Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12.00 4.00L18.93 8.00L18.93 16.00L12.00 20.00L5.07 16.00L5.07 8.00Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.07 8.00L12.00 12.00L18.93 8.00M12.00 12.00L12.00 20.00" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 12L19.36 16.25" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M21.53 17.50L18.66 17.46L20.06 15.04Z" fill="${A}" stroke="none"/>` +
    `<path d="M12 12L4.64 16.25" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M2.47 17.50L3.94 15.04L5.34 17.46Z" fill="${A}" stroke="none"/>` +
    `<path d="M12 12L12.00 4.50" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M12.00 2.00L13.40 4.50L10.60 4.50Z" fill="${A}" stroke="none"/>` +
    `<circle cx="12" cy="12" r="2" fill="${A}" stroke="${PAPER}" stroke-width="${OUTLINE}"/>`,
  interference:
    `<path d="M9.29 6.47L15.00 9.77L9.29 13.07L3.57 9.77Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.57 16.37L9.29 19.67L9.29 13.07L3.57 9.77Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M15.00 16.37L9.29 19.67L9.29 13.07L15.00 9.77Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M9.29 6.47L15.00 9.77L15.00 16.37L9.29 19.67L3.57 16.37L3.57 9.77ZM9.29 13.07L3.57 9.77` +
    `M9.29 13.07L15.00 9.77M9.29 13.07L9.29 19.67" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M14.71 4.33L20.43 7.63L14.71 10.93L9.00 7.63Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M9.00 14.23L14.71 17.53L14.71 10.93L9.00 7.63Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.43 14.23L14.71 17.53L14.71 10.93L20.43 7.63Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M14.71 4.33L20.43 7.63L20.43 14.23L14.71 17.53L9.00 14.23L9.00 7.63ZM14.71 10.93L9.00 7.63` +
    `M14.71 10.93L20.43 7.63M14.71 10.93L14.71 17.53" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12.14 8.12L15.00 9.77L11.86 11.59L9.00 9.94Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M9.00 14.23L11.86 15.88L11.86 11.59L9.00 9.94Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M15.00 14.06L11.86 15.88L11.86 11.59L15.00 9.77Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12.14 8.12L15.00 9.77L15.00 14.06L11.86 15.88L9.00 14.23L9.00 9.94ZM11.86 11.59L9.00 9.94` +
    `M11.86 11.59L15.00 9.77M11.86 11.59L11.86 15.88" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  xray:
    `<path d="M10 2.6L16.41 6.3L10 10L3.59 6.3Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.59 6.3L10 10L10 17.4L3.59 13.7Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M16.41 6.3L10 10L10 17.4L16.41 13.7Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M10 2.6L16.41 6.3L16.41 13.7L10 17.4L3.59 13.7L3.59 6.3Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.59 6.3L10 10L16.41 6.3M10 10L10 17.4" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="13" cy="13" r="5.6" fill="${ACCENT_LIGHT}" stroke="none" opacity="0.85"/>` +
    `<path d="M10 10L15 12.9M10 10L10 15.8M10 10L14.85 7.2M10 10L7.5 11.45" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" stroke-dasharray="1.4 1.2"/>` +
    `<circle cx="13" cy="13" r="5.6" stroke="${INK}" stroke-width="1.6"/>` +
    `<path d="M17 17L21.5 21.5" stroke="${INK}" stroke-width="2.6"/>`,
  equations:
    `<path d="M17.00 4.00L7.00 4.00L12.60 12.00L7.00 20.00L17.00 20.00" fill="none" stroke="${INK}"` +
    ` stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M17.00 4.00L17.00 6.60M17.00 20.00L17.00 17.40" fill="none" stroke="${A}" stroke-width="${LINE_WIDTH}"/>`,
  measure:
    `<path d="M12.00 6.80L18.41 10.50L12.00 14.20L5.59 10.50Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.59 10.50L12.00 14.20L12.00 21.60L5.59 17.90Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M18.41 10.50L18.41 17.90L12.00 21.60L12.00 14.20Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12.00 6.80L18.41 10.50L18.41 17.90L12.00 21.60L5.59 17.90L5.59 10.50Z" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.59 10.50L12.00 14.20L18.41 10.50M12.00 14.20L12.00 21.60" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.59 9.70L5.59 2.00M18.41 9.70L18.41 2.00" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.59 3.40L18.41 3.40" fill="none" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M5.59 3.40L8.19 1.90L8.19 4.90Z" fill="${A}" stroke="none"/>` +
    `<path d="M18.41 3.40L15.81 4.90L15.81 1.90Z" fill="${A}" stroke="none"/>`,
  section:
    `<path d="M12.80 4.40L16.71 6.65L9.60 10.76L5.70 8.50Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.70 8.50L9.60 10.76L9.60 18.95L5.70 16.70Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M16.71 6.65L16.71 14.85L9.60 18.95L9.60 10.76Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M12.80 4.40L16.71 6.65L16.71 14.85L9.60 18.95L5.70 16.70L5.70 8.50Z" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.70 8.50L9.60 10.76L16.71 6.65M9.60 10.76L9.60 18.95" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.98 4.44L17.98 15.59L8.33 21.17L8.33 10.02Z" fill="none" stroke="${A}" stroke-width="${LINE_WIDTH}"/>`,
  zebra:
    `<circle cx="12" cy="12" r="8.5" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.25 7.04L5.45 7.75L5.62 8.46L5.76 9.17L5.86 9.88L5.94 10.58L5.98 11.29L6.00 12.00L5.98 12.71L5.94 13.42L5.86 14.12L5.76 14.83L5.62 15.54L5.45 16.25L5.25 16.96L6.96 18.38L7.22 17.67L7.45 16.96L7.65 16.25L7.82 15.54L7.96 14.83L8.06 14.12L8.14 13.42L8.18 12.71L8.20 12.00L8.18 11.29L8.14 10.58L8.06 9.88L7.96 9.17L7.82 8.46L7.65 7.75L7.45 7.04L7.22 6.33L6.96 5.62Z" fill="${A}" stroke="none"/>` +
    `<path d="M8.87 4.92L9.16 5.62L9.42 6.33L9.65 7.04L9.85 7.75L10.02 8.46L10.16 9.17L10.26 9.88L10.34 10.58L10.38 11.29L10.40 12.00L10.38 12.71L10.34 13.42L10.26 14.12L10.16 14.83L10.02 15.54L9.85 16.25L9.65 16.96L9.42 17.67L9.16 18.38L8.87 19.08L10.75 19.79L11.07 19.08L11.36 18.38L11.62 17.67L11.85 16.96L12.05 16.25L12.22 15.54L12.36 14.83L12.46 14.12L12.54 13.42L12.58 12.71L12.60 12.00L12.58 11.29L12.54 10.58L12.46 9.88L12.36 9.17L12.22 8.46L12.05 7.75L11.85 7.04L11.62 6.33L11.36 5.62L11.07 4.92L10.75 4.21Z" fill="${A}" stroke="none"/>` +
    `<path d="M12.95 4.21L13.27 4.92L13.56 5.62L13.82 6.33L14.05 7.04L14.25 7.75L14.42 8.46L14.56 9.17L14.66 9.88L14.74 10.58L14.78 11.29L14.80 12.00L14.78 12.71L14.74 13.42L14.66 14.12L14.56 14.83L14.42 15.54L14.25 16.25L14.05 16.96L13.82 17.67L13.56 18.38L13.27 19.08L12.95 19.79L15.15 19.79L15.47 19.08L15.76 18.38L16.02 17.67L16.25 16.96L16.45 16.25L16.62 15.54L16.76 14.83L16.86 14.12L16.94 13.42L16.98 12.71L17.00 12.00L16.98 11.29L16.94 10.58L16.86 9.88L16.76 9.17L16.62 8.46L16.45 7.75L16.25 7.04L16.02 6.33L15.76 5.62L15.47 4.92L15.15 4.21Z" fill="${A}" stroke="none"/>` +
    `<circle cx="12" cy="12" r="8.5" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  contours:
    `<path d="M3.20 13.40C3.20 8.60 7.40 5.40 12.20 5.00C17.20 4.60 20.80 7.60 20.80 11.80C20.80 16.60 16.80 19.40 11.80 19.40C6.80 19.40 3.20 17.60 3.20 13.40Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6.00 13.20C6.00 9.80 9.00 7.60 12.60 7.40C16.20 7.20 18.40 9.20 18.40 11.80C18.40 15.00 15.60 16.90 12.00 16.90C8.40 16.90 6.00 16.00 6.00 13.20Z" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9.00 12.80C9.00 10.80 10.80 9.80 13.00 9.70C15.00 9.60 16.00 10.60 16.00 11.80C16.00 13.50 14.40 14.40 12.40 14.40C10.40 14.40 9.00 14.20 9.00 12.80Z" fill="none" stroke="${A}" stroke-width="${LINE_WIDTH}"/>`,
  sides:
    `<path d="M4.00 7.00L13.00 7.00L20.00 14.00L20.00 19.00L4.00 19.00Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M13.00 7.00L20.00 14.00L11.40 15.60Z" fill="${ACCENT_DARK}" stroke="${A}" stroke-width="${OUTLINE}" stroke-linejoin="round"/>`,
  draftAnalysis:
    `<path d="M12.00 7.65L16.07 10.00L12.00 12.35L7.93 10.00Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M7.93 10.00L12.00 12.35L12.00 22.60L4.73 18.40Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M16.07 10.00L19.27 18.40L12.00 22.60L12.00 12.35Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12.00 7.65L16.07 10.00L19.27 18.40L12.00 22.60L4.73 18.40L7.93 10.00Z" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M7.93 10.00L12.00 12.35L16.07 10.00M12.00 12.35L12.00 22.60" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12.00 9.50L12.00 2.60" fill="none" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M12.00 1.20L10.30 4.00L13.70 4.00Z" fill="${A}" stroke="none"/>`,
  curvature:
    `<circle cx="12" cy="12" r="8.5" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<circle cx="10.6" cy="10.6" r="6.2" fill="${ACCENT_MID}" stroke="none"/>` +
    `<circle cx="9.4" cy="9.4" r="3.6" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<circle cx="12" cy="12" r="8.5" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  comb:
    `<path d="M3.00 4.90L3.45 5.69L3.90 6.44L4.35 7.15L4.80 7.82L5.25 8.44L5.70 9.03L6.15 9.58L6.60 10.08L7.05 10.55L7.50 10.97L7.95 11.36L8.40 11.70L8.85 12.01L9.30 12.27L9.75 12.49L10.20 12.68L10.65 12.82L11.10 12.92L11.55 12.98L12.00 13.00L12.45 12.98L12.90 12.92L13.35 12.82L13.80 12.68L14.25 12.49L14.70 12.27L15.15 12.01L15.60 11.70L16.05 11.36L16.50 10.97L16.95 10.55L17.40 10.08L17.85 9.58L18.30 9.03L18.75 8.44L19.20 7.82L19.65 7.15L20.10 6.44L20.55 5.69L21.00 4.90" fill="none" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M4.50 7.38L3.65 7.94M6.00 9.40L4.79 10.41M7.50 10.97L5.85 12.81M9.00 12.10L7.05 15.34M10.50 12.78L8.98 17.83M12.00 13.00L12.00 19.00M13.50 12.78L15.02 17.83M15.00 12.10L16.95 15.34M16.50 10.97L18.15 12.81M18.00 9.40L19.21 10.41M19.50 7.38L20.35 7.94" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.65 7.94L4.79 10.41L5.85 12.81L7.05 15.34L8.98 17.83L12.00 19.00L15.02 17.83L16.95 15.34L18.15 12.81L19.21 10.41L20.35 7.94" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  continuity:
    `<path d="M12.00 5.40L19.45 9.70L12.00 14.00L4.55 9.70Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M4.55 9.70L12.00 14.00L12.00 22.60L4.55 18.30Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.30 10.13L5.30 8.13M6.79 10.99L6.79 7.39M8.28 11.85L8.28 6.85M9.77 12.71L9.77 8.91M11.26 13.57L11.26 11.37" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.30 8.13L6.79 7.39L8.28 6.85L9.77 8.91L11.26 11.37" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M4.55 9.70L12.00 14.00" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  appearance:
    `<path d="M12.00 3.40L19.45 7.70L12.00 12.00L4.55 7.70Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M4.55 7.70L12.00 12.00L12.00 20.60L4.55 16.30Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M19.45 7.70L19.45 16.30L12.00 20.60L12.00 12.00Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M9.39 5.76L14.61 5.76L16.32 6.75L7.68 6.75Z" fill="${HIGHLIGHT}" stroke="none" opacity="0.9"/>` +
    `<path d="M12.00 3.40L19.45 7.70L19.45 16.30L12.00 20.60L4.55 16.30L4.55 7.70Z" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M4.55 7.70L12.00 12.00L19.45 7.70M12.00 12.00L12.00 20.60" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  fillet:
    `<path d="M12 2L17.02 4.9L8.36 9.9L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M20.66 11.2L12 16.2L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 7L8.36 9.9L8.36 9.9C10.37 11.06 12 13.88 12 16.2L12 22L3.34 17Z" fill="${GREY_MID}"` +
    ` stroke="none"/>` +
    `<path d="M17.02 4.9C19.03 6.06 20.66 8.88 20.66 11.2L12 16.2L12 16.2C12 13.88 10.37 11.06 8.36 9.9Z"` +
    ` fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M3.34 17L3.34 7L12 2L17.02 4.9L17.02 4.9C19.03 6.06 20.66 8.88 20.66 11.2L20.66 17L12 22L3.34 17"` +
    ` stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L8.36 9.9L8.36 9.9C10.37 11.06 12 13.88 12 16.2L12 22" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M17.02 4.9L8.36 9.9M20.66 11.2L12 16.2" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  chamfer:
    `<path d="M12 2L17.02 4.9L8.36 9.9L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M20.66 11.2L12 16.2L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 7L8.36 9.9L12 16.2L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M17.02 4.9L20.66 11.2L12 16.2L8.36 9.9Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M3.34 17L3.34 7L12 2L17.02 4.9L20.66 11.2L20.66 17L12 22L3.34 17" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L8.36 9.9L12 16.2L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.02 4.9L8.36 9.9M20.66 11.2L12 16.2" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  hole:
    `<path d="M12 3L20.66 8L12 13L3.34 8Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 8L12 13L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 8L12 13L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 3L20.66 8L20.66 17L12 22L3.34 17L3.34 8Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 8L12 13L20.66 8M12 13L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 5.55A4.24 2.45 0 0 0 12 10.45Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 5.55A4.24 2.45 0 0 1 12 10.45Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<ellipse cx="12" cy="8" rx="4.24" ry="2.45" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  rib:
    `<path d="M12 2L14.6 3.5L5.94 8.5L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M14.6 3.5L5.94 8.5L5.94 15.5L14.6 10.5Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M14.6 10.5L20.66 14L12 19L5.94 15.5Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M16.76 15.25L14.17 16.75L8.97 7.75L11.57 6.25Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M8.97 13.75L14.17 16.75L8.97 7.75Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 14L12 19L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 17L12 22L12 19L5.94 15.5L5.94 8.5L3.34 7Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M12 2L14.6 3.5L14.6 10.5L20.66 14L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.6 3.5L5.94 8.5M3.34 7L5.94 8.5M5.94 8.5L5.94 15.5" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M14.6 10.5L14.17 10.75M8.97 13.75L5.94 15.5M5.94 15.5L12 19" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M20.66 14L12 19M12 19L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M14.17 16.75L8.97 7.75M16.76 15.25L11.57 6.25M8.97 13.75L14.17 16.75" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.97 13.75L8.97 7.75M16.76 15.25L14.17 16.75M11.57 6.25L8.97 7.75" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>`,
  line:
    `<path d="M5 19L19 5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="5" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="19" cy="5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  rect:
    `<path d="M4 6.5h16v11H4z" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="4" cy="6.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20" cy="17.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  centerRect:
    `<path d="M4 6.5L20 17.5M20 6.5L4 17.5" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.4 1.4"/><path d="M4 6.5h16v11H4z" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20" cy="17.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  slot:
    `<path d="M8 12H16" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<path d="M8 7.5H16A4.5 4.5 0 0 1 16 16.5H8A4.5 4.5 0 0 1 8 7.5Z" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="8" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="16" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  polygon:
    `<circle cx="12" cy="12" r="8.5" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<path d="M20.50 12.00L16.25 4.64L7.75 4.64L3.50 12.00L7.75 19.36L16.25 19.36Z" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20.5" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  circle:
    `<path d="M12 12L17.66 6.34" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<circle cx="12" cy="12" r="8" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  ellipse:
    `<path d="M12 12H20.5M12 12V6.5" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<ellipse cx="12" cy="12" rx="8.5" ry="5.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  arc:
    `<path d="M12 17L4 17M12 17L19.66 9.5" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.4 1.4"/><path d="M4 17A8 8 0 0 1 17.66 11.34" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="17" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  tangentArc:
    `<path d="M3 18H12" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M12 18A7 7 0 0 0 19 11" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="18" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="19" cy="11" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  threePointArc:
    `<path d="M4 17A8.5 8.5 0 0 1 20 17" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="4" cy="17" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20" cy="17" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="12" cy="8.5" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>`,
  conic:
    `<path d="M3.5 19.5L15.5 3.5L20.5 19.5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.4 1.4"/>` +
    `<path d="M3.5 19.5Q15.5 3.5 20.5 19.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="3.5" cy="19.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20.5" cy="19.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="15.5" cy="3.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="13.75" cy="11.5" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>`,
  spline:
    `<path d="M4 17C6 7 10 6 12 12S18 17 20 7" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="4" cy="17" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20" cy="7" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  controlPointSpline:
    `<path d="M3.5 19L7 4.5L17 19.5L20.5 5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.4 1.4"/>` +
    `<path d="M3.5 19C7 4.5 17 19.5 20.5 5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="3.5" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="7" cy="4.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="17" cy="19.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20.5" cy="5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  insertSplinePoint:
    `<path d="M3.5 19L7 4.5L17 19.5L20.5 5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.4 1.4"/>` +
    `<path d="M3.5 19C7 4.5 17 19.5 20.5 5" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<circle cx="3.5" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="7" cy="4.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="17" cy="19.5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20.5" cy="5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="12" cy="12" r="2.6" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  raiseSplineDegree:
    `<path d="M3 19L12 3L21 19" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<path d="M3 19Q12 3 21 19" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3 19L9 8.33L15 8.33L21 19" stroke="${A}" stroke-width="1.3"/>` +
    `<circle cx="3" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="21" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="9" cy="8.33" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="15" cy="8.33" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>`,
  convertSpline:
    `<path d="M3.5 19C7 4.5 17 19.5 20.5 5" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3.5 19L7 4.5L17 19.5L20.5 5" stroke="${A}" stroke-width="1.3"/>` +
    `<circle cx="7" cy="4.5" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="17" cy="19.5" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="3.5" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20.5" cy="5" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  showHandles:
    `<path d="M3 19C6.5 4 17.5 4 21 19" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3 19L5.45 8.5M21 19L18.55 8.5" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<circle cx="3" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="12" cy="7.75" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="21" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="5.45" cy="8.5" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="18.55" cy="8.5" r="1.9" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>`,
  bridge:
    `<path d="M2.5 18H8.5M15.5 6H21.5" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M8.5 18C13 18 11 6 15.5 6" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="8.5" cy="18" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="15.5" cy="6" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  sketchText:
    `<path d="M5 19h14" stroke="${REFERENCE}" stroke-width="1.3"/>` +
    `<path d="M7 6h10M12 6v13" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="5" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  point:
    `<path d="M12 4.5v3.5M12 16v3.5M4.5 12h3.5M16 12h3.5" stroke="${REFERENCE}" stroke-width="1.3"/>` +
    `<circle cx="12" cy="12" r="2.6" fill="${A}" stroke="none"/>`,
  helix:
    `<ellipse cx="12" cy="18.5" rx="7" ry="2.4" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M19 17.3L18.06 15.7L15.5 14.42L12 13.7L8.5 13.62L5.94 14.1L5 14.9M19 12.5L18.06 10.9L15.5 9.62L12 8.9` +
    `L8.5 8.82L5.94 9.3L5 10.1M19 7.7L18.06 6.1L15.5 4.82L12 4.1" stroke="${A}" stroke-width="${OUTLINE}"` +
    ` opacity="0.45"/>` +
    `<path d="M12 20.9L15.5 20.18L18.06 18.9L19 17.3M5 14.9L5.94 15.7L8.5 16.18L12 16.1L15.5 15.38L18.06 14.1L19 12.5` +
    `M5 10.1L5.94 10.9L8.5 11.38L12 11.3L15.5 10.58L18.06 9.3L19 7.7" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="20.9" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  trim:
    `<path d="M12 3.5v17" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M3.5 12H12" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M14 12h6.5" stroke="${ERR}" stroke-width="1.4" stroke-dasharray="1.6 1.6"/>` +
    `<path d="M15.5 15.5l3.5 3.5M19 15.5l-3.5 3.5" stroke="${ERR}" stroke-width="1.6"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  split:
    `<path d="M3.5 17.5L10.6 12.9" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M13.4 11.1L20.5 6.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M8.5 5.5L15.5 18.5" stroke="${REFERENCE}" stroke-width="1.3" stroke-dasharray="1.6 1.6"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  extend:
    `<path d="M19 3.5v17" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M3 12h7" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M10 12h6.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M18.2 12L14.6 14.1L14.6 9.9Z" fill="${A}" stroke="none"/>` +
    `<circle cx="10" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  sketchFillet:
    `<path d="M4 4V11M4 4H11" stroke="${REFERENCE}" stroke-width="1.3" stroke-dasharray="1.6 1.6"/>` +
    `<path d="M4 20V11M11 4H20" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M4 11A7 7 0 0 1 11 4" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="4" cy="4" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  sketchChamfer:
    `<path d="M4 4V12M4 4H12" stroke="${REFERENCE}" stroke-width="1.3" stroke-dasharray="1.6 1.6"/>` +
    `<path d="M4 20V12M12 4H20" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M4 12L12 4" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="4" cy="4" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  sketchMirror:
    `<path d="M12 3v18" stroke="${REFERENCE}" stroke-width="1.6" stroke-dasharray="3 1.8"/>` +
    `<path d="M9 5.5L3.5 10V18.5H9" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M15 5.5L20.5 10V18.5H15" stroke="${A}" stroke-width="${ACTION}"/>`,
  sketchLinearPattern:
    `<path d="M2 9.6H6.8V14.4H2Z" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M9.6 9.6H14.4V14.4H9.6ZM17.2 9.6H22V14.4H17.2Z" stroke="${A}" stroke-width="${ACTION}"/>`,
  sketchCircularPattern:
    `<circle cx="12" cy="12" r="7.5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.6 1.6"/>` +
    `<circle cx="12" cy="4.5" r="2.7" fill="${PAPER}" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="19.5" cy="12" r="2.7" fill="${PAPER}" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="19.5" r="2.7" fill="${PAPER}" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="4.5" cy="12" r="2.7" fill="${PAPER}" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  sketchCurvePattern:
    `<path d="M4.5 18.5C6 7 10.5 5 13 11S19 17 20 6" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.6 1.6"/>` +
    `<circle cx="4.5" cy="18.5" r="2.7" fill="${PAPER}" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="10.2" cy="7.6" r="2.7" fill="${PAPER}" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="19.6" cy="7.2" r="2.7" fill="${PAPER}" stroke="${A}" stroke-width="${ACTION}"/>`,
  dimension:
    `<path d="M4 20V7M20 20V7" stroke="${REFERENCE}" stroke-width="1.3"/>` +
    `<path d="M6 11H18" stroke="${A}" stroke-width="1.5"/>` +
    `<path d="M4.4 11L7.8 9.2L7.8 12.8ZM19.6 11L16.2 12.8L16.2 9.2Z" fill="${A}" stroke="none"/>` +
    `<path d="M4 20h16" stroke="${INK}" stroke-width="1.6"/>`,
  construction:
    `<path d="M3.5 20.5L20.5 3.5" stroke="${A}" stroke-width="1.6" stroke-dasharray="3 2.4"/>` +
    `<circle cx="3.8" cy="20.2" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20.2" cy="3.8" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  grid:
    `<path d="M4 9.3H20M4 14.7H20M9.3 4V20M14.7 4V20" stroke="${REFERENCE}" stroke-width="1.2"/>` +
    `<path d="M4 4H20V20H4Z" stroke="${INK}" stroke-width="1.6"/>` +
    `<circle cx="14.7" cy="9.3" r="2" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>`,
  angleRaster:
    `<path d="M4 20H20" stroke="${INK}" stroke-width="1.6"/>` +
    `<path d="M4 20L20 8" stroke="${A}" stroke-width="1.6"/>` +
    `<path d="M4 20L12 5" stroke="${REFERENCE}" stroke-width="1.2" stroke-dasharray="3 2.4"/>` +
    `<path d="M12 20A8 8 0 0 0 10.4 15.2" stroke="${REFERENCE}" stroke-width="1.2"/>`,
  offset:
    `<path d="M4 20V11a6 6 0 0 1 6-6h10" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M8.5 20v-8.5a2 2 0 0 1 2-2H20" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M7.5 7.5l2 2" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"/>`,
  silhouette:
    `<path d="M18.12 6.5C18.12 8.45 15.38 10.04 12 10.04C8.62 10.04 5.88 8.45 5.88 6.5L5.88 17.5L5.88 17.5` +
    `C5.88 19.45 8.62 21.04 12 21.04C15.38 21.04 18.12 19.45 18.12 17.5Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M16.33 9C13.94 10.38 10.06 10.38 7.67 9C5.28 7.62 5.28 5.38 7.67 4C10.06 2.62 13.94 2.62 16.33 4` +
    `C18.72 5.38 18.72 7.62 16.33 9Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.88 17.5C5.88 19.45 8.62 21.04 12 21.04C15.38 21.04 18.12 19.45 18.12 17.5" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M18.12 6.5L18.12 17.5M5.88 6.5L5.88 17.5" stroke="${A}" stroke-width="${ACTION}"/>`,
  pierce:
    `<path d="M12 17.7L12 12.95" stroke="${REFERENCE}" stroke-width="1.5" stroke-dasharray="1.6 1.6"/>` +
    `<path d="M12 6.3L23.52 12.95L12 19.6L0.48 12.95Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/><path d="M12 12.95L12 5.35" stroke="${INK}" stroke-width="1.5"/>` +
    `<circle cx="12" cy="12.95" r="2.3" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  convert:
    `<path d="M12 10.1L23.52 16.75L12 23.4L0.48 16.75Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 13.43L17.76 16.75L12 20.07L6.24 16.75Z" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M12 19.31L12 15.32" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.2 1.2"/>` +
    `<path d="M12 3.93L17.76 7.25L12 10.57L6.24 7.25Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M6.24 7.25L12 10.57L12 15.32L6.24 12Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M17.76 7.25L12 10.57L12 15.32L17.76 12Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 3.93L17.76 7.25L17.76 12L12 15.32L6.24 12L6.24 7.25Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6.24 7.25L12 10.57L17.76 7.25M12 10.57L12 15.32" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  select:
    `<path d="M6 3.5l12 9.2-5.4.9 3.1 6-2.4 1.2-3-6.1L6 18.4z" fill="${PAPER}" stroke="currentColor"` +
    ` stroke-linejoin="round"/>`,
  horizontal:
    `<path d="M4 7h16" stroke="${REFERENCE}" stroke-width="1.3" stroke-dasharray="1.5 1.7"/>` +
    `<path d="M4 15h16" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="4" cy="15" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="20" cy="15" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  vertical:
    `<path d="M7 4v16" stroke="${REFERENCE}" stroke-width="1.3" stroke-dasharray="1.5 1.7"/>` +
    `<path d="M15 4v16" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="15" cy="4" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="15" cy="20" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  depth:
    `<path d="M6 13l10-10" stroke="${REFERENCE}" stroke-width="1.3" stroke-dasharray="1.5 1.7"/>` +
    `<path d="M5 20l12-12" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="5" cy="20" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="17" cy="8" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  parallel:
    `<path d="M4 15L14 5" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M10 19L20 9" stroke="${A}" stroke-width="${ACTION}"/>`,
  perpendicular:
    `<path d="M4 19.5h16" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M10 19.5V4" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M10 15h4.5v4.5" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  collinear:
    `<path d="M2.5 12h19" stroke="${REFERENCE}" stroke-width="1.3" stroke-dasharray="1.5 1.7"/>` +
    `<path d="M3.5 12H9.5" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M14.5 12H20.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="9.5" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="14.5" cy="12" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  tangent:
    `<circle cx="10" cy="14" r="6" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M7.88 3.39L20.61 16.12" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="14.24" cy="9.76" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  curvatureContinuous:
    `<path d="M4.5 7.38L3.67 7.93M7 10.5L5.82 11.68M9.5 12.38L7.86 15.65M12 13L12 20M14.5 12.38L16.14 15.65` +
    `M17 10.5L18.18 11.68M19.5 7.38L20.33 7.93" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.67 7.93L5.82 11.68L7.86 15.65L12 20L16.14 15.65L18.18 11.68L20.33 7.93" stroke="${A}"` +
    ` stroke-width="${ACTION}"/>` +
    `<path d="M3 4.9Q7.5 13 12 13" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M12 13Q16.5 13 21 4.9" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="13" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  g3:
    `<path d="M4.5 7.38L3.25 8.21M7 10.5L4.37 13.13M9.5 12.38L7.24 16.9M12 13L12 18.5M14.5 12.38L16.76 16.9` +
    `M17 10.5L19.63 13.13M19.5 7.38L20.75 8.21" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.25 8.21L4.37 13.13L7.24 16.9L12 18.5L16.76 16.9L19.63 13.13L20.75 8.21" stroke="${A}"` +
    ` stroke-width="${ACTION}"/>` +
    `<path d="M3 4.9Q7.5 13 12 13" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M12 13Q16.5 13 21 4.9" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="13" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A chain of a line, an arc and a line, tangent where they meet, in the accent; a line meets its start at a corner.
  tangentChain:
    `<path d="M5 19V9" stroke="${REFERENCE}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M5 19H13A6 6 0 0 0 19 13V4" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="5" cy="19" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="19" cy="4" r="1.75" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  equalLength:
    `<path d="M4 8h16" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M4 16h16" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M11 5.5l2 5M11 13.5l2 5" stroke="${INK}" stroke-width="1.2"/>`,
  equalRadius:
    `<circle cx="7" cy="12" r="4.6" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="17" cy="12" r="4.6" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="7" cy="12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="17" cy="12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  pointOnCurve:
    `<path d="M3.5 17C7 8.5 17 8.5 20.5 17" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="12" cy="10.65" r="2.6" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  // A plane seen obliquely, a line lying in it.
  onPlane:
    `<path d="M2.5 18.5h13l6-9h-13z" stroke="${REFERENCE}" stroke-width="1.6" stroke-linejoin="round"/>` +
    `<path d="M7 16l9.5-4.5" stroke="${A}" stroke-width="${ACTION}"/>`,
  coincident:
    `<path d="M4 19l8-7M20 19l-8-7" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="12" cy="12" r="2.8" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  midpoint:
    `<path d="M3.5 15h17" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M7.5 12.5v5M16.5 12.5v5" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="15" r="2.6" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  symmetric:
    `<path d="M12 3v18" stroke="${REFERENCE}" stroke-width="1.6" stroke-dasharray="3 1.8"/>` +
    `<path d="M5.5 12H18.5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<circle cx="5.5" cy="12" r="2.4" fill="${INK}" stroke="${PAPER}" stroke-width="1"/>` +
    `<circle cx="18.5" cy="12" r="2.6" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  concentric:
    `<circle cx="12" cy="12" r="8.5" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="12" cy="12" r="4.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="12" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  fix:
    `<path d="M6 17h12" stroke="${INK}" stroke-width="1.6"/>` +
    `<path d="M7.5 20l2-3M11 20l2-3M14.5 20l2-3" stroke="${REFERENCE}" stroke-width="1.2"/>` +
    `<path d="M12 17V9.5" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="12" cy="7.5" r="3" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  trash:
    `<path d="M4 6.5h16M9.5 6.5V4.5h5v2"/><path d="M6 6.5l1 13a1 1 0 0 0 1 .9h8a1 1 0 0 0 1-.9l1-13"/>` +
    `<path d="M10 10.5v6M14 10.5v6" stroke="${A}"/>`,
  lighting:
    `<circle cx="12" cy="12" r="4" fill="${ACCENT_LIGHT}" stroke="${A}"/>` +
    `<path d="M12 2.5V5M12 19V21.5M2.5 12H5M19 12H21.5M5.28 5.28L7.05 7.05M16.95 16.95L18.72 18.72M5.28 18.72L7.05 16.95M16.95 7.05L18.72 5.28"/>`,
  fit:
    `<path d="M4 9V5a1 1 0 0 1 1-1h4M15 4h4a1 1 0 0 1 1 1v4M20 15v4a1 1 0 0 1-1 1h-4M9 20H5a1 1 0 0 1-1-1v-4"/>` +
    `<path d="M12 7.05L16.76 9.8L12 12.55L7.24 9.8Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M7.24 9.8L12 12.55L12 18.05L7.24 15.3Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M16.76 9.8L12 12.55L12 18.05L16.76 15.3Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 7.05L16.76 9.8L16.76 15.3L12 18.05L7.24 15.3L7.24 9.8Z" stroke="${INK}" stroke-width="1"/>` +
    `<path d="M7.24 9.8L12 12.55L16.76 9.8M12 12.55L12 18.05" stroke="${INK}" stroke-width="1"/>`,
  views:
    `<path d="M12 4L18.06 7.5L12 11L5.94 7.5Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.94 7.5L12 11L12 18L5.94 14.5Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M18.06 7.5L12 11L12 18L18.06 14.5Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 4L18.06 7.5L18.06 14.5L12 18L5.94 14.5L5.94 7.5Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.94 7.5L12 11L18.06 7.5M12 11L12 18" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.6 11A8.4 4.85 0 0 0 20.4 11" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M20.4 7.6L22.4 11.4L18.4 11.4Z" fill="${A}" stroke="none"/>`,
  viewFront:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  viewTop:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  viewRight:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  viewIsometric:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  previewNone:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  previewGhost:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GHOST_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GHOST_LIGHT}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GHOST_MID}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${GHOST_LINE}" stroke-width="${LINE_WIDTH}" ` +
    `stroke-dasharray="2.6 2"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${GHOST_LINE}" stroke-width="${OUTLINE}" ` +
    `stroke-dasharray="2.6 2"/>`,
  previewFull:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  displayShadedWithEdges:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${A}" stroke-width="${LINE_WIDTH}"/>`,
  displayShadedWithEdgesAndTriangles:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 7L20.66 7M3.34 7L12 22M12 12L20.66 17" stroke="${INK}" stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${A}" stroke-width="${LINE_WIDTH}"/>`,
  displayShaded:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${ACCENT_DARK}" stroke="none"/>`,
  displayWireframe:
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M3.34 17L12 12L20.66 17M12 12L12 2" stroke="${A}" stroke-width="${LINE_WIDTH}"/>`,
  origin:
    `<path d="M6.5 15.2L14.47 19.8" stroke="${A}" stroke-width="1.7"/>` +
    `<path d="M17.07 21.3L12.33 21.11L14.53 17.29Z" fill="${A}" stroke="none"/>` +
    `<path d="M6.5 15.2L14.47 10.6" stroke="${A}" stroke-width="1.7"/>` +
    `<path d="M17.07 9.1L14.53 13.11L12.33 9.29Z" fill="${A}" stroke="none"/>` +
    `<path d="M6.5 15.2L6.5 6.5" stroke="${A}" stroke-width="1.7"/>` +
    `<path d="M6.5 3.5L8.7 7.7L4.3 7.7Z" fill="${A}" stroke="none"/>` +
    `<circle cx="6.5" cy="15.2" r="2.2" fill="${INK}" stroke="${PAPER}" stroke-width="1"/>`,
  planes:
    `<path d="M12 10.5L21.53 16L12 21.5L2.47 16Z" fill="${ACCENT_MID}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 2.5L21.53 8L12 13.5L2.47 8Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  normalTo:
    `<path d="M4.5 4.5h15v15h-15z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="3.6" fill="${PAPER}" stroke="${INK}" stroke-width="1.4"/>` +
    `<circle cx="12" cy="12" r="1.4" fill="${INK}" stroke="none"/>`,
  operationNew:
    `<circle cx="7.5" cy="12" r="4.8" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="17" cy="12" r="4.8" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${ACTION}"/>`,
  operationAdd:
    `<path d="M12 6.8A6 6 0 1 0 12 17.2A6 6 0 1 0 12 6.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${ACTION}"/>` +
    `<path d="M12 6.8A6 6 0 0 1 12 17.2M12 6.8A6 6 0 0 0 12 17.2" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.4 1.4"/>`,
  operationRemove:
    `<circle cx="15" cy="12" r="6" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.4 1.4"/>` +
    `<path d="M12 6.8A6 6 0 1 0 12 17.2A6 6 0 0 1 12 6.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${ACTION}"/>`,
  operationIntersect:
    `<circle cx="9" cy="12" r="6" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"/>` +
    `<circle cx="15" cy="12" r="6" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M12 6.8A6 6 0 0 1 12 17.2A6 6 0 0 1 12 6.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${ACTION}"/>`,
  ok: `<path d="M5 12.5l4.5 4.5L19 7" stroke="${OK}" stroke-width="2.6"/>`,
  cancel: `<path d="M6.5 6.5l11 11M17.5 6.5l-11 11" stroke="${ERR}" stroke-width="2.6"/>`,
  flip:
    `<path d="M3.5 12h17" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M8 10V4M5.5 6.3L8 3.8l2.5 2.5" stroke="${REFERENCE}" stroke-width="1.4"/>` +
    `<path d="M16 14v6M13.5 17.7l2.5 2.5 2.5-2.5" stroke="${A}" stroke-width="${ACTION}"/>`,
  edit:
    `<path d="M4.5 19.5l1-4.2L15.8 5a1.5 1.5 0 0 1 2.1 0l1.1 1.1a1.5 1.5 0 0 1 0 2.1L8.7 18.5z"/>` +
    `<path d="M14 6.8l3.2 3.2"/><path d="M4.5 19.5l1-4.2 3.2 3.2z" fill="currentColor" stroke="none"/>`,
  part:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  plane: `<path d="M12 5L24.12 12L12 19L-0.12 12Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  folder:
    `<path d="M3 18V6a1 1 0 0 1 1-1h5l2 2h9a1 1 0 0 1 1 1v10a1 1 0 0 1-1 1H4a1 1 0 0 1-1-1z" fill="${ACCENT_LIGHT}"` +
    ` stroke="${A}" stroke-width="1.3"/><path d="M3 9.5h18" stroke="${A}" stroke-width="1.3"/>`,
  solidBody:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  deleteFace:
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 7L3.34 17L12 22L20.66 17L20.66 7M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_LIGHT}" fill-opacity="0.6" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" stroke-dasharray="1.4 1.2"/>`,
  transform:
    `<path d="M4.20 3.00L7.32 4.80L4.20 6.60L1.08 4.80Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M1.08 4.80L4.20 6.60L4.20 10.20L1.08 8.40Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M7.32 4.80L4.20 6.60L4.20 10.20L7.32 8.40Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M4.20 3.00L7.32 4.80L7.32 8.40L4.20 10.20L1.08 8.40L1.08 4.80Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M1.08 4.80L4.20 6.60L7.32 4.80M4.20 6.60L4.20 10.20" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.2 12.2L10.2 15.1M8.04 15.24L10.2 15.1L9.24 13.16" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.25 8.51L22.5 11.55L16.46 15.03L11.21 12Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M11.21 12L16.46 15.03L16.46 21.09L11.21 18.06Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M22.5 11.55L16.46 15.03L16.46 21.09L22.5 17.61Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M17.25 8.51L22.5 11.55L22.5 17.61L16.46 21.09L11.21 18.06L11.21 12Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11.21 12L16.46 15.03L22.5 11.55M16.46 15.03L16.46 21.09" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  optimizeTopology:
    `<path fill="${ACCENT_MID}" stroke="${INK}" stroke-width="${OUTLINE}" fill-rule="evenodd"` +
    ` d="M2 5a3 3 0 0 1 5.7-1.3C10 8 15 8.5 19 9a3 3 0 0 1 0 6c-4 .5-9 1-11.3 5.3A3 3 0 0 1 2 19` +
    `C2 15 4 14 4 12S2 9 2 5ZM6 10c.6-2 2-1.4 4-.6l4.3 1.8c1 .4 1 1.2 0 1.6L10 14.6C8 15.4 6.6 16 6 14Z` +
    `M4 5a1 1 0 1 0 2 0 1 1 0 1 0-2 0M4 19a1 1 0 1 0 2 0 1 1 0 1 0-2 0M18 12a1 1 0 1 0 2 0 1 1 0 1 0-2 0"/>`,
  deleteBody:
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" fill="${ACCENT_LIGHT}" fill-opacity="0.6"` +
    ` stroke="${A}" stroke-width="${OUTLINE}" stroke-dasharray="1.4 1.2"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${A}" stroke-width="${OUTLINE}"` +
    ` stroke-dasharray="1.4 1.2"/>`,
  trimSurface:
    `<path d="M12 7L17.2 10L8.54 15L3.34 12Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.2 10L17.2 4.5L8.54 9.5L8.54 15Z" fill="${GREY_MID}" fill-opacity="0.75" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M17.2 10L20.66 12L12 17L8.54 15Z" fill="${ACCENT_LIGHT}" fill-opacity="0.6" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" stroke-dasharray="1.4 1.2"/>`,
  // Two sheets that cross in the vertical line of the middle, as `trimSurface` draws them: the two arms that stay form a
  // corner in grey, the two that go are dashed outlines in the accent.
  mutualTrim:
    `<path d="M12 6L20.66 11L20.66 18L12 13Z" fill="${ACCENT_LIGHT}" fill-opacity="0.6" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" stroke-dasharray="1.4 1.2"/>` +
    `<path d="M12 6L20.66 1L20.66 8L12 13Z" fill="${ACCENT_LIGHT}" fill-opacity="0.6" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" stroke-dasharray="1.4 1.2"/>` +
    `<path d="M12 6L3.34 1L3.34 8L12 13Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 6L3.34 11L3.34 18L12 13Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  // The cube of `part` in the accent, the region, between two sheets in grey that hang over it: below and above.
  enclose:
    `<path d="M12 23.4L1 17L12 10.6L23 17Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.5 8.5L12 12.2L12 20.2L5.5 16.5Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18.5 8.5L12 12.2L12 20.2L18.5 16.5Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 13.4L1 7L12 0.6L23 7Z" fill="${GREY_LIGHT}" fill-opacity="0.75" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  // The cube of `part` cut by a sheet across its middle: the lower part stays grey, the sheet in the accent reaches
  // beyond it, and the upper part that goes is a dashed outline in the accent.
  cutWithSurface:
    `<path d="M3.34 12L12 17L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 12L12 17L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 12L3.34 17L12 22L20.66 17L20.66 12M12 17L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 5.65L23 12L12 18.35L1 12Z" fill="${ACCENT_LIGHT}" fill-opacity="0.75" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 9.5L3.34 7L12 2L20.66 7L20.66 9.5M3.34 7L12 12L20.66 7" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" stroke-dasharray="1.4 1.2"/>`,
  extendSurface:
    `<path d="M4 20L17 12.5L17 6.5L4 14Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M4 14L17 6.5L17 2.5L4 10Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M20.5 8.5L20.5 3M18.7 4.8L20.5 3L22.3 4.8" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  // The cube of `part` whose top face is rebuilt: the face in the accent with the lines of its new net, its edges kept.
  rebuildFace:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M14.89 3.67L6.23 8.67M17.77 5.33L9.11 10.33M9.11 3.67L17.77 8.67M6.23 5.33L14.89 10.33" stroke="${A}"` +
    ` stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  // A grey slab whose top face bulges up in the accent, its edges kept, with the lifted control point on top.
  freeform:
    `<path d="M3.34 12.5L12 17.5L12 21.5L3.34 16.5Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M12 17.5L20.66 12.5L20.66 16.5L12 21.5Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 12.5C5.5 6.5 9 4.2 12 4.2C15 4.2 18.5 6.5 20.66 12.5L12 17.5Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M7.67 10Q12 -3.5 16.33 15M16.33 10Q12 -3.5 7.67 15" stroke="${A}" stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M3.34 12.5C5.5 6.5 9 4.2 12 4.2C15 4.2 18.5 6.5 20.66 12.5" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 12.5L3.34 16.5L12 21.5L20.66 16.5L20.66 12.5L12 17.5Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 17.5L12 21.5" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="4.5" r="2" fill="${A}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A sheet in the accent whose near edge reaches over to the edge of a grey one, the joint drawn heavily.
  alignSurface:
    `<path d="M2.5 13L10 9L14 14L6.5 18.5Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M10 9C13 7.4 15.5 5.5 18 3.5L21.5 8.5C19.5 10.6 17 12.4 14 14Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10 9L14 14" stroke="${A}" stroke-width="2.4"/>`,
  offsetSurface:
    `<path d="M3.5 17L12 12L20.5 17L12 22Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.5 9L12 4L20.5 9L12 14Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 19.5L12 14.8M10.3 16.5L12 14.8L13.7 16.5" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  // A control cage in grey around the smooth surface it makes in the accent: a cube seen as in the isometric set, the
  // three edges at its nearest corner running behind the surface, and a sphere of 0.8 of its half edge, shaded as in
  // `curvature`.
  subd:
    `<path d="M12 2.6L20.14 7.3L20.14 16.7L12 21.4L3.86 16.7L3.86 7.3Z" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M3.86 7.3L12 12L20.14 7.3M12 12L12 21.4" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="4.6" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<circle cx="11.3" cy="11.3" r="3.2" fill="${ACCENT_MID}" stroke="none"/>` +
    `<circle cx="10.7" cy="10.7" r="1.9" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<circle cx="12" cy="12" r="4.6" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="2.6" r="1.1" fill="${REFERENCE}" stroke="none"/>` +
    `<circle cx="20.14" cy="7.3" r="1.1" fill="${REFERENCE}" stroke="none"/>` +
    `<circle cx="20.14" cy="16.7" r="1.1" fill="${REFERENCE}" stroke="none"/>` +
    `<circle cx="12" cy="21.4" r="1.1" fill="${REFERENCE}" stroke="none"/>` +
    `<circle cx="3.86" cy="16.7" r="1.1" fill="${REFERENCE}" stroke="none"/>` +
    `<circle cx="3.86" cy="7.3" r="1.1" fill="${REFERENCE}" stroke="none"/>`,
  hollow:
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M12 3.5L18.06 7L12 10.5L5.94 7Z" fill="${GREY_DARK}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.94 7L12 3.5L18.06 7L18.06 9L12 5.5L5.94 9Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  // The hollowed cube of the part with a lip raised on its rim along the inner edges: the cube and the rim outside the
  // lip grey, the lip and the inner walls it continues in the accent.
  lip:
    `<path d="M12 3.77L20.66 8.77L12 13.77L3.34 8.77ZM12 5.23L18.13 8.77L12 12.31L5.87 8.77Z" fill="${GREY_LIGHT}"` +
    ` stroke="${INK}" stroke-width="${OUTLINE}" fill-rule="evenodd"/>` +
    `<path d="M12 12.73L8.75 14.6L8.75 8.77L12 6.9Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 6.9L8.75 8.77L8.75 6.27L12 4.4Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 12.73L15.25 14.6L15.25 8.77L12 6.9Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M12 6.9L15.25 8.77L15.25 6.27L12 4.4Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M5.87 8.77L12 12.31L12 9.81L5.87 6.27Z" fill="${ACCENT_MID}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18.13 8.77L12 12.31L12 9.81L18.13 6.27Z" fill="${ACCENT_DARK}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 2.73L18.13 6.27L12 9.81L5.87 6.27ZM12 4.4L15.25 6.27L12 8.15L8.75 6.27Z" fill="${ACCENT_LIGHT}"` +
    ` stroke="${A}" stroke-width="${OUTLINE}" fill-rule="evenodd"/>` +
    `<path d="M3.34 16.27L12 21.27L12 13.77L3.34 8.77Z" fill="${GREY_MID}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M20.66 16.27L12 21.27L12 13.77L20.66 8.77Z" fill="${GREY_DARK}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  // The cube of the part with a strip cut along the edge between its top and its left side: the strip on both faces in
  // the accent, a fifth of the edges of the cube wide on each, and the ball that ran along the edge, shaded as in
  // `curvature`, sitting on the middle of the edge.
  pipeCut:
    `<path d="M12 2L20.66 7L12 12L3.34 7Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 22L3.34 17Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.66 7L12 12L12 22L20.66 17Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L13.73 11L5.07 6Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M3.34 7L12 12L12 14L3.34 9Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M12 2L20.66 7L20.66 17L12 22L3.34 17L3.34 7Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.34 7L12 12L20.66 7M12 12L12 22" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.07 6L13.73 11M3.34 9L12 14" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="7.67" cy="9.5" r="2.2" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<circle cx="7.27" cy="9.1" r="1.5" fill="${ACCENT_MID}" stroke="none"/>` +
    `<circle cx="6.97" cy="8.8" r="0.9" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<circle cx="7.67" cy="9.5" r="2.2" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  // A grey block whose top moved up along its normal: the part the sides grew by in the accent, the arrow of the move.
  moveFace:
    `<path d="M12 6.4L18.93 10.4L12 14.4L5.07 10.4Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M5.07 18.4L12 22.4L12 17.4L5.07 13.4Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M5.07 13.4L12 17.4L12 14.4L5.07 10.4Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M18.93 18.4L12 22.4L12 17.4L18.93 13.4Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M18.93 13.4L12 17.4L12 14.4L18.93 10.4Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 6.4L18.93 10.4L18.93 18.4L12 22.4L5.07 18.4L5.07 10.4Z" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.07 10.4L12 14.4L18.93 10.4M12 14.4L12 22.4" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 9.8L12 4" stroke="${A}" stroke-width="${LINE_WIDTH}"/>` +
    `<path d="M12 1.6L10.3 4.4L13.7 4.4Z" fill="${A}" stroke="none"/>`,
  // The cube of the part with its sides tilted in about their bottom edges: the top grey, the tilted sides in the accent,
  // the silhouette of the cube before as a dashed guide.
  draft:
    `<path d="M12.00 4.40L16.50 7.00L12.00 9.60L7.50 7.00Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M12.00 22.00L3.34 17.00L7.50 7.00L12.00 9.60Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M20.66 17.00L12.00 22.00L12.00 9.60L16.50 7.00Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12.00 4.40L16.50 7.00L20.66 17.00L12.00 22.00L3.34 17.00L7.50 7.00Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.50 7.00L12.00 9.60L16.50 7.00M12.00 9.60L12.00 22.00" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M20.66 17.00L20.66 7.00L12.00 2.00L3.34 7.00L3.34 17.00" stroke="${GUIDE}"` +
    ` stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.2"/>`,
  thicken:
    `<path d="M3.5 14L12 9L20.5 14L20.5 18L12 23L3.5 18Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.5 14L12 9L20.5 14L12 19Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 19L12 23" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 7.5L12 2.5M10.3 4.2L12 2.5L13.7 4.2" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  knit:
    `<path d="M3.34 12L12 7L12 17L3.34 22Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 7L20.66 12L20.66 22L12 17Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 5.5L12 18.5" stroke="${A}" stroke-width="${OUTLINE}" stroke-dasharray="1.6 1.4"/>` +
    `<path d="M9.4 9.2L14.6 10.8M9.4 13.2L14.6 14.8" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  unknit:
    `<path d="M1.5 12L8.8 7.8L8.8 17.8L1.5 22Z" fill="${GREY_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M15.2 7.8L22.5 12L22.5 22L15.2 17.8Z" fill="${GREY_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M10.6 4.5L6.4 4.5M8 2.9L6.4 4.5L8 6.1M13.4 4.5L17.6 4.5M16 2.9L17.6 4.5L16 6.1" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>`,
  planarSurface:
    `<path d="M12 6.5L21 11.7L12 16.9L3 11.7Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 9.6L15.6 11.7L12 13.8L8.4 11.7Z" fill="${GREY_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3 11.7L3 15.2M21 11.7L21 15.2M12 16.9L12 20.4" stroke="${INK}" stroke-width="${OUTLINE}"` +
    ` stroke-dasharray="1.4 1.2"/>`,
  meowNurbs:
    `<path d="M3 12.5C6.5 9.5 9 6 12 6.5C15 7 17.5 9.8 21 11.7C18 14.5 15 17.4 12 17C9 16.6 6 14.6 3 12.5Z"` +
    ` fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M7.2 11.6C10 9.9 14 10 16.8 12.1" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3 12.5L3 16M21 11.7L21 15.2M12 17L12 20.5" stroke="${INK}" stroke-width="${OUTLINE}"` +
    ` stroke-dasharray="1.4 1.2"/>`,
  sheetBody:
    `<path d="M10.7 6.25L11.05 5.75L2.39 10.75L2.04 11.25Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M11.05 5.75L11.4 5.28L2.74 10.28L2.39 10.75Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M11.4 5.28L11.76 4.86L3.1 9.86L2.74 10.28Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M11.76 4.86L12.11 4.52L3.45 9.52L3.1 9.86Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M12.11 4.52L12.46 4.27L3.8 9.27L3.45 9.52Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M12.46 4.27L12.81 4.14L4.15 9.14L3.8 9.27Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M12.81 4.14L13.16 4.14L4.5 9.14L4.15 9.14Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M13.16 4.14L13.52 4.28L4.86 9.28L4.5 9.14Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M13.52 4.28L13.87 4.55L5.21 9.55L4.86 9.28Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M13.87 4.55L14.22 4.96L5.56 9.96L5.21 9.55Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M14.22 4.96L14.57 5.49L5.91 10.49L5.56 9.96Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M14.57 5.49L14.92 6.14L6.26 11.14L5.91 10.49Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M14.92 6.14L15.27 6.89L6.61 11.89L6.26 11.14Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M15.27 6.89L15.63 7.72L6.97 12.72L6.61 11.89Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M15.63 7.72L15.98 8.59L7.32 13.59L6.97 12.72Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M15.98 8.59L16.33 9.5L7.67 14.5L7.32 13.59Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M16.33 9.5L16.68 10.41L8.02 15.41L7.67 14.5Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M16.68 10.41L17.03 11.28L8.37 16.28L8.02 15.41Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M17.03 11.28L17.39 12.11L8.73 17.11L8.37 16.28Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M17.39 12.11L17.74 12.86L9.08 17.86L8.73 17.11Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M17.74 12.86L18.09 13.51L9.43 18.51L9.08 17.86Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M18.09 13.51L18.44 14.04L9.78 19.04L9.43 18.51Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M18.44 14.04L18.79 14.45L10.13 19.45L9.78 19.04Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M18.79 14.45L19.14 14.72L10.48 19.73L10.13 19.45Z" fill="${ACCENT_LIGHT}" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M19.14 14.72L19.5 14.86L10.84 19.86L10.48 19.73Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M19.5 14.86L19.85 14.86L11.19 19.86L10.84 19.86Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M19.85 14.86L20.2 14.73L11.54 19.73L11.19 19.86Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M20.2 14.73L20.55 14.48L11.89 19.48L11.54 19.73Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M20.55 14.48L20.9 14.14L12.24 19.14L11.89 19.48Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M20.9 14.14L21.26 13.72L12.6 18.72L12.24 19.14Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M21.26 13.72L21.61 13.25L12.95 18.25L12.6 18.72Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M21.61 13.25L21.96 12.75L13.3 17.75L12.95 18.25Z" fill="${ACCENT_MID}" stroke="${ACCENT_MID}"` +
    ` stroke-width="0.3"/>` +
    `<path d="M10.7 6.25L11.05 5.75L11.4 5.28L11.76 4.86L12.11 4.52L12.46 4.27L12.81 4.14L13.16 4.14L13.52 4.28` +
    `L13.87 4.55L14.22 4.96L14.57 5.49L14.92 6.14L15.27 6.89L15.63 7.72L15.98 8.59L16.33 9.5L16.68 10.41L17.03 11.28` +
    `L17.39 12.11L17.74 12.86L18.09 13.51L18.44 14.04L18.79 14.45L19.14 14.72L19.5 14.86L19.85 14.86L20.2 14.73` +
    `L20.55 14.48L20.9 14.14L21.26 13.72L21.61 13.25L21.96 12.75L13.3 17.75L12.95 18.25L12.6 18.72L12.24 19.14` +
    `L11.89 19.48L11.54 19.73L11.19 19.86L10.84 19.86L10.48 19.73L10.13 19.45L9.78 19.04L9.43 18.51L9.08 17.86` +
    `L8.73 17.11L8.37 16.28L8.02 15.41L7.67 14.5L7.32 13.59L6.97 12.72L6.61 11.89L6.26 11.14L5.91 10.49L5.56 9.96` +
    `L5.21 9.55L4.86 9.28L4.5 9.14L4.15 9.14L3.8 9.27L3.45 9.52L3.1 9.86L2.74 10.28L2.39 10.75L2.04 11.25Z"` +
    ` stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M2.04 11.25L2.39 10.75L2.74 10.28L3.1 9.86L3.45 9.52L3.8 9.27L4.15 9.14L4.5 9.14L4.86 9.28L5.21 9.55` +
    `L5.56 9.96L5.91 10.49L6.26 11.14L6.61 11.89L6.97 12.72L7.32 13.59L7.67 14.5L8.02 15.41L8.37 16.28L8.73 17.11` +
    `L9.08 17.86L9.43 18.51L9.78 19.04L10.13 19.45L10.48 19.73L10.84 19.86L11.19 19.86L11.54 19.73L11.89 19.48` +
    `L12.24 19.14L12.6 18.72L12.95 18.25L13.3 17.75" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  suppress:
    `<path d="M2.5 12C5 7.5 8.3 5.5 12 5.5s7 2 9.5 6.5C19 16.5 15.7 18.5 12 18.5S5 16.5 2.5 12z" opacity="0.45"/>` +
    `<path d="M4 4l16 16" stroke="${ERR}" stroke-width="1.8"/>`,
  unsuppress:
    `<path d="M2.5 12C5 7.5 8.3 5.5 12 5.5s7 2 9.5 6.5C19 16.5 15.7 18.5 12 18.5S5 16.5 2.5 12z"/>` +
    `<circle cx="12" cy="12" r="3.4"/>`,
  docs: `<path d="M12 6.5C10 5 7 4.5 4 5v13c3-.5 6 0 8 1.5 2-1.5 5-2 8-1.5V5c-3-.5-6 0-8 1.5z"/><path d="M12 6.5v13"/>`,
  search: `<circle cx="10.5" cy="10.5" r="6.2" fill="${ACCENT_LIGHT}" stroke="${A}"/><path d="M15.2 15.2l5.3 5.3"/>`,
  hide: `<path d="M2.5 10c2.5 4 5.8 6 9.5 6s7-2 9.5-6"/><path d="M6 14.3l-1.8 2.4M12 16v3M18 14.3l1.8 2.4"/>`,
  show:
    `<path d="M2.5 12C5 7.5 8.3 5.5 12 5.5s7 2 9.5 6.5C19 16.5 15.7 18.5 12 18.5S5 16.5 2.5 12z"/>` +
    `<circle cx="12" cy="12" r="3.4" fill="${A}" stroke="${A}"/>`,
  rollback:
    `<path d="M3 12h18" stroke="${A}" stroke-width="2.6"/>` +
    `<path d="M12 4.5V9M9.5 6.8L12 9.3l2.5-2.5" stroke="currentColor"/>` +
    `<path d="M12 19.5V15M9.5 17.2L12 14.7l2.5 2.5" stroke="currentColor" opacity="0.45"/>`,
  warning:
    `<path d="M10.7 4.2a1.5 1.5 0 0 1 2.6 0l8 14.3a1.5 1.5 0 0 1-1.3 2.2H4a1.5 1.5 0 0 1-1.3-2.2z"` +
    ` fill="${WARN_FILL}" stroke="${WARN}" stroke-width="1.3" stroke-linejoin="round"/>` +
    `<path d="M12 9.5v5" stroke="${WARN_MARK}" stroke-width="2"/>` +
    `<circle cx="12" cy="17.7" r="1.2" fill="${WARN_MARK}" stroke="none"/>`,
  error:
    `<circle cx="12" cy="12" r="9" fill="${ERR}" stroke="${ERR}"/>` +
    `<path d="M12 7.5v5.5" stroke="${PAPER}" stroke-width="2.2"/>` +
    `<circle cx="12" cy="16.4" r="1.3" fill="${PAPER}" stroke="none"/>`,
  info:
    `<circle cx="12" cy="12" r="9" fill="${A}" stroke="${A}"/>` +
    `<path d="M12 11v5.5" stroke="${PAPER}" stroke-width="2.2"/>` +
    `<circle cx="12" cy="7.7" r="1.3" fill="${PAPER}" stroke="none"/>`,
  continue:
    `<path d="M5.5 5v14" stroke-width="2"/>` +
    `<path d="M10 5.5a.8.8 0 0 1 1.2-.7l8.6 6.5a.9.9 0 0 1 0 1.4l-8.6 6.5a.8.8 0 0 1-1.2-.7z" fill="${OK}"` +
    ` stroke="${OK}" stroke-linejoin="round"/>`,
  pause:
    `<path d="M7.5 5h2.5v14H7.5zM14 5h2.5v14H14z" fill="${A}" stroke="${A}" stroke-width="1.2"` +
    ` stroke-linejoin="round"/>`,
  stepOver:
    `<path d="M4.5 13.5a7.5 7.5 0 0 1 14.2-3.4" stroke="${A}" stroke-width="1.8"/>` +
    `<path d="M19.6 5.5l-.9 4.6-4.6-.9" stroke="${A}" stroke-width="1.8"/>` +
    `<circle cx="12" cy="19" r="2.1" fill="currentColor" stroke="none"/>`,
  stepInto:
    `<path d="M12 3.5v10" stroke="${A}" stroke-width="1.8"/>` +
    `<path d="M8 9.8l4 4 4-4" stroke="${A}" stroke-width="1.8"/>` +
    `<circle cx="12" cy="19" r="2.1" fill="currentColor" stroke="none"/>`,
  stepOut:
    `<path d="M12 14V4" stroke="${A}" stroke-width="1.8"/>` +
    `<path d="M8 7.7l4-4 4 4" stroke="${A}" stroke-width="1.8"/>` +
    `<circle cx="12" cy="19" r="2.1" fill="currentColor" stroke="none"/>`,
  chevron: `<path d="M9 6l6 6-6 6" stroke-width="2"/>`,
  text: `<path d="M5 7V5h14v2M12 5v14M9 19h6" stroke-width="1.8"/>`,
  tests:
    `<path d="M9 3.5h6M10 3.5v5.8L5 18a2 2 0 0 0 1.7 3h10.6A2 2 0 0 0 19 18l-5-8.7V3.5"/>` +
    `<path d="M7.2 14h9.6L19 18a2 2 0 0 1-1.7 3H6.7A2 2 0 0 1 5 18z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M10 3.5v5.8L5 18a2 2 0 0 0 1.7 3h10.6A2 2 0 0 0 19 18l-5-8.7V3.5"/>` +
    `<path d="M9.3 17.3l1.8 1.8 3.6-3.6" stroke="${OK}" stroke-width="1.8"/>`,
  bugReport:
    `<path d="M7.5 9.64A2.1 2.1 0 0 1 11.7 9.64"/>` +
    `<path d="M6.24 12.41A3.36 3.36 0 0 1 12.96 12.41L12.96 16.19A3.36 3.36 0 0 1 6.24 16.19Z"` +
    ` fill="${ACCENT_LIGHT}" stroke="currentColor"/><path d="M9.6 12.41L9.6 19.47" stroke-width="1.2"/>` +
    `<path d="M6.24 13.67L3.3 13.67M6.24 17.03L3.72 18.54M12.96 13.67L15.9 13.67M12.96 17.03L15.48 18.54M6.74 10.65` +
    `L4.56 9.05M12.46 10.65L14.64 9.05"/>` +
    `<circle cx="18.6" cy="5.4" r="4" fill="${ERR}" stroke="${ERR}" stroke-width="1"/>` +
    `<path d="M18.6 3.3v2.5" stroke="${PAPER}" stroke-width="1.6"/>` +
    `<circle cx="18.6" cy="7.9" r="0.9" fill="${PAPER}" stroke="none"/>`,
  debug:
    `<path d="M9.5 7.2A2.5 2.5 0 0 1 14.5 7.2"/>` +
    `<path d="M8 10.5A4 4 0 0 1 16 10.5L16 15A4 4 0 0 1 8 15Z" fill="${ACCENT_LIGHT}" stroke="currentColor"/>` +
    `<path d="M12 10.5L12 18.9" stroke-width="1.2"/>` +
    `<path d="M8 12L4.5 12M8 16L5 17.8M16 12L19.5 12M16 16L19 17.8M8.6 8.4L6 6.5M15.4 8.4L18 6.5"/>`,
  // The icons of the SubD mode: the cage as a quad grid in the isometric projection, grey where it exists and in the
  // accent where the command makes or changes it; flat where the command works on points and lines alone.
  subdBox:
    `<path d="M12 -0.6L18.75 3.3L12 7.2L5.25 3.3Z" fill="${ACCENT_LIGHT}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.25 3.3L12 7.2L12 15L5.25 11.1Z" fill="${ACCENT_MID}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M18.75 3.3L12 7.2L12 15L18.75 11.1Z" fill="${ACCENT_DARK}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.38 1.35L8.62 5.25" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M8.62 1.35L15.38 5.25" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M5.25 7.2L12 11.1" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M8.62 13.05L8.62 5.25" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M15.38 13.05L15.38 5.25" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M18.75 7.2L12 11.1" fill="none" stroke="${INK}" stroke-width="0.6"/>`,
  subdPlane:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdFace:
    `<path d="M10.65 11.42L19.21 14.8L13.35 18.7L4.79 15.32Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="10.65" cy="11.42" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="19.21" cy="14.8" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="13.35" cy="18.7" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="4.79" cy="15.32" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdImport:
    `<path d="M3.5 3L11 3L14 6L14 15L3.5 15Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11 3L11 6L14 6" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6 8.5L11.5 8.5" fill="none" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M6 11L11.5 11" fill="none" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M16.5 14.2L20.14 16.3L16.5 18.4L12.86 16.3Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10 18.5L13.2 17.6" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path d="M11.41` +
    ` 19.36L13.2 17.6L10.75 17.03" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  subdExtrude:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_MID}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${ACCENT_LIGHT}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L12 20L7.5 17.4Z" fill="${ACCENT_MID}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L12 14.8L12 20L16.5 17.4Z" fill="${ACCENT_DARK}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdInset:
    `<path d="M12 10.12L20.11 14.8L12 19.48L3.89 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 13.24L14.7 14.8L12 16.36L9.3 14.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 10.12L12 13.24" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M20.11 14.8L14.7 14.8" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 19.48L12 16.36" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.89 14.8L9.3 14.8" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  subdInsertLoop:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L16.5 17.4" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L7.5 17.4" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="16.5" cy="12.2" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.5" cy="17.4" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdOffsetEdges:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L7.5 17.4" fill="none" stroke="${REFERENCE}" stroke-width="${ACTION}"/>` +
    `<path d="M14.25 10.9L5.25 16.1" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18.75 13.5L9.75 18.7" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  subdInsertPoint:
    `<path d="M12 10.12L20.11 14.8L12 19.48L3.89 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.05 12.46L6.6 13.24" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="16.05" cy="12.46" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="6.6" cy="13.24" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdSubdivide:
    `<path d="M12 10.12L20.11 14.8L12 19.48L3.89 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.05 12.46L7.95 17.14" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M7.95 12.46L16.05 17.14" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="14.8" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.05" cy="12.46" r="1.3" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.95" cy="17.14" r="1.3" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.95" cy="12.46" r="1.3" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.05" cy="17.14" r="1.3" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdBevel:
    `<path d="M12 9L3.34 14L5.94 15.5L14.6 10.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.6 10.5L5.94 15.5L7.67 14.5L16.33 9.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.33 9.5L7.67 14.5L7.67 8.5L16.33 3.5Z" fill="${GREY_MID}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdBridge:
    `<path d="M12 6L16.16 8.4L12 10.8L7.84 8.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.84 8.4L12 10.8L7.84 13.2L3.69 10.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M3.69 10.8L7.84 13.2L3.69 15.6L-0.47 13.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdFillHole:
    `<path d="M12 7.4L15.46 9.4L12 11.4L8.54 9.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.54 9.4L12 11.4L8.54 13.4L5.07 11.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.46 9.4L18.93 11.4L15.46 13.4L12 11.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.07 11.4L8.54 13.4L5.07 15.4L1.61 13.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 11.4L15.46 13.4L12 15.4L8.54 13.4Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M18.93 11.4L22.39 13.4L18.93 15.4L15.46 13.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.54 13.4L12 15.4L8.54 17.4L5.07 15.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.46 13.4L18.93 15.4L15.46 17.4L12 15.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 15.4L15.46 17.4L12 19.4L8.54 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdWeld:
    `<circle cx="5.5" cy="12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="18.5" cy="12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M8 12L10.2 12" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/><path d="M8` +
    ` 13.21L10.2 12L8 10.79" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M16 12L13.8 12" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/><path d="M16` +
    ` 10.79L13.8 12L16 13.21" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="2.4" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdWeldByDistance:
    `<circle cx="12" cy="12" r="8.4" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<circle cx="8.6" cy="9.4" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="15.2" cy="10.2" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="10.6" cy="15.2" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="14.6" cy="15.4" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M8.6 9.4L11 11.4" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"/><path` +
    ` d="M8.98 11.01L11 11.4L10.25 9.49" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${GUIDE_WIDTH}"/>` +
    `<path d="M15.2 10.2L13 11.4" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"/><path` +
    ` d="M14.11 9.67L13 11.4L15.05 11.41" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${GUIDE_WIDTH}"/>` +
    `<circle cx="12" cy="12.6" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdStitch:
    `<path d="M4 3.5L9 6L4 10L9 13L4 17L9 19.5" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${ACTION}"/>` +
    `<path d="M20 3.5L15 6L20 10L15 13L20 17L15 19.5" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${ACTION}"/>` +
    `<path d="M9 6L15 6" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M9 13L15 13" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M9 19.5L15 19.5" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdUnweld:
    `<path d="M10 8.5L13.98 10.8L10 13.1L6.02 10.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.58 11.38L19.56 13.68L15.58 15.97L11.6 13.68Z" fill="${GREY_LIGHT}"` +
    ` stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M13.98 10.8L10 13.1" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M15.58 11.38L11.6 13.68" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdDelete:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="none" stroke="${A}" stroke-width="${OUTLINE}"` +
    ` stroke-dasharray="1.6 1.4"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.3 12.6L9.7 17" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M5.3 17L9.7 12.6" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdDissolve:
    `<path d="M12 8L19.62 12.4L15.81 14.6L8.19 10.2Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.81 10.2L12 12.4" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<circle cx="15.81" cy="10.2" r="1.0" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="12.4" r="1.0" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M12 14.8L15.81 17L12 19.2L8.19 17Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.81 17L19.62 19.2L15.81 21.4L12 19.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdCollapse:
    `<path d="M4 12L20 12" fill="none" stroke="${REFERENCE}" stroke-width="${ACTION}"/>` +
    `<circle cx="4" cy="12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="20" cy="12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M6.5 12L10.2 12" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path d="M8` +
    ` 13.21L10.2 12L8 10.79" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.5 12L13.8 12" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path d="M16` +
    ` 10.79L13.8 12L16 13.21" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdSpinEdge:
    `<path d="M12 10.12L20.11 14.8L12 19.48L3.89 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 10.12L12 19.48" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M20.11 14.8L3.89 14.8" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="10.12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="20.11" cy="14.8" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="19.48" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="3.89" cy="14.8" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdDuplicate:
    `<path d="M8.4 6.6L11.69 8.5L8.4 10.4L5.11 8.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.11 8.5L8.4 10.4L5.11 12.3L1.82 10.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11.69 8.5L14.98 10.4L11.69 12.3L8.4 10.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.4 10.4L11.69 12.3L8.4 14.2L5.11 12.3Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15 11.6L18.29 13.5L15 15.4L11.71 13.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11.71 13.5L15 15.4L11.71 17.3L8.42 15.4Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M18.29 13.5L21.58 15.4L18.29 17.3L15 15.4Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15 15.4L18.29 17.3L15 19.2L11.71 17.3Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdDetach:
    `<path d="M10.4 9L14.21 11.2L10.4 13.4L6.59 11.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M6.59 11.2L10.4 13.4L6.59 15.6L2.78 13.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.21 11.2L18.02 13.4L14.21 15.6L10.4 13.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10.4 9.44L14.21 11.64L10.4 13.84L6.59 11.64Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdSlice:
    `<path d="M12 10.8L15.98 13.1L12 15.4L8.02 13.1Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.02 13.1L12 15.4L8.02 17.7L4.03 15.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.98 13.1L19.97 15.4L15.98 17.7L12 15.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 15.4L15.98 17.7L12 20L8.02 17.7Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M17.18 5.51L6.82 11.49L6.82 21.15L17.18 15.17Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" fill-opacity="0.55"/>` +
    `<path d="M15.98 13.1L8.02 17.7" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdSlide:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L16.5 17.4" fill="none" stroke="${REFERENCE}" stroke-width="${ACTION}"/>` +
    `<path d="M13.35 10.38L18.98 13.63" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path` +
    ` d="M16.47 13.58L18.98 13.63L17.68 11.48" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="16.5" cy="12.2" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdSmooth:
    `<path d="M2.5 15.5L7 7.5L12 16L17 8L21.5 14" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M2.5 15.5C6 8 9 8 12 12C15 16 18 15 21.5 11" fill="none" stroke="${A}"` +
    ` stroke-width="${ACTION}"/>` +
    `<circle cx="2.5" cy="15.5" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7" cy="7.5" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="16" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="17" cy="8" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="21.5" cy="14" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdFlatten:
    `<path d="M12 11.94L20.76 17L12 22.06L3.24 17Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" fill-opacity="0.7"/>` +
    `<path d="M12.4 7.57L12.4 14.47" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<circle cx="12.4" cy="7.57" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12.4" cy="14.47" r="1.2" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M15.59 20.91L15.59 17.23" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<circle cx="15.59" cy="20.91" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="15.59" cy="17.23" r="1.2" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M10.01 12.63L10.01 18.15" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<circle cx="10.01" cy="12.63" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="10.01" cy="18.15" r="1.2" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdStraighten:
    `<path d="M3 20L21 4" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M3 9L8 16L13 8L18 15L21 11" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="3" cy="9" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="8" cy="16" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="13" cy="8" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="18" cy="15" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="21" cy="11" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdCircularize:
    `<circle cx="12" cy="12" r="7.8" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M12 4L19.5 9.2L17.8 18L7.6 18.6L4.2 9Z" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="4" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="19.5" cy="9.2" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="17.8" cy="18" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.6" cy="18.6" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="4.2" cy="9" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdSetPosition:
    `<path d="M4 19L20 19" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M4 19L4 4" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M14 19L14 9" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M4 9L14 9" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<circle cx="14" cy="9" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M14 14L14 10.4" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path d="M14.99` +
    ` 12.2L14 10.4L13.01 12.2" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  subdCrease:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L7.5 17.4" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="16.5" cy="12.2" r="1.0" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.5" cy="17.4" r="1.0" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdUncrease:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L7.5 17.4" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M16.5 12.2L7.5 17.4" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="16.5" cy="12.2" r="1.0" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.5" cy="17.4" r="1.0" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdSharpness:
    `<path d="M5 18L5 6" fill="none" stroke="${A}" stroke-width="0.9"/>` +
    `<path d="M10 18L10 6" fill="none" stroke="${A}" stroke-width="1.8"/>` +
    `<path d="M15 18L15 6" fill="none" stroke="${A}" stroke-width="2.7"/>` +
    `<path d="M3 20.5L20 20.5" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.5 3.5L19.5 3.5" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"/><path` +
    ` d="M17.7 4.49L19.5 3.5L17.7 2.51" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"/>`,
  subdFreeze:
    `<path d="M14.5 12L20.5 12" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18 12L19.91 10.9" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18 12L19.91 13.1" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M13.25 14.17L16.25 19.36" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M15 17.2L16.91 18.3" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M15 17.2L15 19.4" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M10.75 14.17L7.75 19.36" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9 17.2L9 19.4" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9 17.2L7.09 18.3" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9.5 12L3.5 12" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6 12L4.09 13.1" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6 12L4.09 10.9" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M10.75 9.83L7.75 4.64" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9 6.8L7.09 5.7" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9 6.8L9 4.6" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M13.25 9.83L16.25 4.64" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M15 6.8L15 4.6" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M15 6.8L16.91 5.7" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="1.6" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdUnfreeze:
    `<path d="M14.5 12L20.5 12" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M13.25 14.17L16.25 19.36" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M10.75 14.17L7.75 19.36" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M9.5 12L3.5 12" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M10.75 9.83L7.75 4.64" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M13.25 9.83L16.25 4.64" fill="none" stroke="${REFERENCE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<circle cx="12" cy="12" r="1.9000000000000001" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdMirrorSymmetry:
    `<path d="M12 10L15.98 12.3L8.02 16.9L4.03 14.6Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.98 12.3L19.97 14.6L12 19.2L8.02 16.9Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M17.18 5.17L6.82 11.15L6.82 19.89L17.18 13.91Z" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.5 1.7"/>`,
  subdRadialSymmetry:
    `<path d="M14.97 11.58L19.92 10.89L13.11 4.08L12.42 9.03Z" fill="${GREY_LIGHT}"` +
    ` stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M11.58 9.03L10.89 4.08L4.08 10.89L9.03 11.58Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.03 12.42L4.08 13.11L10.89 19.92L11.58 14.97Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12.42 14.97L13.11 19.92L19.92 13.11L14.97 12.42Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="1.2" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdClearSymmetry:
    `<path d="M12 10L15.98 12.3L8.02 16.9L4.03 14.6Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15.98 12.3L19.97 14.6L12 19.2L8.02 16.9Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9 11.6L15 17.6" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M9 17.6L15 11.6" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdVertices:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="9.6" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.5" cy="12.2" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="2.99" cy="14.8" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.5" cy="12.2" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="14.8" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.5" cy="17.4" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="21.01" cy="14.8" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.5" cy="17.4" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="20" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="14.8" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.5" cy="17.4" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdEdges:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L12 14.8" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M12 14.8L16.5 17.4" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdFaces:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdLoop:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L16.5 17.4" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdRing:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.25 10.9L18.75 13.5" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M9.75 13.5L14.25 16.1" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M5.25 16.1L9.75 18.7" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdGrow:
    `<circle cx="12" cy="12" r="2.6" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="8" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M14.55 14.55L17.09 17.09" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path` +
    ` d="M15.12 16.52L17.09 17.09L16.52 15.12" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9.45 14.55L6.91 17.09" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path` +
    ` d="M7.48 15.12L6.91 17.09L8.88 16.52" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9.45 9.45L6.91 6.91" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path d="M8.88` +
    ` 7.48L6.91 6.91L7.48 8.88" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M14.55 9.45L17.09 6.91" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path` +
    ` d="M16.52 8.88L17.09 6.91L15.12 7.48" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  subdShrink:
    `<circle cx="12" cy="12" r="8" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="12" r="2.6" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"` +
    ` stroke-dasharray="1.5 1.7"/>` +
    `<path d="M17.09 17.09L14.69 14.69" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path` +
    ` d="M16.66 15.26L14.69 14.69L15.26 16.66" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6.91 17.09L9.31 14.69" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path` +
    ` d="M8.74 16.66L9.31 14.69L7.34 15.26" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6.91 6.91L9.31 9.31" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path d="M7.34` +
    ` 8.74L9.31 9.31L8.74 7.34" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.09 6.91L14.69 9.31" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/><path` +
    ` d="M15.26 7.34L14.69 9.31L16.66 8.74" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  subdBetween:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 9.6L16.5 12.2L12 14.8L16.5 17.4" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="9.6" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.5" cy="17.4" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdSimilar:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M16.5 12.2L21.01 14.8" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M7.5 17.4L12 20" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdAll:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="12" cy="9.6" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.5" cy="12.2" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="2.99" cy="14.8" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.5" cy="12.2" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="14.8" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="7.5" cy="17.4" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="21.01" cy="14.8" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="16.5" cy="17.4" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="20" r="1.6" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdInvert:
    `<path d="M12 9.6L16.5 12.2L12 14.8L7.5 12.2Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 12.2L12 14.8L7.5 17.4L2.99 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.5 12.2L21.01 14.8L16.5 17.4L12 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 14.8L16.5 17.4L12 20L7.5 17.4Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdLinked:
    `<path d="M7.4 5.6L11.04 7.7L7.4 9.8L3.76 7.7Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M13.8 9.4L17.44 11.5L13.8 13.6L10.16 11.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.4 13.6L11.04 15.7L7.4 17.8L3.76 15.7Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdDisplayBox:
    `<path d="M12 -1L18.93 3L12 7L5.07 3Z" fill="${GREY_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M5.07 3L12 7L12 15L5.07 11Z" fill="${GREY_MID}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M18.93 3L12 7L12 15L18.93 11Z" fill="${GREY_DARK}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdDisplayBoth:
    `<circle cx="12" cy="12" r="7.2" fill="${ACCENT_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="10.4" cy="10.2" r="3.4" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M12 -1L18.93 3L12 7L5.07 3Z" fill="none" stroke="${REFERENCE}" stroke-width="0.9"/>` +
    `<path d="M5.07 3L12 7L12 15L5.07 11Z" fill="none" stroke="${REFERENCE}" stroke-width="0.9"/>` +
    `<path d="M18.93 3L12 7L12 15L18.93 11Z" fill="none" stroke="${REFERENCE}" stroke-width="0.9"/>`,
  subdDisplaySmooth:
    `<circle cx="12" cy="12" r="7.8" fill="${ACCENT_DARK}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<circle cx="11" cy="11" r="5.4" fill="${ACCENT_MID}" stroke="none"/>` +
    `<circle cx="10" cy="10" r="3" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<circle cx="12" cy="12" r="7.8" fill="none" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  subdCheck:
    `<path d="M11 6.4L14.81 8.6L11 10.8L7.19 8.6Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.19 8.6L11 10.8L7.19 13L3.38 10.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.81 8.6L18.62 10.8L14.81 13L11 10.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11 10.8L14.81 13L11 15.2L7.19 13Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="17.5" cy="16.5" r="4.4" fill="${PAPER}" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M20.6 19.6L22.6 21.6" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M15.4 16.6L17 18L19.6 15.2" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  subdExport:
    `<path d="M3.5 4L3.5 17L14.5 17L14.5 4" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M3.5 4L14.5 4" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M4 17L9 20L14 17" fill="none" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M10 11L21 11" fill="none" stroke="${A}" stroke-width="${ACTION}"/><path d="M18.4 12.43L21` +
    ` 11L18.4 9.57" fill="none" stroke="${A}" stroke-width="${ACTION}"/>`,
  subdDisc:
    `<ellipse cx="12" cy="13" rx="9" ry="5.2" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<ellipse cx="12" cy="13" rx="3.4" ry="2" fill="${PAPER}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M15.14 13.77L20.31 14.99" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M13.3 14.85L15.44 17.8" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M10.7 14.85L8.56 17.8" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M8.86 13.77L3.69 14.99" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M8.86 12.23L3.69 11.01" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M10.7 11.15L8.56 8.2" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M13.3 11.15L15.44 8.2" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M15.14 12.23L20.31 11.01" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<ellipse cx="12" cy="13" rx="6.48" ry="3.76" fill="none" stroke="${A}" stroke-width="0.7"/>`,
  subdCylinder:
    `<path d="M5.5 7.5L5.5 17A6.5 3.75 0 0 0 18.5 17L18.5 7.5" fill="${ACCENT_MID}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.5 12.25A6.5 3.75 0 0 0 18.5 12.25" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<ellipse cx="12" cy="7.5" rx="6.5" ry="3.75" fill="${ACCENT_LIGHT}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.75 10.75L8.75 20.25" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M15.25 10.75L15.25 20.25" fill="none" stroke="${INK}" stroke-width="0.6"/>`,
  subdCone:
    `<path d="M4.5 17L12 3L19.5 17A7.5 4.3 0 0 1 4.5 17Z" fill="${ACCENT_MID}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 3L8.25 20.72" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M12 3L15.75 20.72" fill="none" stroke="${INK}" stroke-width="0.6"/>` +
    `<path d="M8.25 13A3.75 2.15 0 0 0 15.75 13" fill="none" stroke="${INK}" stroke-width="0.6"/>`,
  subdSphere:
    `<circle cx="12" cy="12.5" r="8.5" fill="${ACCENT_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.5 12.5A8.5 3.4 0 0 0 20.5 12.5" fill="none" stroke="${INK}" stroke-width="0.7"/>` +
    `<path d="M3.5 12.5A8.5 3.4 0 0 1 20.5 12.5" fill="none" stroke="${INK}" stroke-width="0.7"` +
    ` stroke-dasharray="1.5 1.5"/>` +
    `<ellipse cx="12" cy="12.5" rx="3.57" ry="8.5" fill="none" stroke="${INK}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="4" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="21" r="1.1" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdQuadball:
    `<circle cx="12" cy="12" r="8.5" fill="${ACCENT_LIGHT}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M9.11 4.01Q8.09 12 9.11 19.99" fill="none" stroke="${INK}" stroke-width="0.7"/>` +
    `<path d="M4.01 9.11Q12 8.09 19.99 9.11" fill="none" stroke="${INK}" stroke-width="0.7"/>` +
    `<path d="M14.89 4.01Q15.91 12 14.89 19.99" fill="none" stroke="${INK}" stroke-width="0.7"/>` +
    `<path d="M4.01 14.89Q12 15.91 19.99 14.89" fill="none" stroke="${INK}" stroke-width="0.7"/>`,
  subdTorus:
    `<path d="M2.5 12.5A9.5 5.6 0 0 1 21.5 12.5A9.5 5.6 0 0 1 2.5 12.5ZM7 12.5A5 2.4 0 0 0 17 12.5A5 2.4 0 0` +
    ` 0 7 12.5Z" fill="${ACCENT_MID}" stroke="${INK}" stroke-width="${OUTLINE}" fill-rule="evenodd"/>` +
    `<path d="M4.2 11.2A8 4.5 0 0 1 19.8 11.2" fill="none" stroke="${ACCENT_LIGHT}" stroke-width="1.4"/>` +
    `<path d="M7 12.5A5 2.4 0 0 0 17 12.5" fill="none" stroke="${ACCENT_DARK}" stroke-width="1.2"/>`,
  subdExtrudeCurves:
    `<path d="M3 17.5L7.5 14.5L12 17L16.5 14L21 16.5L21 7.5L16.5 5L12 8L7.5 5.5L3 8.5Z"` +
    ` fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M7.5 14.5L7.5 5.5" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M12 17L12 8" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M16.5 14L16.5 5" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M3 13L21 12" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M3 17.5L7.5 14.5L12 17L16.5 14L21 16.5" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${ACTION}"/>`,
  subdRevolve:
    `<path d="M12 2.5L12 21.5" fill="none" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}"` +
    ` stroke-dasharray="2 1.6"/>` +
    `<path d="M12 5C16.5 5.5 17 11 14.5 13.5C13.5 15 15 17.5 12 18.5" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 5C16.5 5.5 17 11 14.5 13.5C13.5 15 15 17.5 12 18.5C9 17.5 10.5 15 9.5 13.5C7 11 7.5 5.5 12` +
    ` 5Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M14.5 13.5C13 14.7 11 14.7 9.5 13.5" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M15.6 8.4C14 9.6 10 9.6 8.4 8.4" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M12 5C16.5 5.5 17 11 14.5 13.5C13.5 15 15 17.5 12 18.5" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${ACTION}"/>`,
  subdSweep:
    `<path d="M3 17L9 21L9 15L3 11Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3 11C9 5 15 5 21 8L21 14C15 11 9 11 3 17Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M6 14C11 8.5 15 8.5 21 11" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M9 8.4L9 14" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M15 7.1L15 12" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M3 14C9 8 15 8 21 11" fill="none" stroke="${REFERENCE}" stroke-width="${ACTION}"/>`,
  subdPipe:
    `<path d="M3.5 17C8 17 9 8 13.5 7C16 6.5 18 8 19 10L15.5 12.5C15 11.5 14.5 11 13.5 11.5C11.5 12.5 11 21` +
    ` 3.5 21Z" fill="${ACCENT_MID}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3.5 19C9 19 10 10 14 9.2C16 8.8 17 9.6 17.3 11.3" fill="none" stroke="${ACCENT_LIGHT}"` +
    ` stroke-width="1.2"/>` +
    `<ellipse cx="3.8" cy="19" rx="1.3" ry="2.1" fill="${PAPER}" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<ellipse cx="17.3" cy="11.2" rx="2.3" ry="1.4" fill="${ACCENT_LIGHT}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}" transform="rotate(-30 17.3 11.2)"/>`,
  subdLoft:
    `<path d="M3 18C6 14.5 6 9.5 4.5 6.5L10.5 5C11 8 11 13 9.5 16.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.5 16.5C11 13 11 8 10.5 5L16 6.5C17 9.5 17 14 15 17.5Z" fill="${ACCENT_MID}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M15 17.5C17 14 17 9.5 16 6.5L21 8C21.5 11 21.5 15 20 18.5Z" fill="${ACCENT_LIGHT}"` +
    ` stroke="${A}" stroke-width="${OUTLINE}"/>` +
    `<path d="M3 18C6 14.5 6 9.5 4.5 6.5" fill="none" stroke="${REFERENCE}" stroke-width="${ACTION}"/>` +
    `<path d="M20 18.5C21.5 15 21.5 11 21 8" fill="none" stroke="${REFERENCE}" stroke-width="${ACTION}"/>`,
  subdFromFaces:
    `<path d="M3 14C6 8 14 6 21 9C19 14 14 19 9 20C6 19 4 17 3 14Z" fill="${GREY_LIGHT}"` +
    ` stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M6 14.5L12.5 9.5L18 12.5L12 17Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${OUTLINE}" fill-opacity="0.7"/>` +
    `<path d="M9.2 12L15.2 15" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M9.2 12L15.2 15" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<path d="M9.2 15.7L15.2 11" fill="none" stroke="${A}" stroke-width="0.7"/>` +
    `<circle cx="6" cy="14.5" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12.5" cy="9.5" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="18" cy="12.5" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="17" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdInterpolate:
    `<path d="M3 17.5L8 5.5L13 18L18 4.5L21.5 14" fill="none" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M3 15C6 6 10 6 13 14C15 18 17 4 21.5 12" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="3" cy="15" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="8" cy="8.5" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="13" cy="14" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="18" cy="9.7" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="21.5" cy="12" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdThicken:
    `<path d="M2.65 17L12 22.4L12 17L2.65 11.6Z" fill="${ACCENT_MID}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 22.4L21.35 17L21.35 11.6L12 17Z" fill="${ACCENT_DARK}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 6.2L21.35 11.6L12 17L2.65 11.6Z" fill="${ACCENT_LIGHT}" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  subdPull:
    `<path d="M3 19C8 13 16 13 21 19L21 21.5L3 21.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 3L12 12.2" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<path d="M9.6 9.8L12 12.4L14.4 9.8" fill="none" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="3.2" r="1.7" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="14.3" r="1.7" fill="${A}" stroke="${PAPER}" stroke-width="0.7"/>`,
  subdMatch:
    `<path d="M2.5 17C7 6 17 6 21.5 17" fill="none" stroke="${REFERENCE}" stroke-width="${ACTION}"/>` +
    `<path d="M3.5 14C7 8 17 8 20.5 14" fill="none" stroke="${A}" stroke-width="${ACTION}"` +
    ` stroke-dasharray="3 2"/>` +
    `<circle cx="3.5" cy="14" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="12" cy="9.2" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<circle cx="20.5" cy="14" r="1.3" fill="${INK}" stroke="${PAPER}" stroke-width="0.7"/>` +
    `<path d="M20.5 14L22 17.5" fill="none" stroke="${A}" stroke-width="${OUTLINE}"/>`,
  assembly:
    `<path d="M12 6.21L22.29 12.15L12 18.09L1.71 12.15Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M1.71 12.15L12 18.09L12 19.08L1.71 13.14Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M22.29 12.15L12 18.09L12 19.08L22.29 13.14Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 6.21L22.29 12.15L22.29 13.14L12 19.08L1.71 13.14L1.71 12.15Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M1.71 12.15L12 18.09L22.29 12.15M12 18.09L12 19.08" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 2.58L16.57 5.22L12 7.86L7.43 5.22Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M7.43 5.22L12 7.86L12 13.14L7.43 10.5Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M16.57 5.22L12 7.86L12 13.14L16.57 10.5Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 2.58L16.57 5.22L16.57 10.5L12 13.14L7.43 10.5L7.43 5.22Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.43 5.22L12 7.86L16.57 5.22M12 7.86L12 13.14" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  insertComponent:
    `<path d="M12 8.67L22.2 14.56L12 20.45L1.8 14.56Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M1.8 14.56L12 20.45L12 21.38L1.8 15.49Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M22.2 14.56L12 20.45L12 21.38L22.2 15.49Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 8.67L22.2 14.56L22.2 15.49L12 21.38L1.8 15.49L1.8 14.56Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M1.8 14.56L12 20.45L22.2 14.56M12 20.45L12 21.38" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 -0.32L16.56 2.31L12 4.95L7.44 2.31Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M7.44 2.31L12 4.95L12 10.22L7.44 7.59Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M16.56 2.31L12 4.95L12 10.22L16.56 7.59Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 -0.32L16.56 2.31L16.56 7.59L12 10.22L7.44 7.59L7.44 2.31Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.44 2.31L12 4.95L16.56 2.31M12 4.95L12 10.22" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 8.21L12 13.01" stroke="${A}" stroke-width="1.3"/>` +
    `<path d="M12.8 11.62L12 13.01L11.2 11.62Z" fill="${A}" stroke="${A}" stroke-width="0.6"/>`,
  newComponent:
    `<path d="M11 8.27L21.2 14.16L11 20.05L0.8 14.16Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M0.8 14.16L11 20.05L11 20.98L0.8 15.09Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M21.2 14.16L11 20.05L11 20.98L21.2 15.09Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M11 8.27L21.2 14.16L21.2 15.09L11 20.98L0.8 15.09L0.8 14.16Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M0.8 14.16L11 20.05L21.2 14.16M11 20.05L11 20.98" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11 6.1L15.56 8.73L11 11.37L6.44 8.73Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M6.44 8.73L11 11.37L11 16.64L6.44 14Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M15.56 8.73L11 11.37L11 16.64L15.56 14Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M11 6.1L15.56 8.73L15.56 14L11 16.64L6.44 14L6.44 8.73Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M6.44 8.73L11 11.37L15.56 8.73M11 11.37L11 16.64" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M19 2.5v6M16 5.5h6" stroke="${A}" stroke-width="1.8"/>`,
  editInContext:
    `<path d="M10.5 7.67L20.7 13.56L10.5 19.45L0.3 13.56Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M0.3 13.56L10.5 19.45L10.5 20.38L0.3 14.49Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.7 13.56L10.5 19.45L10.5 20.38L20.7 14.49Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M10.5 7.67L20.7 13.56L20.7 14.49L10.5 20.38L0.3 14.49L0.3 13.56Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M0.3 13.56L10.5 19.45L20.7 13.56M10.5 19.45L10.5 20.38" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10.5 3.64L15.06 6.27L10.5 8.91L5.94 6.27Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M5.94 6.27L10.5 8.91L10.5 14.18L5.94 11.54Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M15.06 6.27L10.5 8.91L10.5 14.18L15.06 11.54Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M10.5 3.64L15.06 6.27L15.06 11.54L10.5 14.18L5.94 11.54L5.94 6.27Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.94 6.27L10.5 8.91L15.06 6.27M10.5 8.91L10.5 14.18" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M13.5 21.5l.7-2.9 6.6-6.6a1.1 1.1 0 0 1 1.5 0l.7.7a1.1 1.1 0 0 1 0 1.5l-6.6 6.6z"` +
    ` fill="${PAPER}" stroke="${INK}" stroke-width="1.2"/>`,
  exitInContext:
    `<path d="M10.5 7.67L20.7 13.56L10.5 19.45L0.3 13.56Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M0.3 13.56L10.5 19.45L10.5 20.38L0.3 14.49Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.7 13.56L10.5 19.45L10.5 20.38L20.7 14.49Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M10.5 7.67L20.7 13.56L20.7 14.49L10.5 20.38L0.3 14.49L0.3 13.56Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M0.3 13.56L10.5 19.45L20.7 13.56M10.5 19.45L10.5 20.38" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10.5 3.64L15.06 6.27L10.5 8.91L5.94 6.27Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M5.94 6.27L10.5 8.91L10.5 14.18L5.94 11.54Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M15.06 6.27L10.5 8.91L10.5 14.18L15.06 11.54Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M10.5 3.64L15.06 6.27L15.06 11.54L10.5 14.18L5.94 11.54L5.94 6.27Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.94 6.27L10.5 8.91L15.06 6.27M10.5 8.91L10.5 14.18" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<circle cx="17.5" cy="17.5" r="5.2" fill="${OK}" stroke="${PAPER}" stroke-width="1.2"/>` +
    `<path d="M15 17.6l1.8 1.8 3.4-3.6" stroke="${PAPER}" stroke-width="1.7"/>`,
  updateInContext:
    `<path d="M12 8.53L22.55 14.62L15.01 18.97L4.47 12.88Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M4.47 12.88L15.01 18.97L15.01 19.84L4.47 13.75Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M22.55 14.62L15.01 18.97L15.01 19.84L22.55 15.49Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 8.53L22.55 14.62L22.55 15.49L15.01 19.84L4.47 13.75L4.47 12.88Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M4.47 12.88L15.01 18.97L22.55 14.62M15.01 18.97L15.01 19.84" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.99 6.79L12.5 8.82L8.99 10.85L5.47 8.82Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.47 8.82L8.99 10.85L8.99 14.91L5.47 12.88Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M12.5 8.82L8.99 10.85L8.99 14.91L12.5 12.88Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M8.99 6.79L12.5 8.82L12.5 12.88L8.99 14.91L5.47 12.88L5.47 8.82Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.47 8.82L8.99 10.85L12.5 8.82M8.99 10.85L8.99 14.91" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M18.03 8.53L21.54 10.56L18.03 12.59L14.51 10.56Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M14.51 10.56L18.03 12.59L18.03 16.65L14.51 14.62Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M21.54 10.56L18.03 12.59L18.03 16.65L21.54 14.62Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M18.03 8.53L21.54 10.56L21.54 14.62L18.03 16.65L14.51 14.62L14.51 10.56Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.51 10.56L18.03 12.59L21.54 10.56M18.03 12.59L18.03 16.65" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.4 4.6L8.6 1.6L13.2 1.9L16.4 4.5" stroke="${A}" stroke-width="1.3"/>` +
    `<path d="M15.82 3L16.4 4.5L14.82 4.24Z" fill="${A}" stroke="${A}" stroke-width="0.6"/>`,
  componentLinearPattern:
    `<path d="M6.6 7.91L20.94 16.19L17.36 18.26L3.01 9.98Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M3.01 9.98L17.36 18.26L17.36 18.95L3.01 10.67Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M20.94 16.19L17.36 18.26L17.36 18.95L20.94 16.88Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M6.6 7.91L20.94 16.19L20.94 16.88L17.36 18.95L3.01 10.67L3.01 9.98Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M3.01 9.98L17.36 18.26L20.94 16.19M17.36 18.26L17.36 18.95" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M6.6 5.84L8.99 7.22L6.6 8.6L4.21 7.22Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M4.21 7.22L6.6 8.6L6.6 11.36L4.21 9.98Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M8.99 7.22L6.6 8.6L6.6 11.36L8.99 9.98Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M6.6 5.84L8.99 7.22L8.99 9.98L6.6 11.36L4.21 9.98L4.21 7.22Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M4.21 7.22L6.6 8.6L8.99 7.22M6.6 8.6L6.6 11.36" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M11.98 8.95L14.37 10.32L11.98 11.71L9.59 10.32Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M9.59 10.32L11.98 11.71L11.98 14.46L9.59 13.08Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M14.37 10.32L11.98 11.71L11.98 14.46L14.37 13.08Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M11.98 8.95L14.37 10.32L14.37 13.08L11.98 14.46L9.59 13.08L9.59 10.32Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.59 10.32L11.98 11.71L14.37 10.32M11.98 11.71L11.98 14.46" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M17.36 12.05L19.75 13.43L17.36 14.81L14.97 13.43Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M14.97 13.43L17.36 14.81L17.36 17.57L14.97 16.19Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M19.75 13.43L17.36 14.81L17.36 17.57L19.75 16.19Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M17.36 12.05L19.75 13.43L19.75 16.19L17.36 17.57L14.97 16.19L14.97 13.43Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.97 13.43L17.36 14.81L19.75 13.43M17.36 14.81L17.36 17.57" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  componentCircularPattern:
    `<path d="M12 8.11L22.13 13.96L12 19.81L1.87 13.96Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M1.87 13.96L12 19.81L12 20.4L1.87 14.55Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M22.13 13.96L12 19.81L12 20.4L22.13 14.55Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 8.11L22.13 13.96L22.13 14.55L12 20.4L1.87 14.55L1.87 13.96Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M1.87 13.96L12 19.81L22.13 13.96M12 19.81L12 20.4" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 7.56L14.03 8.73L12 9.9L9.97 8.73Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M9.97 8.73L12 9.9L12 12.24L9.97 11.07Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M14.03 8.73L12 9.9L12 12.24L14.03 11.07Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 7.56L14.03 8.73L14.03 11.07L12 12.24L9.97 11.07L9.97 8.73Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.97 8.73L12 9.9L14.03 8.73M12 9.9L12 12.24" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 13.96L12 9.48" stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M17.02 10.45L19.04 11.62L17.02 12.79L14.99 11.62Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M14.99 11.62L17.02 12.79L17.02 15.13L14.99 13.96Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M19.04 11.62L17.02 12.79L17.02 15.13L19.04 13.96Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M17.02 10.45L19.04 11.62L19.04 13.96L17.02 15.13L14.99 13.96L14.99 11.62Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.99 11.62L17.02 12.79L19.04 11.62M17.02 12.79L17.02 15.13" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M6.98 10.45L9.01 11.62L6.98 12.79L4.96 11.62Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M4.96 11.62L6.98 12.79L6.98 15.13L4.96 13.96Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M9.01 11.62L6.98 12.79L6.98 15.13L9.01 13.96Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M6.98 10.45L9.01 11.62L9.01 13.96L6.98 15.13L4.96 13.96L4.96 11.62Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M4.96 11.62L6.98 12.79L9.01 11.62M6.98 12.79L6.98 15.13" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 13.35L14.03 14.52L12 15.69L9.97 14.52Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M9.97 14.52L12 15.69L12 18.03L9.97 16.86Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M14.03 14.52L12 15.69L12 18.03L14.03 16.86Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 13.35L14.03 14.52L14.03 16.86L12 18.03L9.97 16.86L9.97 14.52Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M9.97 14.52L12 15.69L14.03 14.52M12 15.69L12 18.03" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  mirrorComponents:
    `<path d="M12 6.08L22.39 12.08L15.74 15.92L5.35 9.92Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.35 9.92L15.74 15.92L15.74 16.64L5.35 10.64Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M22.39 12.08L15.74 15.92L15.74 16.64L22.39 12.8Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 6.08L22.39 12.08L22.39 12.8L15.74 16.64L5.35 10.64L5.35 9.92Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.35 9.92L15.74 15.92L22.39 12.08M15.74 15.92L15.74 16.64" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M10.96 4.28L13.87 5.96L10.96 7.64L8.05 5.96Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M8.05 5.96L10.96 7.64L10.96 11L8.05 9.32Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M13.87 5.96L10.96 7.64L10.96 11L13.87 9.32Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M10.96 4.28L13.87 5.96L13.87 9.32L10.96 11L8.05 9.32L8.05 5.96Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.05 5.96L10.96 7.64L13.87 5.96M10.96 7.64L10.96 11" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M17.61 8.84L10.13 13.16L10.13 6.92L17.61 2.6Z" fill="${GREY_LIGHT}" fill-opacity="0.7"` +
    ` stroke="${REFERENCE}" stroke-width="${OUTLINE}"/>` +
    `<path d="M16.78 7.64L19.69 9.32L16.78 11L13.87 9.32Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M13.87 9.32L16.78 11L16.78 14.36L13.87 12.68Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M19.69 9.32L16.78 11L16.78 14.36L19.69 12.68Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M16.78 7.64L19.69 9.32L19.69 12.68L16.78 14.36L13.87 12.68L13.87 9.32Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M13.87 9.32L16.78 11L19.69 9.32M16.78 11L16.78 14.36" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>`,
  moveComponent:
    `<path d="M12 6.79L24.16 13.81L18.08 17.32L5.92 10.3Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M5.92 10.3L18.08 17.32L18.08 18.13L5.92 11.11Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M24.16 13.81L18.08 17.32L18.08 18.13L24.16 14.62Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 6.79L24.16 13.81L24.16 14.62L18.08 18.13L5.92 11.11L5.92 10.3Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M5.92 10.3L18.08 17.32L24.16 13.81M18.08 17.32L18.08 18.13" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11.3 3.95L14.81 5.98L14.81 10.03L11.3 12.05L7.79 10.03L7.79 5.98ZM7.79 5.98L11.3 8L14.81` +
    ` 5.98M11.3 8L11.3 12.05" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4` +
    ` 1.2"/>` +
    `<path d="M18.31 8L21.82 10.03L18.31 12.05L14.81 10.03Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M14.81 10.03L18.31 12.05L18.31 16.11L14.81 14.08Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M21.82 10.03L18.31 12.05L18.31 16.11L21.82 14.08Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M18.31 8L21.82 10.03L21.82 14.08L18.31 16.11L14.81 14.08L14.81 10.03Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.81 10.03L18.31 12.05L21.82 10.03M18.31 12.05L18.31 16.11" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M14.1 2.6L18.78 5.3" stroke="${A}" stroke-width="1.3"/>` +
    `<path d="M17.98 3.92L18.78 5.3L17.18 5.3Z" fill="${A}" stroke="${A}" stroke-width="0.6"/>`,
  explodedView:
    `<path d="M12 10.45L19.79 14.95L12 19.45L4.21 14.95Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M4.21 14.95L12 19.45L12 20.2L4.21 15.7Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M19.79 14.95L12 19.45L12 20.2L19.79 15.7Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 10.45L19.79 14.95L19.79 15.7L12 20.2L4.21 15.7L4.21 14.95Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M4.21 14.95L12 19.45L19.79 14.95M12 19.45L12 20.2" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 9.95L15.46 11.95L12 13.95L8.54 11.95Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M8.54 11.95L12 13.95L12 16.95L8.54 14.95Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M15.46 11.95L12 13.95L12 16.95L15.46 14.95Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 9.95L15.46 11.95L15.46 14.95L12 16.95L8.54 14.95L8.54 11.95Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.54 11.95L12 13.95L15.46 11.95M12 13.95L12 16.95" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M12 4.7L15.46 6.7L12 8.7L8.54 6.7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M8.54 6.7L12 8.7L12 11.2L8.54 9.2Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M15.46 6.7L12 8.7L12 11.2L15.46 9.2Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 4.7L15.46 6.7L15.46 9.2L12 11.2L8.54 9.2L8.54 6.7Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.54 6.7L12 8.7L15.46 6.7M12 8.7L12 11.2" stroke="${INK}" stroke-width="${OUTLINE}"/>` +
    `<path d="M12 0.7L15.46 2.7L12 4.7L8.54 2.7Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M8.54 2.7L12 4.7L12 6.95L8.54 4.95Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M15.46 2.7L12 4.7L12 6.95L15.46 4.95Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M12 0.7L15.46 2.7L15.46 4.95L12 6.95L8.54 4.95L8.54 2.7Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.54 2.7L12 4.7L15.46 2.7M12 4.7L12 6.95" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  replacePart:
    `<path d="M12 8.25L24.12 15.25L18.93 18.25L6.8 11.25Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M6.8 11.25L18.93 18.25L18.93 19L6.8 12Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M24.12 15.25L18.93 18.25L18.93 19L24.12 16Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M12 8.25L24.12 15.25L24.12 16L18.93 19L6.8 12L6.8 11.25Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M6.8 11.25L18.93 18.25L24.12 15.25M18.93 18.25L18.93 19" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M11.57 5.75L14.6 7.5L11.57 9.25L8.54 7.5Z" fill="${GREY_LIGHT}" stroke="none"/>` +
    `<path d="M8.54 7.5L11.57 9.25L11.57 12.75L8.54 11Z" fill="${GREY_MID}" stroke="none"/>` +
    `<path d="M14.6 7.5L11.57 9.25L11.57 12.75L14.6 11Z" fill="${GREY_DARK}" stroke="none"/>` +
    `<path d="M11.57 5.75L14.6 7.5L14.6 11L11.57 12.75L8.54 11L8.54 7.5Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M8.54 7.5L11.57 9.25L14.6 7.5M11.57 9.25L11.57 12.75" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M19.36 10.25L22.39 12L19.36 13.75L16.33 12Z" fill="${ACCENT_LIGHT}" stroke="none"/>` +
    `<path d="M16.33 12L19.36 13.75L19.36 17.25L16.33 15.5Z" fill="${ACCENT_MID}" stroke="none"/>` +
    `<path d="M22.39 12L19.36 13.75L19.36 17.25L22.39 15.5Z" fill="${ACCENT_DARK}" stroke="none"/>` +
    `<path d="M19.36 10.25L22.39 12L22.39 15.5L19.36 17.25L16.33 15.5L16.33 12Z" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M16.33 12L19.36 13.75L22.39 12M19.36 13.75L19.36 17.25" stroke="${INK}"` +
    ` stroke-width="${OUTLINE}"/>` +
    `<path d="M7.6 3.4L11.5 1.6L15.6 3.2" stroke="${A}" stroke-width="1.3"/>` +
    `<path d="M14.59 1.95L15.6 3.2L14.01 3.44Z" fill="${A}" stroke="${A}" stroke-width="0.6"/>` +
    `<path d="M16.2 19.4L12.4 21.1L8.6 19.6" stroke="${REFERENCE}" stroke-width="1.3"/>`,
  newAssembly:
    `<path d="M6 3h7.5L18 7.5V20a1 1 0 0 1-1 1H6a1 1 0 0 1-1-1V4a1 1 0 0 1 1-1z"/><path d="M13 3v5h5"/>` +
    `<path d="M8 18.5h8v-2.6H8z M10 15.9v-3.4h4v3.4" stroke="${A}" stroke-width="1.5"/>`,
  bom:
    `<rect x="3.5" y="4" width="17" height="16" rx="1"/><path d="M3.5 8.5h17M8.5 4v16M3.5 12.5h17M3.5` +
    ` 16.5h17"/>` +
    `<path d="M5.2 10.5h1.6M5.2 14.5h1.6M5.2 18.4h1.6" stroke="${A}" stroke-width="1.8"/>`,
  floatComponent:
    `<path d="M12 17V9.5" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<circle cx="12" cy="7.5" r="3" fill="${A}" stroke="${PAPER}" stroke-width="1"/>` +
    `<path d="M4.5 18.5h15M7 16.2l-2.5 2.3L7 20.8M17 16.2l2.5 2.3L17 20.8" stroke="${A}"` +
    ` stroke-width="1.6"/>`,
  copyComponent: COPY,
  makeIndependent:
    `<path d="M10 7.5L8.2 5.7a3.4 3.4 0 0 0-4.8 4.8l2.8 2.8a3.4 3.4 0 0 0 4.4.4"/>` +
    `<path d="M14 16.5l1.8 1.8a3.4 3.4 0 0 0 4.8-4.8l-2.8-2.8a3.4 3.4 0 0 0-4.4-.4" stroke="${A}"/>` +
    `<path d="M12 3v2.5M16.5 6l-1.6 1.6M7.5 18l1.6-1.6M12 21v-2.5"/>`,
  updateFromLibrary:
    `<path d="M4 20V6M7.5 20V4.5M11 20V7"/><path d="M3 20.5h9"/>` +
    `<path d="M20.5 11.5a5 5 0 0 1-8.6 3.5" stroke="${A}"/><path d="M14.5 7.5a5 5 0 0 1 5.9 2.1"` +
    ` stroke="${A}"/>` +
    `<path d="M18.2 9.9l2.4.2.2-2.5M13.9 15.2l-2.2-.4-.2 2.5" stroke="${A}"/>`,
  // The mates, flat like the relations they are related to: the relation's lines become the parts, the part that
  // stays a grey plate, the part the mate places a plate in the accent; the relation's sign keeps its colours.
  // The placed plate on the face of the one that stays, the face they share wide in the accent.
  mateCoincident:
    `<path d="M3 14.5L21 14.5L21 20.5L3 20.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M6.5 5.5L17.5 5.5L17.5 14.5L6.5 14.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M4.5 14.5H19.5" stroke="${A}" stroke-width="${ACTION}"/>` +
    `<circle cx="12" cy="14.5" r="2.3" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  // The relation's two lines as plates, the placed one in the accent.
  mateParallel:
    `<path d="M5.48 14.98L14.98 5.48L12.02 2.52L2.52 12.02Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M11.98 21.48L21.48 11.98L18.52 9.02L9.02 18.52Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>`,
  // A plate standing on another, with the relation's right angle.
  matePerpendicular:
    `<path d="M3 16.5L21 16.5L21 21L3 21Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M6 3L10.5 3L10.5 16.5L6 16.5Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${PART_RIM}"/>` +
    `<path d="M10.5 12H15V16.5" stroke="${INK}" stroke-width="${OUTLINE}"/>`,
  // A plate touching a round along a line, the point of contact as in the relation.
  mateTangent:
    `<circle cx="9.5" cy="14.5" r="6.2" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<path d="M5.05 6.93L17.07 18.95L19.89 16.13L7.87 4.11Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<circle cx="13.88" cy="10.12" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A round part and a pin on its axis, the common centre as in the relation.
  mateConcentric:
    `<circle cx="12" cy="12" r="8.8" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<circle cx="12" cy="12" r="4.8" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${PART_RIM}"/>` +
    `<circle cx="12" cy="12" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A padlock whose body is the two parts it holds together.
  mateLock:
    `<path d="M8.5 11V8a3.5 3.5 0 0 1 7 0v3" stroke="${REFERENCE}" stroke-width="2"/>` +
    `<path d="M5.5 11L12 11L12 20.5L5.5 20.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M12 11L18.5 11L18.5 20.5L12 20.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>`,
  // Two parallel plates and the relation's dimension between them.
  mateDistance:
    `<path d="M3 17.5L21 17.5L21 21.5L3 21.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M3 2.5L21 2.5L21 6.5L3 6.5Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${PART_RIM}"/>` +
    `<path d="M12 9.5V14.5" stroke="${A}" stroke-width="1.5"/>` +
    `<path d="M12 7.2L14.2 10.8L9.8 10.8ZM12 16.8L9.8 13.2L14.2 13.2Z" fill="${A}" stroke="none"/>`,
  // A plate turned up from another, the relation's dimension as an arc between them.
  mateAngle:
    `<path d="M3 17L21 17L21 21L3 21Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<path d="M5.5 17L16.54 4.74L13.57 2.06L2.53 14.32Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M17.91 15.48A12.5 12.5 0 0 0 14.93 8.8" stroke="${A}" stroke-width="1.5"/>` +
    `<path d="M18 16.4L16.3 13.2L19.7 13.2ZM13.86 7.71L17.38 8.59L15.1 11.12Z" fill="${A}" stroke="none"/>`,
  // A square profile centred on a larger one, on their common centre lines.
  mateProfileCentre:
    `<path d="M3 3L21 3L21 21L3 21Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<path d="M12 4.5V19.5M4.5 12H19.5" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4` +
    ` 1.4"/>` +
    `<path d="M8 8L16 8L16 16L8 16Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${PART_RIM}"/>` +
    `<circle cx="12" cy="12" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // Two mirrored plates on either side of the relation's dashed plane.
  mateSymmetric:
    `<path d="M12 2.5v19" stroke="${REFERENCE}" stroke-width="1.6" stroke-dasharray="3 1.8"/>` +
    `<path d="M3 6.5L9 9.5L9 17.5L3 17.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M21 6.5L15 9.5L15 17.5L21 17.5Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${PART_RIM}"/>`,
  // A tab held in the middle of a groove, as the relation's midpoint.
  mateWidth:
    `<path d="M2.5 7H7.5V15.5H16.5V7H21.5V20.5H2.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M9.5 3.5L14.5 3.5L14.5 15.5L9.5 15.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>`,
  // A plate whose point rides on the curve of the relation's point on a curve.
  matePath:
    `<path d="M3 19C6.5 8.5 17.5 8.5 21 19" stroke="${REFERENCE}" stroke-width="1.6"/>` +
    `<path d="M8.5 3L15.5 3L15.5 11.1L8.5 11.1Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<circle cx="12" cy="11.1" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // Two plates that travel together, the placed one by its ratio of the other's travel.
  mateLinearCoupler:
    `<path d="M2.5 3.5L8.5 3.5L8.5 9.5L2.5 9.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M10.5 6.5H13" stroke="${REFERENCE}" stroke-width="1.5"/>` +
    `<path d="M16 6.5L12.8 8.2L12.8 4.8Z" fill="${REFERENCE}" stroke="none"/>` +
    `<path d="M2.5 14.5L8.5 14.5L8.5 20.5L2.5 20.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M10.5 17.5H18" stroke="${A}" stroke-width="1.5"/>` +
    `<path d="M21.5 17.5L18.3 19.2L18.3 15.8Z" fill="${A}" stroke="none"/>`,
  // A flat follower held on the lobe of a cam.
  mateCam:
    `<path d="M6 15.5a5.2 5.2 0 0 0 10.4 0C16.4 12 13.7 8.3 11.2 7.9C8.7 8.3 6 12 6 15.5z" fill="${GREY_LIGHT}"` +
    ` stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<circle cx="11.2" cy="15.5" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<path d="M5 3L17.5 3L17.5 7.9L5 7.9Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${PART_RIM}"/>`,
  // A pin that slides in the slot of a plate.
  mateSlot:
    `<path d="M2.5 6H21.5V18H2.5ZM8 9H16A3 3 0 0 1 16 15H8A3 3 0 0 1 8 9Z" fill-rule="evenodd"` +
    ` fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<path d="M8 12H16" stroke="${GUIDE}" stroke-width="${GUIDE_WIDTH}" stroke-dasharray="1.4 1.4"/>` +
    `<circle cx="14" cy="12" r="2.3" fill="${A}" stroke="${PAPER}" stroke-width="1"/>`,
  // Two leaves on one pin, the placed leaf turned up from the one that stays.
  mateHinge:
    `<path d="M6.5 19.2L21.5 19.2L21.5 14.8L6.5 14.8Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M8.23 18.35L17.16 6.93L13.69 4.22L4.77 15.65Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<circle cx="6.5" cy="17" r="3.2" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<circle cx="6.5" cy="17" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A large wheel and a small one in mesh.
  mateGear:
    `<path d="M13.88 11.61L15.79 10.9L16.56 12.9L14.67 13.65L14.61 15.83L16.46 16.68L15.59 18.64L13.72` +
    ` 17.83L12.14 19.33L12.85 21.24L10.85 22.01L10.1 20.12L7.92 20.06L7.07 21.91L5.11 21.04L5.92 19.17L4.42` +
    ` 17.59L2.51 18.3L1.74 16.3L3.63 15.55L3.69 13.37L1.84 12.52L2.71 10.56L4.58 11.37L6.16 9.87L5.45 7.96L7.45` +
    ` 7.19L8.2 9.08L10.38 9.14L11.23 7.29L13.19 8.16L12.38 10.03Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M15.43 9.81L14.12 11.22L12.78 9.81L14.25 8.58L13.85 6.92L11.98 6.49L12.53 4.62L14.34 5.28L15.57` +
    ` 4.1L15.01 2.26L16.9 1.81L17.23 3.7L18.87 4.19L20.18 2.78L21.52 4.19L20.05 5.42L20.45 7.08L22.32 7.51L21.77` +
    ` 9.38L19.96 8.72L18.73 9.9L19.29 11.74L17.4 12.19L17.07 10.3Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<circle cx="9.15" cy="14.6" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<circle cx="17.15" cy="7" r="1.2" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A pinion in mesh with a rack below it.
  mateRackPinion:
    `<path d="M2.5 21.5L2.5 16.5L3.44 13.9L4.51 16.5L5.58 16.5L6.65 13.9L7.72 13.9L8.79 16.5L9.86 16.5L10.93` +
    ` 13.9L12 13.9L13.07 16.5L14.14 16.5L15.21 13.9L16.28 13.9L17.35 16.5L18.42 16.5L19.49 13.9L20.56 13.9L21.5` +
    ` 16.5L21.5 21.5Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<path d="M11.12 12.61L10.41 14.4L8.74 13.71L9.5 11.94L8.26 10.7L6.49 11.46L5.8 9.79L7.59 9.08L7.59 7.32L5.8` +
    ` 6.61L6.49 4.94L8.26 5.7L9.5 4.46L8.74 2.69L10.41 2L11.12 3.79L12.88 3.79L13.59 2L15.26 2.69L14.5` +
    ` 4.46L15.74 5.7L17.51 4.94L18.2 6.61L16.41 7.32L16.41 9.08L18.2 9.79L17.51 11.46L15.74 10.7L14.5` +
    ` 11.94L15.26 13.71L13.59 14.4L12.88 12.61Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<circle cx="12" cy="8.2" r="1.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>`,
  // A bolt turned through a nut, its thread across the shank.
  mateScrew:
    `<path d="M9.5 8L14.5 8L14.5 21.5L9.5 21.5Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M9.5 11.5l5-1.8M9.5 15l5-1.8M9.5 18.5l5-1.8" stroke="${A}" stroke-width="1.2"/>` +
    `<path d="M6 2.5L18 2.5L18 8L6 8Z" fill="${ACCENT_LIGHT}" stroke="${A}" stroke-width="${PART_RIM}"/>` +
    `<path d="M3 13L9.5 13L9.5 18L3 18Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}" stroke-width="${PART_RIM}"/>` +
    `<path d="M14.5 13L21 13L21 18L14.5 18Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>`,
  // Two shafts at an angle, the cross of the joint where they meet.
  mateUniversalJoint:
    `<path d="M2.5 12L10 12L10 16L2.5 16Z" fill="${GREY_LIGHT}" stroke="${REFERENCE}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<path d="M11.41 15.41L21.91 4.91L19.09 2.09L8.59 12.59Z" fill="${ACCENT_LIGHT}" stroke="${A}"` +
    ` stroke-width="${PART_RIM}"/>` +
    `<circle cx="10" cy="14" r="3.4" fill="${INK}" stroke="${PAPER}" stroke-width="0.9"/>` +
    `<path d="M10 12V16M8 14H12" stroke="${PAPER}" stroke-width="1.2"/>`,
} as const;

/** The name of an icon. */
export type IconName = keyof typeof BODIES;

/** Whether a name is the name of an icon of the set. */
function isIconName(name: string): name is IconName {
  return name in BODIES;
}

/** The names of every icon of the set, in the order of the set. */
export const ICON_NAMES: readonly IconName[] = Object.keys(BODIES).filter(isIconName);

/** Properties of an icon. */
export interface IconProps {
  readonly name: IconName;
}

/** An icon in the size its container's CSS gives SVGs; it renders again only for another name. */
export const Icon = memo(function Icon({ name }: IconProps) {
  return (
    <svg
      viewBox="0 0 24 24"
      width="24"
      height="24"
      fill="none"
      stroke="currentColor"
      strokeWidth={LINE_WIDTH}
      strokeLinecap="round"
      strokeLinejoin="round"
      aria-hidden="true"
      // The bodies are constant markup of this module, so inserting them cannot inject anything.
      dangerouslySetInnerHTML={{ __html: BODIES[name] }}
    />
  );
});
