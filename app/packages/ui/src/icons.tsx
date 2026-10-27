// The icon set: hand-drawn SVG on a 24 × 24 grid, stroked in the current colour with an accent colour from the CSS
// variable --accent. The bodies are constant markup of this module, never user data.

/** The accent colour of the icons, taken from the theme. */
const A = 'var(--accent)';

/** Colour of icons that confirm, independent of the theme. */
const OK = '#2da44e';

/** Colour of icons that cancel or warn of an error, independent of the theme. */
const ERR = '#d1242f';

/** Colour of warnings, independent of the theme. */
const WARN = '#b58100';

const BODIES = {
  new: `<path d="M6 3h8l4 4v14H6z"/><path d="M14 3v4h4"/><path d="M12 11v6M9 14h6" stroke="${A}"/>`,
  open: `<path d="M3 7h6l2 2h10v10H3z"/><path d="M3 11h18" />`,
  save: `<path d="M4 4h13l3 3v13H4z"/><path d="M8 4v5h8V4M8 20v-6h8v6"/>`,
  undo: `<path d="M9 7L4 12l5 5"/><path d="M4 12h10a6 6 0 010 12" transform="translate(0 -6)"/>`,
  redo: `<path d="M15 7l5 5-5 5"/><path d="M20 12H10a6 6 0 000 12" transform="translate(0 -6)"/>`,
  log: `<path d="M4 5h16M4 10h16M4 15h16M4 20h16" stroke-opacity=".35"/>
    <path d="M5 5h5M8 10h9M6 15h4M11 20h8" stroke="${A}" stroke-width="2.4"/>`,
  language: `<circle cx="12" cy="12" r="9"/><path d="M3 12h18M12 3a14 14 0 010 18M12 3a14 14 0 000 18"/>`,
  sketch: `<path d="M4 20l3-1 11-11-2-2L5 17z"/><path d="M14 6l2 2" /><path d="M3 14V4h10" stroke="${A}"/>`,
  exitSketch: `<path d="M4 20l3-1 11-11-2-2L5 17z"/><path d="M13 19l3 3 6-7" stroke="${OK}" stroke-width="2"/>`,
  extrude: `<path d="M5 15l7 3 7-3-7-3z" fill="${A}" fill-opacity=".25"/><path d="M5 15V8l7-3 7 3v7M12 12V5M12 18v-6"/>
    <path d="M12 5V1.5M10.5 3L12 1.5 13.5 3" stroke="${A}"/>`,
  cut: `<path d="M4 8l8-4 8 4v9l-8 4-8-4z"/>
    <path d="M9 9.5l3-1.5 3 1.5v5l-3 1.5-3-1.5z" fill="${A}" fill-opacity=".3" stroke="${A}"/>`,
  boolean: `<rect x="3" y="7" width="11" height="11"/>
    <circle cx="15" cy="10" r="6" fill="${A}" fill-opacity=".3" stroke="${A}"/>`,
  xray: `<path d="M4 8l8-4 8 4v8l-8 4-8-4z"/>
    <path d="M4 8l8 4 8-4M12 12v8M4 16l8-4 8 4" stroke="${A}" stroke-dasharray="2 1.5"/>`,
  fillet: `<path d="M4 20V10a6 6 0 016-6h10"/><path d="M4 4h6M4 4v6" stroke-dasharray="1.5 2"/>
    <path d="M4 10a6 6 0 016-6" stroke="${A}" stroke-width="2.2"/>`,
  line: `<path d="M5 19L19 5"/><circle cx="5" cy="19" r="1.6" fill="currentColor"/>
    <circle cx="19" cy="5" r="1.6" fill="currentColor"/>`,
  rect: `<rect x="4" y="6" width="16" height="12"/><circle cx="4" cy="6" r="1.5" fill="currentColor"/>
    <circle cx="20" cy="18" r="1.5" fill="currentColor"/>`,
  circle: `<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="1.3" fill="currentColor"/>
    <path d="M12 12l5.6 -5.6" stroke="${A}"/>`,
  arc: `<path d="M5 17a8 8 0 0114 0"/><circle cx="12" cy="17" r="1.3" fill="currentColor"/>
    <path d="M12 17L5 17M12 17l7 0" stroke-dasharray="1.5 2" stroke-width="1"/>`,
  threePointArc: `<path d="M4 17a9 9 0 0116 0"/><circle cx="4" cy="17" r="1.6" fill="currentColor"/>
    <circle cx="20" cy="17" r="1.6" fill="currentColor"/><circle cx="12" cy="8" r="1.8" fill="${A}" stroke="${A}"/>`,
  point: `<circle cx="12" cy="12" r="2.5" fill="currentColor"/>
    <path d="M12 5v3M12 16v3M5 12h3M16 12h3" stroke-width="1"/>`,
  trim: `<path d="M3 12h18"/><path d="M12 3v18" stroke-dasharray="2 2"/>
    <path d="M6 6l4 4M10 6l-4 4" stroke="${ERR}" stroke-width="2"/>`,
  dimension: `<path d="M4 6v12M20 6v12"/><path d="M4 12h16M7 9.5L4 12l3 2.5M17 9.5l3 2.5-3 2.5" stroke="${A}"/>
    <path d="M9 8h6" stroke-width="1.2"/>`,
  construction: `<path d="M4 20L20 4" stroke-dasharray="4 3"/><path d="M4 12h6" stroke="${A}"/>`,
  offset: `<path d="M5 19V9a4 4 0 014-4h10" stroke-dasharray="2 2"/>
    <path d="M9 19v-6a2 2 0 012-2h8" stroke="${A}" stroke-width="2.2"/>`,
  silhouette: `<path d="M7 5v14M17 5v14" stroke="${A}" stroke-width="2.2"/><ellipse cx="12" cy="5" rx="5" ry="1.8"/>
    <path d="M7 19a5 1.8 0 0010 0" stroke-dasharray="2 2"/>`,
  pierce: `<path d="M3 15l9-4 9 4-9 4z" fill="${A}" fill-opacity=".2"/><path d="M12 3v14" />
    <circle cx="12" cy="15" r="1.8" fill="${A}" stroke="${A}"/>`,
  convert: `<path d="M5 4h14v7H5z" stroke-dasharray="2 2"/><path d="M5 19h14" stroke="${A}" stroke-width="2.2"/>
    <path d="M12 11v6M10 15l2 2 2-2" stroke="${A}"/>`,
  select: `<path d="M6 3l12 9-5.5 1.2L15 19l-2.5 1.2-2.6-5.6L6 18z"/>`,
  horizontal: `<path d="M3 12h18" stroke="${A}" stroke-width="2.2"/><circle cx="3" cy="12" r="1.4" fill="currentColor"/>
    <circle cx="21" cy="12" r="1.4" fill="currentColor"/>`,
  vertical: `<path d="M12 3v18" stroke="${A}" stroke-width="2.2"/><circle cx="12" cy="3" r="1.4" fill="currentColor"/>
    <circle cx="12" cy="21" r="1.4" fill="currentColor"/>`,
  parallel: `<path d="M5 19L15 5M10 19L20 5" stroke="${A}" stroke-width="2"/>`,
  perpendicular: `<path d="M4 20h16M12 20V4" stroke="${A}" stroke-width="2"/><path d="M12 16h4v4"/>`,
  tangent: `<circle cx="10" cy="13" r="6"/><path d="M3 19L21 7" stroke="${A}" stroke-width="2"/>`,
  equalLength: `<path d="M4 8h16M4 16h16" stroke="${A}" stroke-width="2"/><path d="M10 5l4 6M10 13l4 6"/>`,
  equalRadius: `<circle cx="7" cy="12" r="4.5"/><circle cx="17" cy="12" r="4.5"/>
    <path d="M7 12l3.2-3.2M17 12l3.2-3.2" stroke="${A}"/>`,
  pointOnCurve: `<path d="M3 17c4-8 14-8 18 0"/><circle cx="12" cy="11" r="2.4" fill="${A}" stroke="${A}"/>`,
  coincident: `<path d="M4 18L12 12M20 18L12 12"/><circle cx="12" cy="12" r="2.6" fill="${A}" stroke="${A}"/>`,
  midpoint: `<path d="M3 16h18"/><circle cx="12" cy="16" r="2.4" fill="${A}" stroke="${A}"/>
    <path d="M12 6v6" stroke="${A}"/>`,
  concentric: `<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="4" stroke="${A}"/>
    <circle cx="12" cy="12" r="1" fill="${A}"/>`,
  fix: `<path d="M12 3v12M8 7h8"/><path d="M5 14a7 7 0 0014 0" stroke="${A}" stroke-width="2"/>
    <circle cx="12" cy="3" r="1.4"/>`,
  trash: `<path d="M4 7h16M9 7V4h6v3M6 7l1 13h10l1-13"/>`,
  fit: `<path d="M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5"/><rect x="9" y="9" width="6" height="6" stroke="${A}"/>`,
  views: `<path d="M4 8l8-4 8 4v8l-8 4-8-4z"/><path d="M4 8l8 4 8-4M12 12v8"/>
    <path d="M4 8l8 4v8l-8-4z" fill="${A}" fill-opacity=".3"/>`,
  origin: `<path d="M6 18V5M6 18h13" stroke="${A}"/><path d="M4 7l2-3 2 3M17 16l3 2-3 2" stroke="${A}"/>
    <circle cx="6" cy="18" r="1.6" fill="${A}"/>`,
  planes: `<path d="M3 15l5-8h13l-5 8z"/><path d="M8 7v10" stroke="${A}"/>`,
  normalTo: `<rect x="5" y="5" width="14" height="14" fill="${A}" fill-opacity=".2"/><circle cx="12" cy="12" r="2"/>`,
  ok: `<path d="M5 12l5 5 9-10" stroke="${OK}" stroke-width="2.4"/>`,
  cancel: `<path d="M6 6l12 12M18 6L6 18" stroke="${ERR}" stroke-width="2.4"/>`,
  flip: `<path d="M7 4v16M4 7l3-3 3 3"/><path d="M17 20V4M14 17l3 3 3-3" stroke="${A}"/>`,
  edit: `<path d="M4 20l3-1 11-11-2-2L5 17z"/>`,
  part: `<path d="M4 8l8-4 8 4v8l-8 4-8-4z" fill="${A}" fill-opacity=".2"/><path d="M4 8l8 4 8-4M12 12v8"/>`,
  plane: `<path d="M3 16l6-9h12l-6 9z" fill="${A}" fill-opacity=".2"/>`,
  folder: `<path d="M3 7V5h6l2 2h10v12H3z" fill="${A}" fill-opacity=".15"/>`,
  solidBody: `<path d="M4 8l8-4 8 4v8l-8 4-8-4z" fill="${A}" fill-opacity=".35"/><path d="M4 8l8 4 8-4M12 12v8"/>`,
  sheetBody: `<path d="M3 16c4-4 7-9 18-9" />
    <path d="M3 16c4-4 7-9 18-9v4c-11 0-14 5-18 9z" fill="${A}" fill-opacity=".25" stroke="${A}"/>`,
  suppress: `<path d="M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z"/><path d="M4 4l16 16"/>`,
  unsuppress: `<path d="M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/>`,
  hide: `<path d="M3 9c3 4 6 6 9 6s6-2 9-6"/><path d="M6.5 13l-2 2.5M12 15v3.2M17.5 13l2 2.5"/>`,
  show: `<path d="M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z"/>
    <circle cx="12" cy="12" r="3" fill="${A}" fill-opacity=".35" stroke="${A}"/>`,
  rollback: `<path d="M3 12h18" stroke="${A}" stroke-width="2.4"/>`,
  warning: `<path d="M12 3l10 18H2z" fill="#f0b400" fill-opacity=".25" stroke="${WARN}"/>
    <path d="M12 10v5M12 18v.5" stroke="${WARN}"/>`,
  error: `<circle cx="12" cy="12" r="9" fill="${ERR}" fill-opacity=".15" stroke="${ERR}"/>
    <path d="M12 7v6M12 16.5v.5" stroke="${ERR}"/>`,
  info: `<circle cx="12" cy="12" r="9" fill="${A}" fill-opacity=".15" stroke="${A}"/>
    <path d="M12 11v6M12 7.5v.5" stroke="${A}"/>`,
  continue: `<path d="M5 5v14" stroke-width="2"/>
    <path d="M9 5l10 7-10 7z" fill="${OK}" fill-opacity=".3" stroke="${OK}"/>`,
  pause: `<path d="M8 5v14M16 5v14" stroke="${A}" stroke-width="2.6"/>`,
  stepOver: `<path d="M4 13a8 8 0 0116 0" stroke="${A}"/><path d="M20 8v5h-5" stroke="${A}"/>
    <circle cx="12" cy="18" r="2" fill="currentColor"/>`,
  stepInto: `<path d="M12 3v10" stroke="${A}"/><path d="M8 9l4 4 4-4" stroke="${A}"/>
    <circle cx="12" cy="18" r="2" fill="currentColor"/>`,
  stepOut: `<path d="M12 13V3" stroke="${A}"/><path d="M8 7l4-4 4 4" stroke="${A}"/>
    <circle cx="12" cy="18" r="2" fill="currentColor"/>`,
  chevron: `<path d="M9 6l6 6-6 6"/>`,
  text: `<path d="M5 6V4h14v2M12 4v16" /><path d="M9 20h6" stroke="${A}"/>`,
  tests: `<path d="M9 3h6M10 3v6l-5 9a2 2 0 002 3h10a2 2 0 002-3l-5-9V3"/><path d="M7.5 15h9" stroke="${A}"/>
    <path d="M9.5 18l1.5 1.5 3-3" stroke="${OK}" stroke-width="1.8"/>`,
  bugReport: `<ellipse cx="10" cy="14" rx="4.5" ry="6"/>
    <path d="M10 8V6M7 7L5.5 5M13 7l1.5-2M5.5 12H3M5.5 16.5L3.5 18M14.5 12H17M14.5 16.5l2 1.5"/>
    <circle cx="18.5" cy="6" r="3.5" fill="${ERR}" fill-opacity=".15" stroke="${ERR}"/>
    <path d="M18.5 4.3v2.2M18.5 7.8v.1" stroke="${ERR}"/>`,
  debug: `<ellipse cx="12" cy="13" rx="5" ry="6.5"/>
    <path d="M12 6.5V19.5M7 11H3M7 15.5l-3.5 2M17 11h4M17 15.5l3.5 2M9 5l-2-2M15 5l2-2" />
    <path d="M7.5 9.5h9" stroke="${A}"/>`,
} as const;

/** The name of an icon. */
export type IconName = keyof typeof BODIES;

/** Properties of an icon. */
export interface IconProps {
  readonly name: IconName;
}

/** An icon in the size its container's CSS gives SVGs. */
export function Icon({ name }: IconProps) {
  return (
    <svg
      viewBox="0 0 24 24"
      width="24"
      height="24"
      fill="none"
      stroke="currentColor"
      strokeWidth="1.6"
      strokeLinecap="round"
      strokeLinejoin="round"
      aria-hidden="true"
      // The bodies are constant markup of this module, so inserting them cannot inject anything.
      dangerouslySetInnerHTML={{ __html: BODIES[name] }}
    />
  );
}
