// What the X-Ray writes about a Face, an Edge or a Vertex, as sections of rows: each value as it is read, with its unit
// and rounded, and as it is copied, in full precision. The sections come in the order of their weight: the geometry
// with the numbers that define it, how it is joined, its tolerances, the mesh. The numbers and codes are the kernel's;
// here they only get their words.
import type {
  BandSize,
  EdgeJoint,
  PatchCoverView,
  Revived,
  SizeRange,
  SplineClosure,
  SplineDirection,
  XrayCurve,
  XrayDetail,
  XrayMeshView,
  XraySection,
  XraySurface,
  XrayTolerance,
  XrayTwist,
} from '@purrametric/protocol';

import { displayValue } from '../../features/expression';
import { UNIT_LABELS } from '../../features/fields';
import type { Locale, MessageKey, Translate } from '../../i18n/i18n';
import { CURVE_LABELS, measureFormat, type MeasuredUnit, SURFACE_LABELS } from './measured';

/** A value: as the panel shows it, and as it is copied. */
export interface Cell {
  readonly shown: string;
  readonly exact: string;
}

/** A row: its label with one value, or with one per column of its group. */
export interface Row {
  readonly label: string;
  readonly cells: readonly Cell[];
}

/** Rows that belong together. */
export interface RowGroup {
  /** What the rows describe within the section, e.g. the profile of an extrusion; none for the object itself. */
  readonly caption: string | null;
  /** The heads of the columns, for rows with several values. */
  readonly columns: readonly string[];
  readonly rows: readonly Row[];
}

/** The labels of how a direction of a spline ends. */
const CLOSURE_LABELS: Readonly<Record<SplineClosure, MessageKey>> = {
  open: 'xray.closure.open',
  closed: 'xray.closure.closed',
  periodic: 'xray.closure.periodic',
};

/** The labels of how much of its patch a Face covers. */
const COVER_LABELS: Readonly<Record<PatchCoverView, MessageKey>> = {
  whole: 'xray.cover.whole',
  trimmed: 'xray.cover.trimmed',
  beyond: 'xray.cover.beyond',
};

/** The labels of how the Faces at an Edge join. */
export const JOINT_LABELS: Readonly<Record<EdgeJoint, MessageKey>> = {
  open: 'xray.joint.open',
  sharp: 'xray.joint.sharp',
  smooth: 'xray.joint.smooth',
};

/**
 * The significant digits of a tolerance as it is shown: tolerances span many orders of magnitude, so that a fixed
 * number of decimals would show most of them as 0.
 */
const TOLERANCE_DIGITS = 3;

/** The decimals of a parameter as it is shown, a knot or an end of a range, and of a component of a unit vector. */
const PARAMETER_DECIMALS = 4;

/** What separates the parts of a value that is a list: no language writes a semicolon in a number. */
const LIST_SEPARATOR = '; ';

/** Builds the rows of the X-Ray in the language of the user. */
export interface XrayRows {
  /** The label of the kind of a Surface. */
  readonly surfaceKind: (type: XraySurface['type']) => string;
  /** The label of the kind of a Curve. */
  readonly curveKind: (type: XrayCurve['type']) => string;
  /** The geometry of an object: its Surface or Curve, the point of a Vertex. */
  readonly geometry: (detail: Revived<XrayDetail>) => readonly RowGroup[];
  /** The knots of the splines in the geometry of an object, a row per direction; empty without a spline. */
  readonly knots: (detail: Revived<XrayDetail>) => readonly RowGroup[];
  /** The tolerances of an object. */
  readonly accuracy: (detail: Revived<XrayDetail>) => readonly RowGroup[];
  /** The mesh. */
  readonly mesh: (mesh: Revived<XrayMeshView>) => readonly RowGroup[];
  /** A row of a measured value. */
  readonly measured: (label: MessageKey, value: number, unit: MeasuredUnit) => Row;
}

/**
 * The knots of `direction` in a row, each with its multiplicity above 1 and there with the continuity it leaves, e.g.
 * `0 ×4; 0.5; 0.75 ×2 (C1); 1 ×4`.
 */
function knotsText(direction: Revived<SplineDirection>, parameter: (value: number) => string): string {
  return direction.knots
    .map(({ value, multiplicity, continuity }) => {
      const often = multiplicity > 1 ? ` ×${String(multiplicity)}` : '';
      const smooth = multiplicity > 1 && continuity !== null ? ` (C${String(continuity)})` : '';
      return `${parameter(value)}${often}${smooth}`;
    })
    .join(LIST_SEPARATOR);
}

/**
 * The order of the continuity of a spline over the whole direction: the lowest at its inner knots; none where it has
 * none, being one polynomial.
 */
function leastContinuity(direction: Revived<SplineDirection>): number | null {
  const inner = direction.closure === 'periodic' ? direction.knots : direction.knots.slice(1, -1);
  // A knot without a continuity breaks the spline, which is then continuous of no order there.
  const orders = inner.map((knot) => knot.continuity ?? -1);
  return orders.length === 0 ? null : Math.min(...orders);
}

/** A value that is a word. */
function text(value: string): Cell {
  return { shown: value, exact: value };
}

/**
 * The rows of the X-Ray in `locale`.
 *
 * # Preconditions
 * None.
 */
export function xrayRows(locale: Locale, t: Translate): XrayRows {
  const f = measureFormat(locale, t);
  const plain = (value: number): Cell => ({ shown: new Intl.NumberFormat(locale).format(value), exact: String(value) });
  const parameter = (value: number) =>
    new Intl.NumberFormat(locale, { maximumFractionDigits: PARAMETER_DECIMALS, signDisplay: 'negative' }).format(value);
  const small = (value: number) =>
    new Intl.NumberFormat(locale, { maximumSignificantDigits: TOLERANCE_DIGITS }).format(value);
  const unitOf = (unit: MeasuredUnit) => (unit === 'area' ? t('unit.mm2') : t(UNIT_LABELS[unit]));
  const number = (value: number, unit: MeasuredUnit): Cell => ({
    shown: f.number(value, unit),
    exact: `${String(unit === 'area' ? value : displayValue(unit, value))} ${unitOf(unit)}`,
  });
  const point = (value: readonly number[]): Cell => ({ shown: f.point(value), exact: value.join(LIST_SEPARATOR) });
  /** The components of a unit vector, most of which are whole: without the zeros behind them they fit into a line. */
  const vector = (value: readonly number[]): Cell => ({
    shown: value.map(parameter).join(' · '),
    exact: value.join(LIST_SEPARATOR),
  });
  const row = (label: MessageKey, ...cells: readonly Cell[]): Row => ({ label: t(label), cells });
  const measured = (label: MessageKey, value: number, unit: MeasuredUnit) => row(label, number(value, unit));
  const group = (
    rows: readonly Row[],
    caption: MessageKey | null = null,
    columns: readonly string[] = [],
  ): RowGroup => ({
    caption: caption === null ? null : t(caption),
    columns,
    rows,
  });
  const yesNo = (value: boolean) => text(t(value ? 'xray.yes' : 'xray.no'));

  /** A size that may vary along an Edge: its value, or its smallest and its largest. */
  const sized = (label: MessageKey, { min, max }: SizeRange, unit: MeasuredUnit): Row => {
    if (min === max) {
      return measured(label, min, unit);
    }
    const [from, to] = [number(min, unit), number(max, unit)];
    return row(label, { shown: `${from.shown} – ${to.shown}`, exact: `${from.exact}${LIST_SEPARATOR}${to.exact}` });
  };
  const band = (size: BandSize): Row =>
    size.type === 'radius' ? sized('measure.radius', size.radius, 'length') : sized('xray.width', size.width, 'length');
  const sectionKind = (label: MessageKey) => row('xray.section', text(t(label)));
  const sectionRows = (section: XraySection): readonly Row[] => {
    switch (section.type) {
      case 'arc':
        return [sectionKind('xray.section.arc'), band(section.size)];
      case 'conic':
        return [sectionKind('xray.section.conic'), band(section.size), sized('xray.rho', section.rho, 'factor')];
      case 'curvature':
        return [
          sectionKind(section.g3 ? 'xray.section.g3' : 'xray.section.g2'),
          band(section.size),
          measured('xray.shape', section.shape, 'factor'),
        ];
      case 'chamfer':
        return [
          sectionKind('xray.section.chamfer'),
          sized('xray.offsetLeft', section.left, 'length'),
          sized('xray.offsetRight', section.right, 'length'),
        ];
      case 'chamferLengths':
        return [
          sectionKind('xray.section.chamfer'),
          measured('xray.distanceLeft', section.left, 'length'),
          measured('xray.distanceRight', section.right, 'length'),
        ];
      case 'chamferAngle':
        return [
          sectionKind('xray.section.chamfer'),
          measured('xray.distance', section.length, 'length'),
          measured('measure.angle', section.angle, 'angle'),
        ];
    }
  };
  const twistRow = (twist: XrayTwist): Row => {
    if (twist.type === 'turns') {
      return row('xray.twist', text(t('xray.twist.turns', { turns: twist.turns, runs: twist.runs })));
    }
    const degrees = displayValue('angle', twist.rate);
    const unit = t('xray.degreesPerMm');
    return row('xray.twist', { shown: `${parameter(degrees)} ${unit}`, exact: `${String(degrees)} ${unit}` });
  };

  /** The continuity of a spline over a whole direction. */
  const smoothness = (direction: Revived<SplineDirection>): Cell => {
    const order = leastContinuity(direction);
    return text(order === null ? 'C∞' : order < 0 ? t('xray.broken') : `C${String(order)}`);
  };

  /** The rows of the directions of a spline, a column each. */
  const splineGroup = (directions: readonly Revived<SplineDirection>[], names: readonly string[]): RowGroup => {
    const each = (label: MessageKey, cell: (direction: Revived<SplineDirection>) => Cell) =>
      row(label, ...directions.map(cell));
    return group(
      [
        each('xray.degree', ({ degree }) => plain(degree)),
        each('xray.spans', ({ spans }) => plain(spans)),
        each('xray.points', ({ count }) => plain(count)),
        each('xray.continuity', smoothness),
        each('xray.closure', ({ closure }) => text(t(CLOSURE_LABELS[closure]))),
        each('xray.range', ({ range: [from, to] }) => ({
          shown: `${parameter(from)} – ${parameter(to)}`,
          exact: `${String(from)}${LIST_SEPARATOR}${String(to)}`,
        })),
      ],
      null,
      names,
    );
  };

  /** The row of the knots of a direction of a spline. */
  const knotsRow = (label: string, direction: Revived<SplineDirection>): Row => ({
    label,
    cells: [{ shown: knotsText(direction, parameter), exact: knotsText(direction, String) }],
  });
  const curveKnots = (curve: Revived<XrayCurve>, caption: MessageKey | null): readonly RowGroup[] =>
    curve.type === 'nurbs' ? [group([knotsRow(t('xray.parameter'), curve.t)], caption)] : [];
  const surfaceKnots = (surface: Revived<XraySurface>): readonly RowGroup[] => {
    switch (surface.type) {
      case 'nurbs':
        return [group([knotsRow(t('xray.u'), surface.u), knotsRow(t('xray.v'), surface.v)])];
      case 'extrusion':
        return curveKnots(surface.profile, 'xray.profile');
      case 'sweep':
        return [...curveKnots(surface.profile, 'xray.profile'), ...curveKnots(surface.path, 'xray.path')];
      case 'offset':
        return surfaceKnots(surface.base);
      case 'subd':
      case 'plane':
      case 'cylinder':
      case 'cone':
      case 'sphere':
      case 'torus':
      case 'blend':
      case 'loft':
      case 'guidedLoft':
        return [];
    }
  };

  const surfaceKind = (type: XraySurface['type']) => t(type === 'nurbs' ? 'xray.nurbsSurface' : SURFACE_LABELS[type]);
  const curveKind = (type: XrayCurve['type']) => t(type === 'nurbs' ? 'xray.nurbsCurve' : CURVE_LABELS[type]);

  /** The numbers of a Curve, under `caption` where it is a part of a Surface. */
  const curveGroups = (curve: Revived<XrayCurve>, caption: MessageKey | null): readonly RowGroup[] => {
    const kind = row('measure.kind', text(curveKind(curve.type)));
    switch (curve.type) {
      case 'line':
        return [
          group(
            [kind, row('xray.origin', point(curve.origin)), row('measure.direction', vector(curve.direction))],
            caption,
          ),
        ];
      case 'circle':
        return [
          group(
            [
              kind,
              measured('measure.radius', curve.radius, 'length'),
              row('measure.center', point(curve.center)),
              row('measure.axis', vector(curve.axis)),
            ],
            caption,
          ),
        ];
      case 'ellipse':
        return [
          group(
            [
              kind,
              measured('xray.major', curve.major, 'length'),
              measured('xray.minor', curve.minor, 'length'),
              row('measure.center', point(curve.center)),
              row('measure.axis', vector(curve.axis)),
              row('xray.majorDirection', vector(curve.direction)),
            ],
            caption,
          ),
        ];
      case 'nurbs':
        return [group([kind, row('xray.rational', yesNo(curve.rational))], caption), splineGroup([curve.t], [])];
      case 'onSurface':
        return [group([kind, row('xray.surface', text(surfaceKind(curve.surface)))], caption)];
    }
  };

  /** The numbers of a Surface, under `caption` where it is the base of another one. */
  const surfaceGroups = (surface: Revived<XraySurface>, caption: MessageKey | null): readonly RowGroup[] => {
    const kind = row('measure.kind', text(surfaceKind(surface.type)));
    const own = (...rows: readonly Row[]) => group([kind, ...rows], caption);
    switch (surface.type) {
      case 'plane':
        return [own(row('xray.origin', point(surface.origin)), row('measure.normal', vector(surface.normal)))];
      case 'cylinder':
        return [
          own(
            measured('measure.radius', surface.radius, 'length'),
            row('xray.origin', point(surface.origin)),
            row('measure.axis', vector(surface.axis)),
          ),
        ];
      case 'cone':
        return [
          own(
            measured('xray.halfAngle', surface.halfAngle, 'angle'),
            row('xray.apex', point(surface.apex)),
            row('measure.axis', vector(surface.axis)),
            row('xray.origin', point(surface.origin)),
            measured('xray.radiusAtOrigin', surface.radius, 'length'),
          ),
        ];
      case 'sphere':
        return [
          own(measured('measure.radius', surface.radius, 'length'), row('measure.center', point(surface.center))),
        ];
      case 'torus':
        return [
          own(
            measured('xray.major', surface.major, 'length'),
            measured('xray.minor', surface.minor, 'length'),
            row('measure.center', point(surface.center)),
            row('measure.axis', vector(surface.axis)),
          ),
        ];
      case 'subd':
        return [
          own(
            row('xray.controlPoints', plain(surface.vertices)),
            row('xray.polygons', plain(surface.polygons)),
            row('xray.charts', plain(surface.charts)),
          ),
        ];
      case 'nurbs':
        return [
          own(row('xray.rational', yesNo(surface.rational))),
          splineGroup([surface.u, surface.v], [t('xray.u'), t('xray.v')]),
        ];
      case 'extrusion':
        return [
          own(row('measure.direction', vector(surface.direction))),
          ...curveGroups(surface.profile, 'xray.profile'),
        ];
      case 'blend':
        return [own(...sectionRows(surface.section))];
      case 'sweep':
        return [
          own(twistRow(surface.twist)),
          ...curveGroups(surface.profile, 'xray.profile'),
          ...curveGroups(surface.path, 'xray.path'),
        ];
      case 'loft':
        return [own(row('xray.sections', plain(surface.sections)))];
      case 'guidedLoft':
        return [own(row('xray.sections', plain(surface.sections)), row('xray.guides', plain(surface.guides)))];
      case 'offset':
        return [
          own(measured('xray.distance', surface.distance, 'length')),
          ...surfaceGroups(surface.base, 'xray.base'),
        ];
    }
  };

  const toleranceRows = ({ value, own }: XrayTolerance): readonly Row[] => [
    row('xray.tolerance', { shown: `${small(value)} ${t('unit.mm')}`, exact: `${String(value)} ${t('unit.mm')}` }),
    row('xray.toleranceFrom', text(t(own ? 'xray.tolerance.own' : 'xray.tolerance.resolution'))),
  ];

  return {
    surfaceKind,
    curveKind,
    measured,
    geometry(detail) {
      switch (detail.type) {
        case 'face':
          return [
            ...surfaceGroups(detail.surface, null),
            group([
              ...(detail.cover === null ? [] : [row('xray.cover', text(t(COVER_LABELS[detail.cover])))]),
              row('xray.outside', text(t(detail.alongNormal ? 'xray.outside.along' : 'xray.outside.against'))),
            ]),
          ];
        case 'edge': {
          const [from, to] = detail.range;
          return [
            group([
              row('measure.length', detail.length === null ? text(t('xray.unknown')) : number(detail.length, 'length')),
            ]),
            ...curveGroups(detail.curve, null),
            group([
              row('xray.edgeRange', {
                shown: `${parameter(from)} – ${parameter(to)}`,
                exact: `${String(from)}${LIST_SEPARATOR}${String(to)}`,
              }),
            ]),
          ];
        }
        case 'vertex': {
          const [x, y, z] = detail.point;
          return [
            group([measured('xray.x', x, 'length'), measured('xray.y', y, 'length'), measured('xray.z', z, 'length')]),
          ];
        }
      }
    },
    knots(detail) {
      switch (detail.type) {
        case 'face':
          return surfaceKnots(detail.surface);
        case 'edge':
          return curveKnots(detail.curve, null);
        case 'vertex':
          return [];
      }
    },
    accuracy(detail) {
      if (detail.type !== 'face') {
        return [group(toleranceRows(detail.tolerance))];
      }
      const { tolerance } = detail;
      return [
        group([
          row('xray.largestTolerance', {
            shown: `${small(tolerance)} ${t('unit.mm')}`,
            exact: `${String(tolerance)} ${t('unit.mm')}`,
          }),
        ]),
      ];
    },
    mesh({ chord, angle, held, size }) {
      const quality = [
        row('xray.mesh.chord', { shown: `${small(chord)} ${t('unit.mm')}`, exact: `${String(chord)} ${t('unit.mm')}` }),
        measured('measure.angle', angle, 'angle'),
        ...(held ? [] : [row('xray.mesh.held', text(t('xray.mesh.notHeld')))]),
      ];
      if (size.type === 'edge') {
        return [group([row('xray.mesh.samples', plain(size.samples)), ...quality])];
      }
      return [
        group([
          row('xray.mesh.triangles', plain(size.triangles)),
          row('xray.mesh.points', plain(size.points)),
          row('xray.mesh.boundary', plain(size.boundary)),
          ...quality,
          row('xray.mesh.complete', yesNo(size.complete)),
        ]),
      ];
    },
  };
}

/**
 * Rows as text to paste into a table: a line per row, its label and its values in full precision separated by tabs,
 * the caption of a group and the heads of its columns above its rows.
 *
 * # Preconditions
 * None.
 */
export function rowsText(groups: readonly RowGroup[]): string {
  return groups
    .flatMap(({ caption, columns, rows }) => [
      ...(caption === null ? [] : [caption]),
      ...(columns.length === 0 ? [] : [['', ...columns].join('\t')]),
      ...rows.map(({ label, cells }) => [label, ...cells.map((cell) => cell.exact)].join('\t')),
    ])
    .join('\n');
}
