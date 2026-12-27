// Measure: what one or two selected faces, edges or vertices measure (area, length, radius, centre, axis, normal,
// direction, point) and, for two, the minimum distance between them with its foot points and components, their angle,
// and the distances of parallel planes and of centres or axes. The kernel measures; the distance is certified by its
// search. The distance is drawn between the foot points.
import type { CurveKind, MeasureItemView, MeasurePairView, Revived, SurfaceKind } from '@purrametric/protocol';
import { type EvaluationQuery, viewObjects } from '@purrametric/store';
import type { MarkStyle, Theme, Viewer } from '@purrametric/viewer/api';
import { useEffect, useMemo } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { UNIT_LABELS } from '../../features/fields';
import { displayValue, type ExpressionUnit } from '../../features/expression';
import { requestErrorMessage } from '../../i18n/errors';
import { type Locale, type MessageKey, type Translate } from '../../i18n/i18n';
import { evaluatedView } from '../../evaluate/views';
import { shownTheme } from '../../theme';
import { MessageText } from '../MessageText';
import { EvaluateFrame, SelectHint } from './EvaluateFrame';

/** How many objects are measured: one alone, or two against each other. */
const MEASURED_OBJECTS = 2;

/** The line between the foot points: dashed, visible through the model faintly. */
const DISTANCE_STYLE: Omit<MarkStyle, 'color'> = { width: 1.5, dash: [6, 4], behind: 'faint' };

/** The foot points. */
const FOOT_STYLE: Omit<MarkStyle, 'color'> = { width: 7, behind: 'faint' };

/** The font of the label of the distance. */
const LABEL_FONT = '12px system-ui, sans-serif';

/** The colours of a measured distance in a theme: its marks, and its label, a text on a plate that reads over any face. */
interface MeasureColors {
  readonly marks: MarkStyle['color'];
  readonly text: string;
  readonly plate: string;
}

/** The colours of a measured distance by theme. */
const MEASURE_COLORS: Readonly<Record<Theme, MeasureColors>> = {
  light: { marks: [0.1, 0.1, 0.12, 1], text: '#1a1a1f', plate: 'rgb(255 255 255 / 0.85)' },
  dark: { marks: [0.9, 0.92, 0.95, 1], text: '#e6ebf2', plate: 'rgb(30 36 45 / 0.85)' },
};

/** The padding of the label's plate around its text, in CSS pixels. */
const LABEL_PADDING_PX = 3;

/** The height of the label's plate, in CSS pixels: the font's size and the padding. */
const LABEL_HEIGHT_PX = 18;

/** The labels of the kinds of surfaces. */
const SURFACE_LABELS: Readonly<Record<SurfaceKind, MessageKey>> = {
  plane: 'measure.surface.plane',
  cylinder: 'measure.surface.cylinder',
  cone: 'measure.surface.cone',
  sphere: 'measure.surface.sphere',
  torus: 'measure.surface.torus',
  nurbs: 'measure.surface.nurbs',
  extrusion: 'measure.surface.extrusion',
  blend: 'measure.surface.blend',
  sweep: 'measure.surface.sweep',
  loft: 'measure.surface.loft',
  guidedLoft: 'measure.surface.guidedLoft',
  offset: 'measure.surface.offset',
};

/** The labels of the kinds of curves. */
const CURVE_LABELS: Readonly<Record<CurveKind, MessageKey>> = {
  line: 'measure.curve.line',
  circle: 'measure.curve.circle',
  ellipse: 'measure.curve.ellipse',
  nurbs: 'measure.curve.nurbs',
  onSurface: 'measure.curve.onSurface',
};

/** A row of the result: its label and its formatted value. */
type Row = readonly [string, string];

/**
 * The decimals of measured values in their units: a thousandth of a millimetre for lengths and points (the usual
 * resolution of a drawing), a hundredth of a degree for angles, a hundredth of a square millimetre for areas, a
 * thousandth of a factor and of a number of revolutions.
 */
const DECIMALS: Readonly<Record<ExpressionUnit | 'area', number>> = {
  length: 3,
  angle: 2,
  area: 2,
  density: 3,
  curvature: 4,
  gaussianCurvature: 6,
  percent: 1,
  factor: 3,
  revolutions: 3,
};

/** The decimals of the components of a unit vector (a normal, an axis, a direction): four, as a cosine reads. */
const DIRECTION_DECIMALS = 4;

/** Formats values of the result in their units, each with its fixed decimals. */
function formatter(locale: Locale, t: Translate) {
  const fixed = (value: number, decimals: number) =>
    // Without a sign where the value rounds to zero, so that a component of a normal reads 0, not -0.
    new Intl.NumberFormat(locale, {
      minimumFractionDigits: decimals,
      maximumFractionDigits: decimals,
      signDisplay: 'negative',
    }).format(value);
  const number = (value: number, unit: ExpressionUnit | 'area') =>
    unit === 'area'
      ? `${fixed(value, DECIMALS.area)} ${t('unit.mm2')}`
      : `${fixed(displayValue(unit, value), DECIMALS[unit])} ${t(UNIT_LABELS[unit])}`;
  const point = (value: readonly number[]) => value.map((c) => fixed(c, DECIMALS.length)).join(' · ');
  const vector = (value: readonly number[]) => value.map((c) => fixed(c, DIRECTION_DECIMALS)).join(' · ');
  return { number, point, vector };
}

/** The rows of one measured object. */
function itemRows(item: Revived<MeasureItemView>, locale: Locale, t: Translate): Row[] {
  const f = formatter(locale, t);
  const rows: Row[] = [];
  const optional = (label: MessageKey, value: string | null) => {
    if (value !== null) {
      rows.push([t(label), value]);
    }
  };
  switch (item.type) {
    case 'face':
      rows.push([t('measure.kind'), t(SURFACE_LABELS[item.surface])], [t('measure.area'), f.number(item.area, 'area')]);
      optional('measure.normal', item.normal === null ? null : f.vector(item.normal));
      break;
    case 'edge':
      rows.push(
        [t('measure.kind'), t(CURVE_LABELS[item.curve])],
        [t('measure.length'), f.number(item.length, 'length')],
      );
      optional('measure.direction', item.direction === null ? null : f.vector(item.direction));
      break;
    case 'vertex':
      rows.push([t('measure.point'), f.point(item.point)]);
      return rows;
  }
  optional('measure.radius', item.radius === null ? null : f.number(item.radius, 'length'));
  optional('measure.diameter', item.radius === null ? null : f.number(2 * item.radius, 'length'));
  optional('measure.center', item.center === null ? null : f.point(item.center));
  optional('measure.axis', item.axis === null ? null : f.vector(item.axis));
  return rows;
}

/** The rows of a pair of measured objects. */
function pairRows(pair: Revived<MeasurePairView>, locale: Locale, t: Translate): Row[] {
  const f = formatter(locale, t);
  const [dx, dy, dz] = pair.delta;
  const rows: Row[] = [
    [t('measure.distance'), f.number(pair.distance, 'length')],
    [t('measure.dx'), f.number(dx, 'length')],
    [t('measure.dy'), f.number(dy, 'length')],
    [t('measure.dz'), f.number(dz, 'length')],
    [t('measure.from'), f.point(pair.from)],
    [t('measure.to'), f.point(pair.to)],
  ];
  if (!pair.certified) {
    rows.push([t('measure.lower'), f.number(pair.lower, 'length')]);
  }
  if (pair.angle !== null) {
    rows.push([t('measure.angle'), f.number(pair.angle, 'angle')]);
  }
  if (pair.normalDistance !== null) {
    rows.push([t('measure.normalDistance'), f.number(pair.normalDistance, 'length')]);
  }
  if (pair.centerDistance !== null) {
    rows.push([t('measure.centerDistance'), f.number(pair.centerDistance, 'length')]);
  }
  return rows;
}

/** Draws the distance between the foot points and labels it, while the panel is open. */
function useDistanceDisplay(viewer: Viewer | null, pair: Revived<MeasurePairView> | null): void {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const theme = useUi(shownTheme);
  useEffect(() => {
    if (viewer === null || pair === null || pair.distance <= 0) {
      return;
    }
    const colors = MEASURE_COLORS[theme];
    viewer.setAnalysisMarks({
      lines: [{ points: [pair.from, pair.to], style: { ...DISTANCE_STYLE, color: colors.marks } }],
      points: [
        { point: pair.from, style: { ...FOOT_STYLE, color: colors.marks } },
        { point: pair.to, style: { ...FOOT_STYLE, color: colors.marks } },
      ],
    });
    const text = formatter(locale, t).number(pair.distance, 'length');
    const removeLabel = viewer.addOverlay((overlay) => {
      const context = overlay.context;
      const middle = overlay.project([
        (pair.from[0] + pair.to[0]) / 2,
        (pair.from[1] + pair.to[1]) / 2,
        (pair.from[2] + pair.to[2]) / 2,
      ]);
      if (middle === null) {
        return;
      }
      context.font = LABEL_FONT;
      const width = context.measureText(text).width + 2 * LABEL_PADDING_PX;
      context.fillStyle = colors.plate;
      context.fillRect(middle.x - width / 2, middle.y - LABEL_HEIGHT_PX / 2, width, LABEL_HEIGHT_PX);
      context.fillStyle = colors.text;
      context.textAlign = 'center';
      context.textBaseline = 'middle';
      context.fillText(text, middle.x, middle.y);
    });
    return () => {
      removeLabel();
      viewer.setAnalysisMarks(null);
    };
  }, [viewer, pair, locale, theme, t]);
}

/** A table of rows under a caption. */
function RowTable({ caption, rows }: { readonly caption: string; readonly rows: readonly Row[] }) {
  return (
    <table className="mass-table measure-table">
      <caption>{caption}</caption>
      <tbody>
        {rows.map(([label, value]) => (
          <tr key={label}>
            <th scope="row">{label}</th>
            <td>{value}</td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/** The panel of the measure. */
export function MeasurePanel() {
  const t = useTranslate();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const viewer = useUi((state) => state.viewer);
  const nameOf = useNameLabel();
  const ready = useAppState((state) => state.connection.status === 'ready' && state.mode.kind === 'model');
  const part = useAppState((state) => state.part);
  const mode = useAppState((state) => state.mode);
  const view = useAppState((state) => state.views.Main);
  const selection = useAppState((state) => state.selection);
  // The last two faces, edges or vertices selected.
  const [dropped, objects] = useMemo(() => {
    const known = viewObjects(view);
    const topology = selection.filter((name) => {
      const kind = known.get(name)?.kind;
      return kind === 'face' || kind === 'edge' || kind === 'vertex';
    });
    return [topology.slice(0, -MEASURED_OBJECTS), topology.slice(-MEASURED_OBJECTS)];
  }, [view, selection]);
  // A third one selected drops the oldest from the selection too, so that the view shows as selected what is measured.
  useEffect(() => {
    if (dropped.length > 0) {
      app.actions.select(selection.filter((name) => !dropped.includes(name)));
    }
  }, [app, dropped, selection]);
  const key = objects.join(',');
  const query = useMemo((): EvaluationQuery<'measure'> | null => {
    return !ready || part === null || key === ''
      ? null
      : { type: 'measure', view: evaluatedView(mode), objects: key.split(',').map(Number) };
  }, [ready, part, mode, key]);
  useEffect(() => {
    void app.actions.evaluate('measure', query);
  }, [app, query]);
  useEffect(() => () => void app.actions.evaluate('measure', null), [app]);
  const evaluation = useAppState((state) => state.evaluations.measure);
  const current = evaluation?.query === query ? evaluation : null;
  const value = current?.value?.measure ?? null;
  useDistanceDisplay(viewer, value?.pair ?? null);
  return (
    <EvaluateFrame icon="measure" title="command.measure">
      {query === null && <SelectHint text="measure.hint" />}
      {current?.pending === true && <p className="evaluate-hint">{t('measure.pending')}</p>}
      {current?.error && (
        <p className="evaluate-problem" role="alert">
          <MessageText message={requestErrorMessage(locale, current.error, nameOf)} />
        </p>
      )}
      {value?.pair && <RowTable caption={t('measure.pair')} rows={pairRows(value.pair, locale, t)} />}
      {value?.items.map((item) => {
        const name = item.type === 'face' ? item.face : item.type === 'edge' ? item.edge : item.vertex;
        return <RowTable key={name} caption={nameOf(name)} rows={itemRows(item, locale, t)} />;
      })}
    </EvaluateFrame>
  );
}
