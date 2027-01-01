// The X-Ray: what the kernel holds about the Face, Edge or Vertex selected last, in sections that fold, the important
// first: its geometry with the numbers that define it, its control points as a list that lights up with the net in the
// 3D view, what it joins, its tolerances and its mesh. The panel asks the kernel and keeps the answer in the state of the
// UI (`UiState.xray`), from which the 3D view draws the net and the mesh. A section, or all of it, can be copied with
// every number in full precision.
import type { NameId, Revived, XrayDetail, XrayLoop, XrayView } from '@purrametric/protocol';
import { type EvaluationQuery, viewObjects } from '@purrametric/store';
import { type ReactNode, useEffect, useMemo } from 'react';

import { useAppState, useNameLabel, useOwnNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { Section } from '../../features/fields';
import { evaluatedView } from '../../evaluate/views';
import { requestErrorMessage } from '../../i18n/errors';
import type { MessageKey, Translate } from '../../i18n/i18n';
import { Icon } from '../../icons';
import { type ControlNet, controlPoint, NET_COLORS } from '../../modes/xray-net';
import { shownTheme } from '../../theme';
import { changeEvaluateSettings, showXray } from '../../ui-store';
import { MessageText } from '../MessageText';
import { EvaluateFrame, SelectHint, ToggleSwitch } from './EvaluateFrame';
import { measureFormat } from './measured';
import { VirtualList } from './VirtualList';
import { JOINT_LABELS, type Row, type RowGroup, rowsText, type XrayRows, xrayRows } from './xray-rows';

/** The height of a row of a list, in CSS pixels: a line of the small text of a table with a little air. */
const LIST_ROW_PX = 20;

/** The most rows a list shows at once: enough for the net of a light patch, with the sections below still in reach. */
const LIST_ROWS = 14;

/** The decimals of the coordinates and the weights in the list: a thousandth of a millimetre, as measured points. */
const COORDINATE_DECIMALS = 3;

/** A button that copies `text`, made when it is pressed. */
function CopyButton({ label, text }: { readonly label: string; readonly text: () => string }) {
  const { environment } = useUiContext();
  return (
    <button
      type="button"
      className="pm-toggle xray-copy"
      title={label}
      aria-label={label}
      onClick={() => void environment.copyText(text())}
    >
      <Icon name="text" />
    </button>
  );
}

/** A section of the X-Ray with the button that copies it. */
function CopiedSection({
  title,
  closed = false,
  text,
  children,
}: {
  readonly title: MessageKey;
  readonly closed?: boolean;
  readonly text: () => string;
  readonly children: ReactNode;
}) {
  const t = useTranslate();
  return (
    <Section
      title={title}
      closed={closed}
      action={<CopyButton label={t('xray.copySection', { section: t(title) })} text={text} />}
    >
      {children}
    </Section>
  );
}

/** Groups of rows, a table each; a value shows its full precision as its tooltip. */
function Groups({ groups }: { readonly groups: readonly RowGroup[] }) {
  // The labels of the rows of a group tell it from the others of a section, with its caption: a Line may be both the
  // profile and the path of a sweep.
  return groups.map(({ caption, columns, rows }) => (
    <table key={[caption, ...rows.map((row) => row.label)].join()} className="xray-table">
      {caption !== null && <caption>{caption}</caption>}
      {columns.length > 0 && (
        <thead>
          <tr>
            <td />
            {columns.map((column) => (
              <th key={column} scope="col">
                {column}
              </th>
            ))}
          </tr>
        </thead>
      )}
      <tbody>
        {rows.map(({ label, cells }) => (
          <tr key={label}>
            <th scope="row">{label}</th>
            {cells.map((cell, column) => (
              <td key={columns[column] ?? label} title={cell.exact}>
                {cell.shown}
              </td>
            ))}
          </tr>
        ))}
      </tbody>
    </table>
  ));
}

/** A Face, an Edge or a Vertex by its name: hovered it lights up in the view, pressed it is selected and shown here. */
function ObjectLink({ name }: { readonly name: NameId }) {
  const { app } = useUiContext();
  const labelOf = useNameLabel();
  const ownLabelOf = useOwnNameLabel();
  // Pressed, the row leaves the panel with the pointer still on it, which then never leaves it.
  useEffect(() => () => app.actions.setHover(null), [app]);
  return (
    <button
      type="button"
      className="xray-link"
      title={labelOf(name)}
      onClick={() => app.actions.select([name])}
      onPointerEnter={() => app.actions.setHover(name)}
      onPointerLeave={() => app.actions.setHover(null)}
    >
      {ownLabelOf(name)}
    </button>
  );
}

/** Several objects under a label, a row each. */
function Links({ label, names }: { readonly label: MessageKey; readonly names: readonly NameId[] }) {
  const t = useTranslate();
  return (
    <div className="xray-links">
      <span className="xray-links-label">{t(label)}</span>
      <VirtualList
        label={t(label)}
        count={names.length}
        rowHeight={LIST_ROW_PX}
        visibleRows={LIST_ROWS}
        renderRow={(k) => {
          const name = names[k];
          return name === undefined ? null : <ObjectLink name={name} />;
        }}
      />
    </div>
  );
}

/** The loops of a Face: per loop a heading and a row per Edge, with the Face on its other side and how they join. */
function Loops({ loops }: { readonly loops: readonly Revived<XrayLoop>[] }) {
  const t = useTranslate();
  const rows = useMemo(
    () =>
      loops.flatMap((loop, index) => [
        { heading: { index, edges: loop.edges.length }, edge: null },
        ...loop.edges.map((edge) => ({ heading: null, edge })),
      ]),
    [loops],
  );
  return (
    <VirtualList
      label={t('xray.loops')}
      count={rows.length}
      rowHeight={LIST_ROW_PX}
      visibleRows={LIST_ROWS}
      renderRow={(k) => {
        const shown = rows[k];
        if (shown?.heading) {
          const { index, edges } = shown.heading;
          return <span className="xray-loop">{t('xray.loop', { number: index + 1, edges })}</span>;
        }
        if (!shown?.edge) {
          return null;
        }
        const { edge, neighbour, joint } = shown.edge;
        return (
          <span className="xray-edge">
            <ObjectLink name={edge} />
            {neighbour !== null && <ObjectLink name={neighbour} />}
            <span className={`xray-joint xray-joint-${joint}`}>{t(JOINT_LABELS[joint])}</span>
          </span>
        );
      }}
    />
  );
}

/** The area of the shown Face, asked for on its own, so that the rest does not wait for it; none until it is there. */
function useArea(face: NameId | null, query: EvaluationQuery<'xray'> | null): number | null {
  const { app } = useUiContext();
  const measure = useMemo(
    (): EvaluationQuery<'measure'> | null =>
      face === null || query === null ? null : { type: 'measure', view: query.view, objects: [face] },
    [face, query],
  );
  useEffect(() => {
    void app.actions.evaluate('measure', measure);
  }, [app, measure]);
  useEffect(() => () => void app.actions.evaluate('measure', null), [app]);
  const evaluation = useAppState((state) => state.evaluations.measure);
  const [item] = (evaluation?.query === measure ? evaluation.value?.measure.items : null) ?? [];
  return item?.type === 'face' ? item.area : null;
}

/** A row of texts. */
function named(label: string, ...texts: readonly string[]): Row {
  return { label, cells: texts.map((text) => ({ shown: text, exact: text })) };
}

/** What an object joins, as rows to copy. */
function topologyRows(
  detail: Revived<XrayDetail>,
  area: number | null,
  rows: XrayRows,
  t: Translate,
  labelOf: (name: NameId) => string,
): readonly Row[] {
  const each = (label: MessageKey, names: readonly NameId[]) => names.map((name) => named(t(label), labelOf(name)));
  switch (detail.type) {
    case 'face':
      return [
        named(t('xray.body'), labelOf(detail.body), t(detail.solid ? 'xray.solid' : 'xray.sheet')),
        ...(area === null ? [] : [rows.measured('measure.area', area, 'area')]),
        ...detail.loops.flatMap((loop, index) => [
          named(t('xray.loop', { number: index + 1, edges: loop.edges.length })),
          ...loop.edges.map(({ edge, neighbour, joint }) =>
            named(labelOf(edge), neighbour === null ? '' : labelOf(neighbour), t(JOINT_LABELS[joint])),
          ),
        ]),
      ];
    case 'edge':
      return [
        named(t('xray.joint'), t(JOINT_LABELS[detail.joint])),
        ...each('xray.faces', detail.faces),
        ...each('xray.vertices', detail.vertices),
      ];
    case 'vertex':
      return [...each('xray.edges', detail.edges), ...each('xray.faces', detail.faces)];
  }
}

/** What an object joins, with links to its neighbours. */
function Topology({ detail, area }: { readonly detail: Revived<XrayDetail>; readonly area: number | null }) {
  const t = useTranslate();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const labelOf = useNameLabel();
  switch (detail.type) {
    case 'face': {
      const { body, solid, loops } = detail;
      return (
        <>
          <table className="xray-table">
            <tbody>
              <tr>
                <th scope="row">{t('xray.body')}</th>
                <td onPointerEnter={() => app.actions.setHover(body)} onPointerLeave={() => app.actions.setHover(null)}>
                  {labelOf(body)} ({t(solid ? 'xray.solid' : 'xray.sheet')})
                </td>
              </tr>
              <tr>
                <th scope="row">{t('measure.area')}</th>
                <td title={area === null ? undefined : String(area)}>
                  {area === null ? '…' : measureFormat(locale, t).number(area, 'area')}
                </td>
              </tr>
            </tbody>
          </table>
          <Loops loops={loops} />
        </>
      );
    }
    case 'edge':
      return (
        <>
          <p className="xray-line">
            {t('xray.joint')}
            <span className={`xray-joint xray-joint-${detail.joint}`}>{t(JOINT_LABELS[detail.joint])}</span>
          </p>
          <Links label="xray.faces" names={detail.faces} />
          {detail.vertices.length === 0 ? (
            <p className="evaluate-hint">{t('xray.ring')}</p>
          ) : (
            <Links label="xray.vertices" names={detail.vertices} />
          )}
        </>
      );
    case 'vertex':
      return (
        <>
          <Links label="xray.edges" names={detail.edges} />
          <Links label="xray.faces" names={detail.faces} />
        </>
      );
  }
}

/** The heads of the columns of the list of `net`: the indices, the coordinates and the weight of a rational one. */
function pointColumns(net: ControlNet, t: Translate): readonly string[] {
  return [
    ...(net.counts[1] === 1 ? ['i'] : ['i', 'j']),
    t('xray.x'),
    t('xray.y'),
    t('xray.z'),
    ...(net.weights === null ? [] : [t('xray.weight')]),
  ];
}

/** The indices of the control point `node` of `net`: along U and along V, or along a Curve. */
function indicesOf(net: ControlNet, node: number): readonly number[] {
  const across = net.counts[1];
  return across === 1 ? [node] : [Math.floor(node / across), node % across];
}

/** The numbers of the control point `node` of `net`: its coordinates and, of a rational one, its weight. */
function numbersOf(net: ControlNet, node: number): readonly number[] {
  const weight = net.weights?.[node];
  return [...(controlPoint(net, node) ?? []), ...(weight === undefined ? [] : [weight])];
}

/** The control points as text to paste into a table, in full precision. */
function pointsText(net: ControlNet, t: Translate): string {
  const lines = Array.from({ length: net.counts[0] * net.counts[1] }, (_, node) =>
    [...indicesOf(net, node), ...numbersOf(net, node)].map(String).join('\t'),
  );
  return [pointColumns(net, t).join('\t'), ...lines].join('\n');
}

/**
 * The control points of the net as a list: the row under the pointer lights up its point in the view and the other way
 * round, a press picks the point or lets go of it, and the list shows the one picked in the view.
 */
function ControlPoints({ net }: { readonly net: ControlNet }) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const colors = NET_COLORS[useUi(shownTheme)];
  const hot = useUi((state) => state.hoverControlPoint);
  const picked = useUi((state) => state.pickedControlPoint);
  const format = useMemo(() => measureFormat(locale, t), [locale, t]);
  const columns = pointColumns(net, t);
  const [along, across] = net.counts;
  const kind = `xray-point${across === 1 ? ' of-curve' : ''}${net.weights === null ? '' : ' weighted'}`;
  return (
    <>
      <p className="xray-legend">
        {(across === 1 ? (['u'] as const) : (['u', 'v'] as const)).map((axis) => (
          <span key={axis}>
            <span className="xray-line-swatch" style={{ background: colors[axis] }} />
            {across === 1
              ? t('xray.pointCount', { count: along })
              : t(axis === 'u' ? 'xray.alongU' : 'xray.alongV', { count: axis === 'u' ? along : across })}
          </span>
        ))}
      </p>
      <div className={`${kind} xray-point-head`} aria-hidden="true">
        {columns.map((column) => (
          <span key={column}>{column}</span>
        ))}
      </div>
      <VirtualList
        label={t('xray.controlPoints')}
        count={along * across}
        rowHeight={LIST_ROW_PX}
        visibleRows={LIST_ROWS}
        reveal={picked}
        renderRow={(node) => (
          <button
            type="button"
            aria-pressed={picked === node}
            className={`${kind}${picked === node ? ' picked' : ''}${hot === node ? ' hot' : ''}`}
            title={numbersOf(net, node).join('; ')}
            onClick={() => ui.setState({ pickedControlPoint: picked === node ? null : node })}
            onPointerEnter={() => ui.setState({ hoverControlPoint: node })}
            onPointerLeave={() => ui.setState({ hoverControlPoint: null })}
          >
            {indicesOf(net, node).map((index, k) => (
              <span key={`index ${String(k)}`} className="xray-index">
                {index}
              </span>
            ))}
            {numbersOf(net, node).map((value, k) => (
              <span key={`number ${String(k)}`}>{format.fixed(value, COORDINATE_DECIMALS)}</span>
            ))}
          </button>
        )}
      />
    </>
  );
}

/** The title of the section of the geometry of an object. */
const GEOMETRY_TITLES: Readonly<Record<XrayDetail['type'], MessageKey>> = {
  face: 'xray.surface',
  edge: 'xray.curve',
  vertex: 'xray.position',
};

/** Why an object has no control points: the kind of its geometry; none for a Vertex, of which nobody expects any. */
function withoutPoints(detail: Revived<XrayDetail>, rows: XrayRows, t: Translate): string | null {
  switch (detail.type) {
    case 'face':
      return t('xray.noPoints', { kind: rows.surfaceKind(detail.surface.type) });
    case 'edge':
      return t('xray.noPoints', { kind: rows.curveKind(detail.curve.type) });
    case 'vertex':
      return null;
  }
}

/** Everything the X-Ray shows of an object. */
function Shown({ xray, area }: { readonly xray: Revived<XrayView>; readonly area: number | null }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const labelOf = useNameLabel();
  const rows = useMemo(() => xrayRows(locale, t), [locale, t]);
  const { detail, net, mesh } = xray;
  const geometry = useMemo(() => rows.geometry(detail), [rows, detail]);
  const knots = useMemo(() => rows.knots(detail), [rows, detail]);
  const accuracy = useMemo(() => rows.accuracy(detail), [rows, detail]);
  const meshRows = useMemo(() => (mesh === null ? null : rows.mesh(mesh)), [rows, mesh]);
  const none = withoutPoints(detail, rows, t);
  const topologyText = () =>
    rowsText([{ caption: null, columns: [], rows: topologyRows(detail, area, rows, t, labelOf) }]);
  const everything = () => {
    const sections: readonly (readonly [MessageKey, string])[] = [
      [GEOMETRY_TITLES[detail.type], rowsText(geometry)],
      ...(net === null ? [] : [['xray.controlPoints', pointsText(net, t)] as const]),
      ...(knots.length === 0 ? [] : [['xray.knots', rowsText(knots)] as const]),
      ['xray.topology', topologyText()],
      ['xray.accuracy', rowsText(accuracy)],
      ...(meshRows === null ? [] : [['xray.mesh', rowsText(meshRows)] as const]),
    ];
    return [labelOf(xray.object), ...sections.map(([title, text]) => `${t(title)}\n${text}`)].join('\n\n');
  };
  return (
    <>
      <div className="xray-object">
        <strong>{labelOf(xray.object)}</strong>
        <CopyButton label={t('xray.copyAll')} text={everything} />
      </div>
      <CopiedSection title={GEOMETRY_TITLES[detail.type]} text={() => rowsText(geometry)}>
        <Groups groups={geometry} />
        {net === null && none !== null && <p className="xray-none">{none}</p>}
      </CopiedSection>
      {net !== null && (
        <CopiedSection title="xray.controlPoints" text={() => pointsText(net, t)}>
          <ControlPoints net={net} />
        </CopiedSection>
      )}
      {knots.length > 0 && (
        <CopiedSection title="xray.knots" text={() => rowsText(knots)}>
          <Groups groups={knots} />
        </CopiedSection>
      )}
      <CopiedSection title="xray.topology" text={topologyText}>
        <Topology detail={detail} area={area} />
      </CopiedSection>
      <CopiedSection title="xray.accuracy" text={() => rowsText(accuracy)}>
        <Groups groups={accuracy} />
      </CopiedSection>
      {meshRows !== null && (
        <CopiedSection title="xray.mesh" closed text={() => rowsText(meshRows)}>
          <Groups groups={meshRows} />
        </CopiedSection>
      )}
    </>
  );
}

/** The panel of the X-Ray. */
export function XRayPanel() {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const { net, mesh } = useUi((state) => state.evaluateSettings.xray);
  const nameOf = useNameLabel();
  const ready = useAppState((state) => state.connection.status === 'ready' && state.mode.kind === 'model');
  const part = useAppState((state) => state.part);
  const mode = useAppState((state) => state.mode);
  const view = useAppState((state) => state.views.Main);
  const selection = useAppState((state) => state.selection);
  // Of the Face, Edge or Vertex selected last. Asked again for another part and for new meshes of the view.
  const query = useMemo((): EvaluationQuery<'xray'> | null => {
    const known = viewObjects(view);
    const object = selection.findLast((name) => {
      const kind = known.get(name)?.kind;
      return kind === 'face' || kind === 'edge' || kind === 'vertex';
    });
    return !ready || part === null || object === undefined
      ? null
      : { type: 'xray', view: evaluatedView(mode), object, mesh };
  }, [ready, part, view, mode, selection, mesh]);
  useEffect(() => {
    void app.actions.evaluate('xray', query);
  }, [app, query]);
  const evaluation = useAppState((state) => state.evaluations.xray);
  const current = evaluation?.query === query ? evaluation : null;
  useEffect(() => {
    // While the answer about the same object is awaited, e.g. with its mesh, what is shown stays.
    if (query === null || current?.error || ui.getState().xray?.object !== query.object) {
      showXray(ui, current?.value?.xray ?? null);
    } else if (current?.value) {
      showXray(ui, current.value.xray);
    }
  }, [ui, query, current]);
  useEffect(
    () => () => {
      void app.actions.evaluate('xray', null);
      showXray(ui, null);
    },
    [app, ui],
  );
  const shown = useUi((state) => state.xray);
  const area = useArea(shown?.detail.type === 'face' ? shown.object : null, query);
  return (
    <EvaluateFrame icon="xray" title="command.xray">
      <div className="pm-row">
        <span className="pm-label">{t('xray.controlPoints')}</span>
        <ToggleSwitch
          label={t('xray.showNet')}
          on={net}
          change={(on) => changeEvaluateSettings(ui, 'xray', { net: on })}
        />
      </div>
      <div className="pm-row">
        <span className="pm-label">{t('xray.mesh')}</span>
        <ToggleSwitch
          label={t('xray.showMesh')}
          on={mesh}
          change={(on) => changeEvaluateSettings(ui, 'xray', { mesh: on })}
        />
      </div>
      {query === null && <SelectHint text="xray.hint" />}
      {current?.error && (
        <p className="evaluate-problem" role="alert">
          <MessageText message={requestErrorMessage(locale, current.error, nameOf)} />
        </p>
      )}
      {shown !== null && <Shown key={shown.object} xray={shown} area={area} />}
    </EvaluateFrame>
  );
}
