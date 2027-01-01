// The Freeform feature: faces rebuilt as light B-spline nets, softened, joined to what lies beside them or to edges of
// other sheets, and shaped by hand at their control points. Its commands are Freeform, which opens the Freeform that
// shapes the picked face already instead of making a second one, Rebuild Face for every selected face, Edit Net, which
// opens the Freeform that rebuilt the selected faces or is selected itself, and Align, which brings an open edge to the
// edge of another sheet. Its page has the faces, the tools of the hand, the net, a row per edge with its joint, and the
// named moves; its tags in the 3D view step the conditions of the edges and say what they miss. The control points are
// dragged in the 3D view (see `freeformNetsController`); a drag is no row of the page.
import type {
  FreeformCutView,
  FreeformEvening,
  FreeformFrame,
  FreeformTargetPart,
  NameId,
  Revived,
} from '@purrametric/protocol';
import { type App, type AppState, inputView, selectedFeature, type Spec, viewMiddle } from '@purrametric/store';
import { Fragment, useEffect, useId, useState } from 'react';
import type { StoreApi } from 'zustand/vanilla';

import { command, inModel } from '../commands/command';
import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { CONTINUITY_NAMES } from '../evaluate/settings';
import { formatMeasures, formatNumber, listText, type Locale, type MessageKey, translate } from '../i18n/i18n';
import { faceIndex, freeOf, pickedNet, netPoint } from '../modes/freeform-net';
import { MAX_SPLINE_DEGREE } from '../modes/sketch/tools';
import type { UiState } from '../ui-store';
import { displayValue, type ExpressionUnit, PERCENT_PER_SHARE } from './expression';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  MeasureField,
  Section,
  SelectionBox,
  SliderField,
  ValueRow,
  WholeNumberField,
} from './fields';
import {
  type FeatureMarker,
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  lastReshaping,
  nameListField,
  ON_SURFACES_TAB,
  openPage,
  optionalNameField,
  selectedEdges,
  selectedFaces,
  type SelectionField,
} from './feature-module';
import {
  aligned,
  areFixed,
  type Component,
  COMPONENT_AXES,
  type Condition,
  conditionIndex,
  conditionOf,
  conditionsOf,
  type EdgeChoice,
  type EdgeView,
  type Entry,
  evening,
  type FaceNet,
  FREEFORM_CORNERS,
  freeformComplete,
  freeformEdgesOf,
  freeformNumbers,
  type FreeformReport,
  freeformReportOf,
  type FreeformSpec,
  isAligned,
  isShaped,
  missOf,
  NEUTRAL_TENSION,
  newEntry,
  newFreeform,
  nextCondition,
  reportedEdge,
  type SpansMethod,
  spansMethod,
  splitFaces,
  turnedDirection,
  withComponent,
  withCondition,
  withEdge,
  withEntry,
  withFaces,
  withMoreRows,
  withoutEntry,
  withoutShaping,
  withoutTarget,
  withSpansMethod,
  withStroke,
} from './freeform';
import { type HandAxes, type HandCentre, PAGE_FREEFORM_TOOLS } from './freeform-tools';
import { DegreeFields, type NetSize, SpansFields, withDegree } from './net-space';
import { DEFAULT_PLANE_CHOICE, optionalPlaneChoiceField, planeChoiceField } from './plane-choice';

/** The codes of the errors that concern the falloff of an entry and the softness. */
const RADIUS_FAILURE = 'Parameter.RadiusOutOfRange';
const SOFTNESS_FAILURE = 'Parameter.SoftnessOutOfRange';

/** The codes of the errors of the tolerance: out of range, or no net keeps it. */
const TOLERANCE_FAILURES: ReadonlySet<string> = new Set([
  'Parameter.LengthNotPositive',
  'Parameter.NetToleranceTooFine',
  'Operation.Freeform.ToleranceNotReached',
  'Operation.Freeform.NetNotOrdered',
  'Operation.Freeform.NetNeverOrdered',
]);

/** The farthest falloff of the slider, in control points: beyond, a move takes the whole of a usual net with it. */
const MAX_FALLOFF = 6;

/** The step of the falloff, in control points. */
const FALLOFF_STEP = 0.5;

/**
 * The share of the way to the even net a press of Even out brings the control points: half, so that a press shows what
 * it does and a few of them come close to all of it.
 */
const EVEN_SHARE = 0.5;

/** The most rows that follow an edge brought to a target. */
const MAX_BLEND = 8;

/** The frames of an entry, as the page offers them. */
const FRAMES: readonly ChoiceOption<FreeformFrame['type']>[] = [
  { value: 'surface', label: 'freeform.frameSurface' },
  { value: 'rows', label: 'freeform.frameRows' },
  { value: 'world', label: 'freeform.frameWorld' },
  { value: 'plane', label: 'freeform.framePlane' },
];

/** The axes of an entry that has some of its own, which the page shows but does not offer. */
const OWN_AXES: ChoiceOption<FreeformFrame['type']> = { value: 'axes', label: 'freeform.frameAxes' };

/** The axes of the handles, as the page offers them. */
const HAND_AXES: readonly ChoiceOption<HandAxes>[] = [
  { value: 'surface', label: 'freeform.frameSurface' },
  { value: 'rows', label: 'freeform.frameRows' },
  { value: 'world', label: 'freeform.frameWorld' },
  { value: 'view', label: 'freeform.frameView' },
];

/** The centres of a turn and a scaling, as the page offers them. */
const CENTRES: readonly ChoiceOption<Exclude<HandCentre, number>>[] = [
  { value: 'middle', label: 'freeform.centreMiddle' },
  { value: 'start', label: 'freeform.centreStart' },
  { value: 'end', label: 'freeform.centreEnd' },
];

/** The centre on a control point clicked in the view, which the page shows while it is one. */
const CLICKED_CENTRE = { value: 'clicked', label: 'freeform.centreClicked' } as const;

/** The ways the spans of the nets are given, as the page offers them. */
const SPANS_METHODS: readonly ChoiceOption<SpansMethod>[] = [
  { value: 'tolerance', label: 'freeform.spansTolerance' },
  { value: 'fixed', label: 'freeform.spansFixed' },
];

/** The ways to even a net out, as the page offers them. */
const EVENINGS: readonly { readonly part: FreeformEvening; readonly label: MessageKey; readonly tip: MessageKey }[] = [
  { part: 'full', label: 'freeform.evenFull', tip: 'freeform.evenFullTip' },
  { part: 'height', label: 'freeform.evenHeight', tip: 'freeform.evenHeightTip' },
  { part: 'flow', label: 'freeform.evenFlow', tip: 'freeform.evenFlowTip' },
];

/** The parts of a target an edge comes to lie on, as the page offers them. */
const TARGET_PARTS: readonly ChoiceOption<FreeformTargetPart>[] = [
  { value: 'whole', label: 'freeform.targetWhole' },
  { value: 'beside', label: 'freeform.targetBeside' },
];

/** The name of each condition, as a choice and the tag of an edge show it. */
const CONDITION_NAMES: Readonly<Record<Condition, MessageKey>> = { free: 'freeform.free', ...CONTINUITY_NAMES };

/** The text of each condition in the tag of an edge in the 3D view. */
const TAG_TEXTS: Readonly<Record<Condition, MessageKey>> = {
  free: 'freeform.free',
  G0: 'meowNurbs.tag.G0',
  G1: 'meowNurbs.tag.G1',
  G2: 'meowNurbs.tag.G2',
  G3: 'meowNurbs.tag.G3',
};

/**
 * The text of what an edge misses per level, with the unit its value is read in: the gap in mm, the angle in degrees,
 * the difference of the curvatures and of their rates in percent.
 */
const MISS_TEXTS = {
  G0: { text: 'freeform.missG0', unit: 'length' },
  G1: { text: 'freeform.missG1', unit: 'angle' },
  G2: { text: 'freeform.missG2', unit: 'percent' },
  G3: { text: 'freeform.missG3', unit: 'percent' },
} as const satisfies Record<string, { readonly text: MessageKey; readonly unit: ExpressionUnit }>;

/** The labels of the components of an offset. */
const COMPONENT_LABELS: Readonly<Record<Component, MessageKey>> = {
  0: 'freeform.offsetX',
  1: 'freeform.offsetY',
  2: 'freeform.offsetZ',
};

/** The list of the faces, of solids and of surface bodies, which a pick toggles. */
const FACE_LIST: SelectionField<'freeform'> = nameListField(
  { id: 'faces', label: 'freeform.faces', hint: 'freeform.facesHint', kinds: ['face'] },
  (spec) => spec.faces,
  withFaces,
);

/**
 * The field of the faces. A pick of the one face whose net the view shows changes nothing: it is a click between two
 * control points of that net, which must not take the net away. The page removes that face from the list.
 */
export const FACES: SelectionField<'freeform'> = {
  ...FACE_LIST,
  pick(spec, hit, state) {
    const next = FACE_LIST.pick(spec, hit, state);
    const report = freeformReportOf(state);
    // A face that is split has its nets under the names of its pieces and is named by its cuts.
    const hasNet = [...(report?.faces ?? []), ...(report?.cuts ?? [])].some(({ face }) => spec.faces.includes(face));
    return next !== null && next.faces.length === 0 && hasNet ? spec : next;
  },
};

/** The field of the edge along which U runs, which a new pick replaces; empty for the kernel's choice. */
const DIRECTION: SelectionField<'freeform'> = optionalNameField(
  { id: 'direction', label: 'freeform.direction', hint: 'freeform.directionHint', kinds: ['edge'] },
  (spec) => spec.direction,
  (spec, direction) => ({ ...spec, direction }),
);

/** The field of the vertices between the sides of the net; the last four picked. */
const CORNERS: SelectionField<'freeform'> = nameListField(
  { id: 'corners', label: 'freeform.corners', hint: 'freeform.cornersHint', kinds: ['vertex'] },
  (spec) => spec.corners ?? [],
  (spec, corners) => ({ ...spec, corners: corners.slice(-FREEFORM_CORNERS) }),
);

/** The field of the plane the drags are mirrored about; empty for no mirror. */
const SYMMETRIC: SelectionField<'freeform'> = optionalPlaneChoiceField(
  { id: 'symmetric', label: 'freeform.symmetric', hint: 'planeChoice.hint' },
  (spec) => spec.symmetric ?? null,
  (spec, symmetric) => {
    const { symmetric: _, ...others } = spec;
    return symmetric === null ? others : { ...others, symmetric };
  },
);

/** The face of the input that has the edge `edge` alone, so that it can be moved; none for an edge of two faces. */
function openFaceOf(state: AppState, edge: NameId): NameId | null {
  const faces = [...inputView(state).faces].filter(([, face]) => face.edges.some((side) => side.edge === edge));
  const [only, ...others] = faces;
  return only === undefined || others.length > 0 ? null : only[0];
}

/** The parameters with the open edge `edge` about to be brought to another one, its face among the faces. */
function withAligned(spec: FreeformSpec, edge: NameId, face: NameId): FreeformSpec {
  return aligned(spec.faces.includes(face) ? spec : withFaces(spec, [...spec.faces, face]), edge);
}

/**
 * The field of the open edges brought to edges of other sheets. A pick of an open edge puts it in, with its face, and
 * leaves the next pick to its target; a pick of one that is in takes it out.
 */
const ALIGN: SelectionField<'freeform'> = {
  id: 'align',
  label: 'freeform.align',
  hint: 'freeform.alignHint',
  kinds: ['edge'],
  items: (spec) => spec.edges.filter(isAligned).map(({ edge }) => ({ kind: 'name', name: edge })),
  pick(spec, hit, state) {
    const face = hit.kind === 'edge' ? openFaceOf(state, hit.name) : null;
    if (hit.kind !== 'edge' || face === null) {
      return null;
    }
    const at = conditionIndex(spec, hit.name);
    const asked = at === null ? undefined : spec.edges[at];
    return asked !== undefined && isAligned(asked) ? withoutTarget(spec, hit.name) : withAligned(spec, hit.name, face);
  },
  vacant: (spec) => !spec.edges.some(isAligned),
  remove: (spec, item) => (item.kind === 'name' ? withoutTarget(spec, item.name) : spec),
  renamed: (spec, rename) => ({ ...spec, edges: spec.edges.map((asked) => ({ ...asked, edge: rename(asked.edge) })) }),
};

/** The id of the field of the target of the condition `k`. */
function targetFieldId(k: number): string {
  return `target${k}`;
}

/** The field of the edge the edge of condition `k` is brought to, which a new pick replaces. */
function targetField(k: number): SelectionField<'freeform'> {
  const target = (spec: FreeformSpec) => spec.edges[k]?.target;
  return {
    ...optionalNameField<FreeformSpec>(
      { id: targetFieldId(k), label: 'freeform.target', hint: 'freeform.targetHint', kinds: ['edge'] },
      (spec) => target(spec)?.edge ?? null,
      (spec, edge) => {
        const asked = spec.edges[k];
        if (asked === undefined) {
          return spec;
        }
        return edge === null
          ? withoutTarget(spec, asked.edge)
          : withEdge(
              spec,
              { edge: asked.edge, used: asked.condition },
              {
                target: { edge, part: target(spec)?.part ?? 'whole' },
              },
            );
      },
    ),
    vacant(spec) {
      const asked = spec.edges[k];
      return asked !== undefined && isAligned(asked) && asked.target === undefined;
    },
  };
}

/** The id of the field of the plane of the frame of entry `k`. */
export function framePlaneFieldId(k: number): string {
  return `entry${k}Plane`;
}

/** The id of the field of the mirror plane of entry `k`. */
export function symmetricFieldId(k: number): string {
  return `entry${k}Symmetric`;
}

/**
 * The field of the plane of the frame of entry `k`: a base plane, a planar face or a construction plane, which a new
 * pick replaces; removed, `DEFAULT_PLANE_CHOICE`.
 */
function framePlaneField(k: number): SelectionField<'freeform'> {
  return planeChoiceField(
    { id: framePlaneFieldId(k), label: 'freeform.plane' },
    (spec) => {
      const frame = spec.edits[k]?.frame;
      return frame?.type === 'plane' ? frame.plane : DEFAULT_PLANE_CHOICE;
    },
    (spec, plane) => {
      const entry = spec.edits[k];
      return entry === undefined ? spec : withEntry(spec, k, { ...entry, frame: { type: 'plane', plane } });
    },
  );
}

/** The field of the plane entry `k` is mirrored about; empty for no mirror. */
function symmetricField(k: number): SelectionField<'freeform'> {
  return optionalPlaneChoiceField(
    { id: symmetricFieldId(k), label: 'freeform.symmetric', hint: 'planeChoice.hint' },
    (spec) => spec.edits[k]?.symmetric ?? null,
    (spec, symmetric) => {
      const entry = spec.edits[k];
      return entry === undefined ? spec : withEntry(spec, k, { ...entry, symmetric });
    },
  );
}

/**
 * What `edge` misses as a text, e.g. an angle in degrees; none where it holds.
 *
 * # Preconditions
 * None.
 */
export function missText(locale: Locale, edge: EdgeView): string | null {
  const missed = missOf(edge);
  if (missed === null) {
    return null;
  }
  const { text, unit } = MISS_TEXTS[missed.level];
  const [shown = ''] = formatMeasures(locale, [displayValue(unit, missed.value)]);
  return translate(locale, text, { value: shown });
}

/**
 * The tags of the edges of the chosen faces in the 3D view: each with its number on the page, its condition and, on a
 * net the kernel built, whether it misses it, at the middle of the edge in the input of the page, standing for the
 * edge; a click on one steps its condition (see `nextCondition`), also where the kernel could not build the net. An
 * edge the input does not show has no tag; none before the kernel gives the edges.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(edges) lookups in the input view once it is indexed (see `viewMiddle`).
 */
export function edgeTags(
  state: Pick<AppState, 'mode' | 'views'>,
  spec: FreeformSpec,
): readonly FeatureMarker<FreeformSpec>[] {
  const edges = freeformEdgesOf(state);
  if (edges.length === 0) {
    return [];
  }
  const report = freeformReportOf(state);
  const view = inputView(state);
  return edges.flatMap((edge, k) => {
    const middle = viewMiddle(view, edge.edge);
    const condition = conditionOf(spec, edge);
    const misses = (reportedEdge(report, edge.edge)?.missed ?? []).length > 0;
    return middle === null
      ? []
      : [
          {
            key: String(edge.edge),
            position: middle,
            look: {
              kind: 'tag',
              text: misses ? 'freeform.tagMissed' : 'freeform.tag',
              values: { n0: k + 1, condition: { key: TAG_TEXTS[condition] } },
              warns: misses,
            },
            object: edge.edge,
            clicked: withCondition(spec, edge, nextCondition(edge, condition)),
          },
        ];
  });
}

/** The size of a net as the parameters hold it. */
function wireSize({ degree, spans }: NetSize): { degree: [number, number]; spans: [number, number] } {
  return { degree: [degree[0], degree[1]], spans: [spans[0], spans[1]] };
}

/** Properties of a section of the page. */
interface SectionProps {
  readonly spec: FreeformSpec;
  readonly failure: string | null;
  readonly change: (spec: FreeformSpec) => void;
}

/** A button of the page. */
interface ToolButtonProps {
  readonly label: MessageKey;
  readonly tip: MessageKey;
  readonly disabled?: boolean;
  readonly run: () => void;
}

/** A button that does something to the net at once. */
function ToolButton({ label, tip, disabled = false, run }: ToolButtonProps) {
  const t = useTranslate();
  return (
    <button type="button" className="pm-btn" title={t(tip)} disabled={disabled} onClick={run}>
      {t(label)}
    </button>
  );
}

/** The button that shows the input of the page in place of its preview while it is held. */
function CompareButton() {
  const t = useTranslate();
  const { app } = useUiContext();
  const end = () => app.actions.setCompared(false);
  // Leaves with the page while held.
  useEffect(() => () => app.actions.setCompared(false), [app]);
  return (
    <button
      type="button"
      className="pm-btn"
      title={t('freeform.compareTip')}
      onPointerDown={() => app.actions.setCompared(true)}
      onPointerUp={end}
      onPointerLeave={end}
      onPointerCancel={end}
      onKeyDown={(event) => {
        if (event.key === ' ' && !event.repeat) {
          app.actions.setCompared(true);
        }
      }}
      onKeyUp={end}
      onBlur={end}
    >
      {t('freeform.compare')}
    </button>
  );
}

/** The note of the share of a move the control points that edges hold leave. */
function KeptNote({ label, kept }: { readonly label: MessageKey; readonly kept: number }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  return <div className="pm-note">{t(label, { n0: formatNumber(locale, Math.round(kept * PERCENT_PER_SHARE)) })}</div>;
}

/**
 * The tools of the hand: what is picked, the axes, the centre and the falloff of a drag, the plane it is mirrored about
 * and the share of the last one that edges left, the tools that act on the picked control points or, without any, on
 * all of a face, and how far the faces went.
 */
function ShapeSection({ spec, change }: Omit<SectionProps, 'failure'>) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const tools = useUi((state) => state.freeform);
  const report = useAppState(freeformReportOf);
  const set = (next: Partial<UiState['freeform']>) => ui.setState({ freeform: { ...ui.getState().freeform, ...next } });
  const net = report === null ? null : pickedNet(report, tools.picked);
  const picked = tools.picked?.nodes.length ?? 0;
  /** Per face the free control points a tool acts on: the picked ones, or without any all of every face. */
  const reached = () =>
    (report?.faces ?? []).flatMap((face) => {
      const at = faceIndex(spec, face);
      const nodes = net === null ? face.nodes.map((_, node) => node) : face === net ? (tools.picked?.nodes ?? []) : [];
      const points = freeOf(face, nodes).map((node) => netPoint(face, node));
      return at === null || points.length === 0 ? [] : [{ face, at, points }];
    });
  const even = (part: FreeformEvening) =>
    change(
      reached().reduce(
        (next, { face, at, points }) => withStroke(next, evening(face, at, points, part, EVEN_SHARE)),
        spec,
      ),
    );
  const name = () => {
    const [moved] = net === null ? [] : reached();
    if (moved !== undefined) {
      // An entry has numbers of its own, which the axes of a passing view would leave without a meaning.
      const frame = { type: tools.frame === 'view' ? ('world' as const) : tools.frame };
      const entry = newEntry(moved.face, moved.at, moved.points, { frame, falloff: tools.falloff });
      change({ ...spec, edits: [...spec.edits, entry] });
    }
  };
  const finer = withMoreRows(spec, report?.faces ?? []);
  const kept = net?.strokeKept ?? null;
  const farthest = report === null ? null : Math.max(0, ...report.faces.map((face) => face.deviation));
  return (
    <Section title="freeform.shape" icon="freeform">
      <div className="pm-selhint">
        {picked === 0
          ? t('freeform.shapeHint')
          : t(picked === 1 ? 'freeform.pickedHint.one' : 'freeform.pickedHint', { n0: picked })}
      </div>
      {(report?.cuts.length ?? 0) > 0 && <div className="pm-note">{t('freeform.editsSplit')}</div>}
      <ChoiceField label="freeform.axes" value={tools.frame} options={HAND_AXES} change={(frame) => set({ frame })} />
      <ChoiceField
        label="freeform.centre"
        value={typeof tools.centre === 'number' ? CLICKED_CENTRE.value : tools.centre}
        options={typeof tools.centre === 'number' ? [...CENTRES, CLICKED_CENTRE] : CENTRES}
        change={(centre) => centre !== CLICKED_CENTRE.value && set({ centre })}
      />
      <SliderField
        label="freeform.radius"
        value={tools.falloff}
        min={0}
        max={MAX_FALLOFF}
        step={FALLOFF_STEP}
        shown={formatNumber(locale, tools.falloff)}
        change={(falloff) => set({ falloff })}
      />
      <SelectionBox field={SYMMETRIC} spec={spec} change={change} />
      {kept !== null && kept < 1 && <KeptNote label="freeform.strokeKept" kept={kept} />}
      <div className="pm-selwrap">
        <div className="pm-label">{t('freeform.even')}</div>
        <div className="pm-buttons">
          {EVENINGS.map(({ part, label, tip }) => (
            <ToolButton key={part} label={label} tip={tip} disabled={report === null} run={() => even(part)} />
          ))}
        </div>
      </div>
      <div className="pm-buttons">
        <ToolButton
          label="freeform.addRows"
          tip="freeform.addRowsTip"
          disabled={finer === null}
          run={() => finer !== null && change(finer)}
        />
        <ToolButton label="freeform.nameMove" tip="freeform.nameMoveTip" disabled={net === null} run={name} />
      </div>
      <div className="pm-buttons">
        <CompareButton />
        <ToolButton
          label="freeform.removeShaping"
          tip="freeform.removeShapingTip"
          disabled={!isShaped(spec)}
          run={() => change(withoutShaping(spec))}
        />
      </div>
      <CheckField label="freeform.showNet" checked={tools.net} change={(shown) => set({ net: shown })} />
      <CheckField label="freeform.needles" checked={tools.needles} change={(needles) => set({ needles })} />
      {farthest !== null && (
        <ValueRow label="freeform.deviation" value={`${formatMeasures(locale, [farthest]).join('')} ${t('unit.mm')}`} />
      )}
    </Section>
  );
}

/**
 * The search for the net of the fewest control points, over the degrees as well as the spans, and what it found: within
 * the tolerance of the nets, or within one of its own where the spans are given by their numbers.
 */
function LightestNet({ spec, change }: Omit<SectionProps, 'failure'>) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const own = useUi((state) => state.freeform.tolerance);
  const tolerance = areFixed(spec.spans) ? own : spec.spans.tolerance;
  /** The largest distance of the net found last, none before one, `missing` where none lies within the tolerance. */
  const [found, setFound] = useState<number | 'missing' | null>(null);
  const [busy, setBusy] = useState(false);
  const seek = async () => {
    setBusy(true);
    const net = await app.actions.lightestFreeform(0, tolerance);
    setBusy(false);
    setFound(net?.deviation ?? 'missing');
    if (net !== null) {
      change({ ...spec, ...wireSize(net.space), direction: net.direction });
    }
  };
  return (
    <>
      {areFixed(spec.spans) && (
        <MeasureField
          label="freeform.tolerance"
          unit="length"
          range="positive"
          value={tolerance}
          change={(value) => ui.setState({ freeform: { ...ui.getState().freeform, tolerance: value } })}
        />
      )}
      <div className="pm-buttons">
        <ToolButton
          label="freeform.lightest"
          tip="freeform.lightestTip"
          disabled={busy || spec.faces.length !== 1 || !freeformComplete(spec)}
          run={() => void seek()}
        />
      </div>
      {found !== null && (
        <div className="pm-note">
          {found === 'missing'
            ? t('freeform.lightestMissing')
            : t('freeform.lightestFound', { n0: formatMeasures(locale, [found]).join('') })}
        </div>
      )}
    </>
  );
}

/** Properties of the rows of the spans. */
interface SpansRowsProps extends SectionProps {
  /** The nets the kernel reports; none before a report. */
  readonly nets: readonly FaceNet[];
}

/**
 * The rows of the spans: how they are given, then their numbers along U and V, or the tolerance with a note that a net
 * keeps its spans once it is shaped.
 */
function SpansRows({ spec, failure, change, nets }: SpansRowsProps) {
  const t = useTranslate();
  const { degree, spans } = spec;
  return (
    <>
      <ChoiceField
        label="freeform.spansBy"
        value={spansMethod(spec)}
        options={SPANS_METHODS}
        change={(chosen) => change(withSpansMethod(spec, chosen, nets))}
      />
      {areFixed(spans) ? (
        <SpansFields
          size={{ degree, spans }}
          failure={failure}
          change={(size) => change({ ...spec, ...wireSize(size) })}
        />
      ) : (
        <>
          <MeasureField
            label="freeform.tolerance"
            number={{ type: 'tolerance' }}
            unit="length"
            range="positive"
            value={spans.tolerance}
            change={(tolerance) => change({ ...spec, spans: { tolerance } })}
            invalid={failure !== null && TOLERANCE_FAILURES.has(failure)}
          />
          {(isShaped(spec) || spec.edits.length > 0) && <div className="pm-note">{t('freeform.spansKept')}</div>}
        </>
      )}
    </>
  );
}

/** What the kernel reports of the base net of a face: its spans, its control points and how far it lies from the face. */
function NetNote({ net, named }: { readonly net: FaceNet; readonly named: boolean }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  const text = t('freeform.netFound', {
    n0: net.spans[0],
    n1: net.spans[1],
    n2: net.counts[0],
    n3: net.counts[1],
    n4: formatMeasures(locale, [net.baseDeviation]).join(''),
  });
  return <div className="pm-note">{named ? t('freeform.netOf', { o0: nameLabel(net.face), text }) : text}</div>;
}

/**
 * What the kernel reports of a cut: the vertices whose jump of the curvature it starts from, and the angle the nets
 * meet at where the new edge is not smooth, with whether it is sharp. Hovering it emphasizes the new edge.
 */
function CutNote({ cut }: { readonly cut: Revived<FreeformCutView> }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const at = listText(locale, cut.vertices.map(nameLabel));
  return (
    <div
      className="pm-note"
      onPointerEnter={() => app.actions.setHover(cut.edge, true)}
      onPointerLeave={() => app.actions.setHover(null)}
    >
      {cut.angle === null
        ? t('freeform.cutSmooth', { text: at })
        : t(cut.sharp ? 'freeform.cutSharp' : 'freeform.cutTangent', { text: at, n0: formatNumber(locale, cut.angle) })}
    </div>
  );
}

/**
 * The rows of the splitting: whether a face is split where no single net follows its sides, and what the kernel
 * reports of it, per split face into how many it comes apart and per cut where.
 */
function SplitRows({ spec, change }: Omit<SectionProps, 'failure'>) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const report = useAppState(freeformReportOf);
  return (
    <>
      <CheckField label="freeform.split" checked={spec.split ?? false} change={(split) => change({ ...spec, split })} />
      {splitFaces(report?.cuts ?? []).map(({ face, cuts }) => (
        <Fragment key={face}>
          <div className="pm-note">{t('freeform.splitInto', { o0: nameLabel(face), n0: cuts.length + 1 })}</div>
          {cuts.map((cut) => (
            <CutNote key={cut.edge} cut={cut} />
          ))}
        </Fragment>
      ))}
    </>
  );
}

/**
 * The section of the net: the degree along U and V, the spans (see `SpansRows`), what the kernel reports of the net of
 * every face, the splitting (see `SplitRows`), how far a net may leave its face to run evenly, the lightest net, and how it lies on the face. What was
 * shaped by hand holds for the net as it lies, so that this stands until the shaping is removed.
 */
function NetRows({ spec, failure, change }: SectionProps) {
  const t = useTranslate();
  const nets = useAppState(freeformReportOf)?.faces ?? [];
  const face = nets.length === 1 ? nets[0] : undefined;
  const own = face?.own ?? null;
  const isOwn =
    own !== null &&
    areFixed(spec.spans) &&
    own.degree.join() === spec.degree.join() &&
    own.spans.join() === spec.spans.join();
  const edges = useAppState(freeformEdgesOf);
  // Without a net the direction is the one the edges give, for one chosen face.
  const turned =
    nets.length === 0 && spec.faces.length === 1
      ? turnedDirection(edges, null)
      : face === undefined
        ? null
        : turnedDirection(face.edges, face.direction);
  const setDegree = (axis: 0 | 1, value: number) => {
    const { degree, spans } = spec;
    change(
      areFixed(spans)
        ? { ...spec, ...wireSize(withDegree({ degree, spans }, axis, value)) }
        : { ...spec, degree: axis === 0 ? [value, degree[1]] : [degree[0], value] },
    );
  };
  return (
    <Section title="freeform.net" icon="freeform">
      <DegreeFields degree={spec.degree} failure={failure} change={setDegree} />
      <SpansRows spec={spec} failure={failure} change={change} nets={nets} />
      {nets.map((net) => (
        <NetNote key={net.face} net={net} named={nets.length > 1} />
      ))}
      <SplitRows spec={spec} change={change} />
      {own !== null && !isOwn && own.degree.every((degree) => degree <= MAX_SPLINE_DEGREE) && (
        <div className="pm-buttons">
          <ToolButton
            label="freeform.ownNet"
            tip="freeform.ownNetTip"
            run={() => change({ ...spec, ...wireSize(own) })}
          />
        </div>
      )}
      <MeasureField
        label="freeform.softness"
        number={{ type: 'softness' }}
        unit="length"
        range="nonNegative"
        value={spec.softness ?? 0}
        change={(softness) => change({ ...spec, softness })}
        invalid={failure === SOFTNESS_FAILURE}
      />
      <LightestNet spec={spec} change={change} />
      {isShaped(spec) ? (
        <div className="pm-note">{t('freeform.netFixed')}</div>
      ) : (
        <>
          <div className="pm-buttons">
            <ToolButton
              label="freeform.turn"
              tip="freeform.turnTip"
              disabled={turned === null}
              run={() => change({ ...spec, direction: turned })}
            />
          </div>
          <SelectionBox field={DIRECTION} spec={spec} change={change} />
          <SelectionBox field={CORNERS} spec={spec} change={change} />
        </>
      )}
    </Section>
  );
}

/** Properties of the row of an edge. */
interface EdgeRowProps {
  readonly spec: FreeformSpec;
  readonly edge: EdgeChoice;
  /** The edge on the net the kernel built; none where it built none. */
  readonly reported: EdgeView | null;
  /** The number of the edge on the page and in its tag, from 1. */
  readonly number: number;
  readonly change: (spec: FreeformSpec) => void;
}

/** The joint of an edge in full: its target, the tension and the fullness, and the rows that follow it. */
function JointRows({ spec, edge, change }: Omit<EdgeRowProps, 'number' | 'reported'>) {
  const { ui } = useUiContext();
  const k = conditionIndex(spec, edge.edge);
  const asked = k === null ? undefined : spec.edges[k];
  const condition = conditionOf(spec, edge);
  const set = (next: Parameters<typeof withEdge>[2]) => change(withEdge(spec, edge, next));
  const target = asked?.target;
  const begin = () => {
    const next = aligned(spec, edge.edge);
    ui.setState({ activeField: targetFieldId(conditionIndex(next, edge.edge) ?? 0) });
    change(next);
  };
  return (
    <div className="pm-selwrap">
      {edge.default === null &&
        (k !== null && asked !== undefined && isAligned(asked) ? (
          <SelectionBox field={targetField(k)} spec={spec} change={change} />
        ) : (
          <div className="pm-buttons">
            <ToolButton label="freeform.bringTo" tip="freeform.bringToTip" run={begin} />
          </div>
        ))}
      {target !== undefined && (
        <ChoiceField
          label="freeform.targetPart"
          value={target.part}
          options={TARGET_PARTS}
          change={(part) => set({ target: { ...target, part } })}
        />
      )}
      {condition !== 'free' && condition !== 'G0' && (
        <MeasureField
          label="freeform.tension"
          number={k === null ? undefined : { type: 'tension', condition: k }}
          unit="factor"
          range="positive"
          value={asked?.tension ?? NEUTRAL_TENSION}
          change={(tension) => set({ tension })}
        />
      )}
      {(condition === 'G2' || condition === 'G3') && (
        <MeasureField
          label="freeform.fullness"
          number={k === null ? undefined : { type: 'fullness', condition: k }}
          unit="factor"
          range="any"
          value={asked?.fullness ?? 0}
          change={(fullness) => set({ fullness })}
        />
      )}
      {condition !== 'free' && (
        <WholeNumberField
          label="freeform.blend"
          value={asked?.blend ?? 0}
          min={0}
          max={MAX_BLEND}
          change={(blend) => set({ blend })}
        />
      )}
    </div>
  );
}

/**
 * An edge of a chosen face by its number and its label, with the choice of its condition among those it may take (see
 * `conditionsOf`), what it misses of it on the net the kernel built, and a button that shows its joint in full.
 * Hovering the row emphasizes the edge, and with it its tag in the 3D view; the row is emphasized while the edge is
 * hovered, e.g. by its tag.
 */
function EdgeRow({ spec, edge, reported, number, change }: EdgeRowProps) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const open = useUi((state) => state.freeform.edge === edge.edge);
  const hovered = useAppState((state) => state.hover === edge.edge);
  const id = useId();
  const condition = conditionOf(spec, edge);
  const options = conditionsOf(edge);
  const missed = reported === null ? null : missText(locale, reported);
  const toggle = () => ui.setState({ freeform: { ...ui.getState().freeform, edge: open ? null : edge.edge } });
  return (
    <>
      <div
        className={`pm-row${hovered ? ' hover' : ''}`}
        onPointerEnter={() => app.actions.setHover(edge.edge, true)}
        onPointerLeave={() => app.actions.setHover(null)}
      >
        <label className="pm-label" htmlFor={id}>
          {t('freeform.edgeLabel', { n0: number, edge: nameLabel(edge.edge) })}
        </label>
        <span className="pm-field">
          <select
            id={id}
            className="pm-input"
            value={condition}
            onChange={(event) => {
              const chosen = options.find((option) => option === event.target.value);
              if (chosen !== undefined) {
                change(withCondition(spec, edge, chosen));
              }
            }}
          >
            {options.map((option) => (
              <option key={option} value={option}>
                {t(CONDITION_NAMES[option])}
              </option>
            ))}
          </select>
          <button
            type="button"
            className={`pm-toggle${open ? ' active' : ''}`}
            title={t('freeform.joint')}
            aria-label={t('freeform.joint')}
            aria-expanded={open}
            onClick={toggle}
          >
            {t('freeform.jointSymbol')}
          </button>
        </span>
      </div>
      {missed !== null && <div className="pm-note pm-warning">{missed}</div>}
      {open && <JointRows spec={spec} edge={edge} change={change} />}
    </>
  );
}

/**
 * The section of the edges: the open edges brought to edges of other sheets, and a row per edge of the chosen faces
 * once the kernel gives them. The rows stay where the kernel cannot build the nets, so that the user can take back what
 * it fails at; what an edge misses is only shown of nets it built.
 */
function EdgeRows({ spec, change }: Omit<SectionProps, 'failure'>) {
  const t = useTranslate();
  const { app } = useUiContext();
  const edges = useAppState(freeformEdgesOf);
  const report = useAppState(freeformReportOf);
  // The section leaves the page with the hovered edge of a row, which then leaves it without an event.
  useEffect(() => () => app.actions.setHover(null), [app]);
  const waiting = spec.edges.findIndex((asked) => isAligned(asked) && asked.target === undefined);
  return (
    <Section title="freeform.edges" icon="freeform">
      <SelectionBox field={ALIGN} spec={spec} change={change} />
      {waiting >= 0 && <SelectionBox field={targetField(waiting)} spec={spec} change={change} />}
      {edges.map((edge, k) => (
        <EdgeRow
          key={edge.edge}
          spec={spec}
          edge={edge}
          reported={reportedEdge(report, edge.edge)}
          number={k + 1}
          change={change}
        />
      ))}
      <div className="pm-note">{t('freeform.edgesHint')}</div>
    </Section>
  );
}

/** Properties of the rows of one entry. */
interface EntryRowsProps {
  readonly spec: FreeformSpec;
  /** The index of the entry. */
  readonly k: number;
  readonly entry: Entry;
  /** The share of its displacement the held edges leave, as the kernel reports it; none before a report. */
  readonly kept: number | null;
  readonly failure: string | null;
  readonly change: (spec: FreeformSpec) => void;
}

/**
 * The rows of one entry: the number of its control points with the button that removes it, its frame with the plane
 * of one, the three components of its offset, its falloff, its mirror plane, whether it acts, and the share of its
 * displacement the held edges leave.
 */
function EntryRows({ spec, k, entry, kept, failure, change }: EntryRowsProps) {
  const t = useTranslate();
  const { app } = useUiContext();
  const set = (next: Entry) => change(withEntry(spec, k, next));
  const remove = () => {
    // The expressions of the numbers of later entries follow them to their new indices.
    app.actions.removeNumbers('entry', k);
    change(withoutEntry(spec, k));
  };
  const frame = (type: FreeformFrame['type']) => {
    if (type !== entry.frame.type && type !== 'axes') {
      set({ ...entry, frame: type === 'plane' ? { type, plane: DEFAULT_PLANE_CHOICE } : { type } });
    }
  };
  return (
    <div className="pm-selwrap">
      <div className="pm-label">
        {t('freeform.entry', { n0: k + 1, n1: entry.points.length })}
        <button
          type="button"
          className="pm-x"
          title={t('freeform.deleteEntry')}
          aria-label={t('freeform.deleteEntry')}
          onClick={remove}
        >
          {t('pm.removeSymbol')}
        </button>
      </div>
      <ChoiceField
        label="freeform.along"
        value={entry.frame.type}
        options={entry.frame.type === 'axes' ? [...FRAMES, OWN_AXES] : FRAMES}
        change={frame}
      />
      {entry.frame.type === 'plane' && <SelectionBox field={framePlaneField(k)} spec={spec} change={change} />}
      {COMPONENT_AXES.map(({ c, axis }) => (
        <MeasureField
          key={axis}
          label={COMPONENT_LABELS[c]}
          number={{ type: 'moveOffset', entry: k, axis }}
          unit="length"
          range="any"
          value={entry.offset[c]}
          change={(value) => set(withComponent(entry, c, value))}
        />
      ))}
      <MeasureField
        label="freeform.radius"
        number={{ type: 'moveRadius', entry: k }}
        unit="factor"
        range="nonNegative"
        value={entry.radius}
        change={(radius) => set({ ...entry, radius })}
        invalid={failure === RADIUS_FAILURE}
      />
      <SelectionBox field={symmetricField(k)} spec={spec} change={change} />
      <CheckField label="freeform.enabled" checked={entry.enabled} change={(enabled) => set({ ...entry, enabled })} />
      {kept !== null && <KeptNote label="freeform.kept" kept={kept} />}
    </div>
  );
}

/** The share of the displacement of entry `k` the held edges leave, as the kernel reports it with the entry's face. */
function keptOf(report: FreeformReport | null, k: number): number | null {
  for (const face of report?.faces ?? []) {
    const entry = face.entries[k];
    if (entry != null) {
      return entry.kept;
    }
  }
  return null;
}

/** The section of the named moves: the rows of every entry. Without one the page has no such section. */
function EntryRowsSection({ spec, failure, change }: SectionProps) {
  const report = useAppState(freeformReportOf);
  if (spec.edits.length === 0) {
    return null;
  }
  return (
    <Section title="freeform.edits" icon="freeform">
      {spec.edits.map((entry, k) => (
        <EntryRows
          // The entries have no identity but their position, by which the kernel numbers them too.
          // oxlint-disable-next-line react/no-array-index-key
          key={k}
          spec={spec}
          k={k}
          entry={entry}
          kept={keptOf(report, k)}
          failure={failure}
          change={change}
        />
      ))}
    </Section>
  );
}

/** The note that the page shows the Freeform that shaped the faces before, with the button that makes a new one. */
function ReopenedNote({ spec }: Pick<SectionProps, 'spec'>) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const again = async () => {
    await app.actions.cancelFeature();
    openPage(app, ui, FREEFORM_FEATURE, newFreeform(spec.faces), null);
  };
  return (
    <>
      <div className="pm-note">{t('freeform.reopened')}</div>
      <div className="pm-buttons">
        <ToolButton label="freeform.newStep" tip="freeform.newStepTip" run={() => void again()} />
      </div>
    </>
  );
}

function FreeformPage({ spec, failure, change }: FeaturePageProps<'freeform'>) {
  const reopened = useUi((state) => state.freeform.reopened);
  return (
    <>
      <Section title="freeform.section" icon="freeform">
        {reopened && <ReopenedNote spec={spec} />}
        <SelectionBox field={FACES} spec={spec} change={change} />
      </Section>
      <ShapeSection spec={spec} change={change} />
      <NetRows spec={spec} failure={failure} change={change} />
      <EdgeRows spec={spec} change={change} />
      <EntryRowsSection spec={spec} failure={failure} change={change} />
    </>
  );
}

/**
 * The selection fields of a Freeform: its faces, the edges brought to others with the target of each condition, the edge
 * along which U runs, the corners, the plane drags are mirrored about, and per entry the plane of its frame where it has
 * one and its mirror plane.
 */
function freeformFields(spec: FreeformSpec): readonly SelectionField<'freeform'>[] {
  return [
    FACES,
    ALIGN,
    ...spec.edges.map((_, k) => targetField(k)),
    DIRECTION,
    CORNERS,
    SYMMETRIC,
    ...spec.edits.flatMap((entry, k) =>
      entry.frame.type === 'plane' ? [framePlaneField(k), symmetricField(k)] : [symmetricField(k)],
    ),
  ];
}

/** The faces a feature rebuilds: those of a Freeform. */
function rebuiltFaces(spec: Spec): readonly NameId[] {
  return spec.type === 'freeform' ? spec.faces : [];
}

/** A Freeform of the part with its parameters. */
interface ShapedBefore {
  readonly name: NameId;
  readonly spec: FreeformSpec;
}

/**
 * The Freeform in effect that rebuilt every one of `faces` last (see `lastReshaping`); none where one of them was
 * rebuilt last by another one or by none, and for no face.
 */
function shapedBefore(state: AppState, faces: readonly NameId[]): ShapedBefore | null {
  const [first, ...others] = faces.map((face) => lastReshaping(state, face, rebuiltFaces));
  return first?.spec.type === 'freeform' && others.every((other) => other?.name === first.name)
    ? { name: first.name, spec: first.spec }
    : null;
}

/**
 * The Freeform whose net Edit Net opens: the one feature selected if it is one, or the one that rebuilt every selected
 * face last; none for another selection.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * As `lastReshaping`, for every selected face.
 */
export function selectedFreeform(state: AppState): ShapedBefore | null {
  const feature = selectedFeature(state)?.feature;
  if (feature === undefined) {
    return shapedBefore(state, state.selection);
  }
  return feature.spec.type === 'freeform' ? { name: feature.name, spec: feature.spec } : null;
}

/**
 * Opens the page of a Freeform with `active` as the field that takes the picks, or none, so that a click on the face is
 * for its net.
 */
function openShaping(
  app: App,
  ui: StoreApi<UiState>,
  spec: FreeformSpec,
  target: NameId | null,
  active: string | null,
): void {
  openPage(app, ui, FREEFORM_FEATURE, spec, target);
  ui.setState((state) => ({
    activeField: active,
    freeform: { ...state.freeform, ...PAGE_FREEFORM_TOOLS, reopened: target !== null },
  }));
}

/** The Freeform feature in the registry, with the commands Freeform, Rebuild Face, Edit Net and Align. */
export const FREEFORM_FEATURE: FeatureModule<'freeform'> = {
  kind: 'freeform',
  icon: 'freeform',
  label: 'token.Freeform',
  numbers: freeformNumbers,
  fields: freeformFields,
  previewable: freeformComplete,
  // A Freeform changes faces once one is picked.
  previewModes: true,
  kernelDecides: false,
  focus: (spec) => spec.faces,
  complete: freeformComplete,
  Page: FreeformPage,
  reshapes: { faces: rebuiltFaces, menu: ['editNet'] },
  // The control points are dragged in the 3D view, from the kernel's report.
  measures: null,
  markers: (state, spec) => edgeTags(state, spec),
  manipulator: null,
  commands: [
    command({
      id: 'freeform',
      icon: 'freeform',
      label: 'token.Freeform',
      tip: 'tip.freeform',
      enabled: inModel,
      run({ app, ui, state }) {
        const faces = selectedFaces(state);
        const before = shapedBefore(state, faces);
        openShaping(
          app,
          ui,
          before?.spec ?? newFreeform(faces),
          before?.name ?? null,
          faces.length === 0 ? FACES.id : null,
        );
      },
    }),
    command({
      id: 'rebuildFace',
      icon: 'rebuildFace',
      label: 'freeform.rebuildFace',
      tip: 'tip.rebuildFace',
      enabled: inModel,
      run: ({ app, ui, state }) =>
        openPage(app, ui, FREEFORM_FEATURE, { ...newFreeform(selectedFaces(state)), split: true }, null),
    }),
    command({
      id: 'editNet',
      icon: 'edit',
      label: 'command.editNet',
      tip: 'tip.editNet',
      enabled: (context) => inModel(context) && selectedFreeform(context.state) !== null,
      run({ app, ui, state }) {
        const selected = selectedFreeform(state);
        if (selected !== null) {
          openPage(app, ui, FREEFORM_FEATURE, selected.spec, selected.name);
        }
      },
    }),
    command({
      id: 'alignSurface',
      icon: 'alignSurface',
      label: 'freeform.alignCommand',
      tip: 'tip.alignSurface',
      enabled: inModel,
      run({ app, ui, state }) {
        // The edge selected first is brought to the one selected second.
        const [edge, target] = selectedEdges(state);
        const face = edge === undefined ? null : openFaceOf(state, edge);
        if (edge === undefined || face === null) {
          openShaping(app, ui, newFreeform([]), null, ALIGN.id);
          return;
        }
        const begun = withAligned(newFreeform([]), edge, face);
        const spec =
          target === undefined
            ? begun
            : withEdge(begun, { edge, used: null }, { target: { edge: target, part: 'whole' } });
        openShaping(app, ui, spec, null, target === undefined ? targetFieldId(0) : null);
      },
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['freeform', 'rebuildFace', 'editNet', 'alignSurface'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
