// The fillet feature: sets of edges (or faces, whose edges are rounded) with one size each (a radius, or with the
// circle a chord width), or with courses of the size (and of the rho of a conic) between control places at vertices
// and inside edges, whether edges that continue a chosen edge tangentially are taken along, what a round does where it
// overflows a sharp edge, and the cross section of the rounds: the arc of the ball, a conic, or the
// curvature-continuous section with the distance of its springs from the edge that the kernel reports.
import type {
  ControlMarkerView,
  FeatureParameter,
  FilletControl,
  FilletCrossSection,
  FilletSet,
  FilletSizeKind,
  FilletTransition,
  NameId,
  Overflow,
  Revived,
  SpringView,
} from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';
import { useState } from 'react';

import { command, hasBody, inModel } from '../commands/command';
import { AddSetButton, newTargets, RemoveSetButton, setField as blendSetField, withSet } from './blend-sets';
import { useUi } from '../context';
import { formatNumber } from '../i18n/i18n';
import { displayValue } from './expression';
import { CheckField, ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox, SliderField } from './fields';
import {
  type FeatureMarker,
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameItems,
  openPage,
  type PickedObject,
  type SelectionField,
  type SpecOf,
  ON_FEATURES_TAB,
} from './feature-module';
import { useAppState, useTranslate, useUiContext } from '../context';

type FilletSpec = SpecOf<'fillet'>;
type RoundSet = Revived<FilletSet>;
type Control = Revived<FilletControl>;
type Marker = Revived<ControlMarkerView>;
type Springs = Revived<SpringView>;

/**
 * The fraction of the arc length of an edge at which a control place picked on it starts: its middle, as the kernel's
 * `DEFAULT_CONTROL_FRACTION`.
 */
export const DEFAULT_CONTROL_FRACTION = 0.5;

/** The transition of a new fillet: straight between control places, as the kernel's default. */
export const DEFAULT_FILLET_TRANSITION: FilletTransition = 'straight';

/** The kinds of fillet a user chooses from: a set without control places is constant. */
type FilletKind = 'constant' | 'variable';

const KIND_OPTIONS: readonly ChoiceOption<FilletKind>[] = [
  { value: 'constant', label: 'fillet.kind.constant' },
  { value: 'variable', label: 'fillet.kind.variable' },
];

const TRANSITION_OPTIONS: readonly ChoiceOption<FilletTransition>[] = [
  { value: 'straight', label: 'fillet.transition.straight' },
  { value: 'smooth', label: 'fillet.transition.smooth' },
];

/**
 * The name a control's place was picked as: its vertex, or the edge a place inside it lies on.
 *
 * # Preconditions
 * None.
 */
export function placeName(control: Control): NameId {
  return control.place.type === 'vertex' ? control.place.vertex : control.place.edge;
}

/**
 * The parameters with the controls of the set at `index` replaced by `controls`.
 *
 * # Preconditions
 * None; an index without a set changes nothing.
 */
function withControls(spec: FilletSpec, index: number, controls: readonly Control[]): FilletSpec {
  const set = spec.sets[index];
  return set ? withSet<RoundSet, FilletSpec>(spec, index, { ...set, controls }) : spec;
}

/**
 * The control a picked vertex or edge adds to the set `set`: at the vertex, or inside the edge at
 * `DEFAULT_CONTROL_FRACTION` from the vertex the kernel takes, each with the size of the set as its value.
 *
 * # Preconditions
 * None.
 */
export function newControl(set: RoundSet, kind: 'vertex' | 'edge', name: NameId): Control {
  const place: Control['place'] =
    kind === 'vertex'
      ? { type: 'vertex', vertex: name }
      : { type: 'along', edge: name, from: null, fraction: DEFAULT_CONTROL_FRACTION };
  return { place, size: set.size, rho: null };
}

/**
 * The control `control` with the vertex or the edge of its place renamed by `rename`.
 *
 * # Preconditions
 * None.
 */
function withPlaceRenamed(control: Control, rename: (name: NameId) => NameId): Control {
  const { place } = control;
  return {
    ...control,
    place:
      place.type === 'vertex' ? { ...place, vertex: rename(place.vertex) } : { ...place, edge: rename(place.edge) },
  };
}

/**
 * The control `control` with the vertex its place inside an edge is measured from renamed by `rename`; any other
 * control stays.
 *
 * # Preconditions
 * None.
 */
function withFromRenamed(control: Control, rename: (name: NameId) => NameId): Control {
  const { place } = control;
  return place.type === 'along' && place.from !== null
    ? { ...control, place: { ...place, from: rename(place.from) } }
    : control;
}

/**
 * The selection field of the control places of the set at `index`: a picked vertex adds a control there, a picked edge
 * one inside it; picking a place again removes its control.
 */
function controlsField(index: number): SelectionField<'fillet'> {
  const controls = (spec: FilletSpec) => spec.sets[index]?.controls ?? [];
  return {
    id: `controls:${index}`,
    label: 'fillet.controls',
    hint: 'fillet.variableHint',
    kinds: ['vertex', 'edge'],
    items: (spec) => nameItems(controls(spec).map(placeName)),
    pick(spec, hit) {
      const set = spec.sets[index];
      if (!set || (hit.kind !== 'vertex' && hit.kind !== 'edge')) {
        return null;
      }
      const present = set.controls.some((c) => placeName(c) === hit.name);
      return withControls(
        spec,
        index,
        present
          ? set.controls.filter((c) => placeName(c) !== hit.name)
          : [...set.controls, newControl(set, hit.kind, hit.name)],
      );
    },
    remove: (spec, item) =>
      item.kind === 'name'
        ? withControls(
            spec,
            index,
            controls(spec).filter((c) => placeName(c) !== item.name),
          )
        : spec,
    renamed: (spec, rename) =>
      withControls(
        spec,
        index,
        controls(spec).map((c) => withPlaceRenamed(c, rename)),
      ),
  };
}

/**
 * The vertices the places inside edges of the set at `index` are measured from. No box shows them and nothing is picked
 * into them; the field lists them so that the names a draft holds include them.
 */
function fromField(index: number): SelectionField<'fillet'> {
  const froms = (spec: FilletSpec) =>
    (spec.sets[index]?.controls ?? []).flatMap((c) =>
      c.place.type === 'along' && c.place.from !== null ? [c.place.from] : [],
    );
  return {
    id: `from:${index}`,
    label: 'fillet.control.from',
    hint: 'fillet.control.from',
    kinds: [],
    items: (spec) => nameItems(froms(spec)),
    pick: () => null,
    remove: (spec) => spec,
    renamed: (spec, rename) =>
      withControls(
        spec,
        index,
        (spec.sets[index]?.controls ?? []).map((c) => withFromRenamed(c, rename)),
      ),
  };
}

/** No control places: one array, so that a selector of the store gives the same while there are none. */
const NO_MARKERS: readonly Marker[] = [];

/** No springs: one array, so that a selector of the store gives the same while there are none. */
const NO_SPRINGS: readonly Springs[] = [];

/**
 * The control places of a fillet the kernel reported with the preview shown (or the one still in view while the next
 * is pending): every vertex of an edge with a course and every place inside an edge, with the size there and the rho
 * of a conic there.
 *
 * # Preconditions
 * None; without a page or a preview, none.
 */
export function controlMarkersOf(state: Pick<AppState, 'mode'>): readonly Marker[] {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  return answer?.status === 'shown' ? (answer.fillet?.controls ?? NO_MARKERS) : NO_MARKERS;
}

/**
 * Where the springs of a curvature-continuous fillet lie, set by set, as the kernel reported them with the preview
 * shown (or the one still in view while the next is pending): their distance from the middle of the set's first edge
 * and the angle between the faces there.
 *
 * # Preconditions
 * None; without a page or a preview, and for the other cross sections, none.
 */
export function springsOf(state: Pick<AppState, 'mode'>): readonly Springs[] {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  return answer?.status === 'shown' ? (answer.fillet?.springs ?? NO_SPRINGS) : NO_SPRINGS;
}

/**
 * The markers of the control places of a fillet: a knob where a control gives a value, a ring at a vertex of a run
 * without one, where a click adds a control with the radius the course takes there.
 *
 * # Preconditions
 * None.
 */
export function filletMarkers(state: Pick<AppState, 'mode'>, spec: FilletSpec): readonly FeatureMarker<FilletSpec>[] {
  return controlMarkersOf(state).map((marker, i) => {
    const set = spec.sets[marker.set];
    const vertex = marker.vertex;
    const added =
      marker.control === null && vertex !== null && set
        ? withControls(spec, marker.set, [
            ...set.controls,
            { ...newControl(set, 'vertex', vertex), size: marker.value },
          ])
        : spec;
    const at = marker.control !== null ? `c${marker.control}` : vertex !== null ? `v${vertex}` : `p${i}`;
    return {
      key: `${marker.set}-${at}`,
      position: marker.position,
      look: { kind: marker.control === null ? 'ring' : 'knob' },
      object: vertex,
      clicked: added,
    };
  });
}

/** The radius of a new set in millimetres: a small round that shows on a part of usual size. */
export const DEFAULT_FILLET_RADIUS = 1;

/** What the size of a new fillet measures: the radius, as the kernel's default. */
export const DEFAULT_FILLET_SIZE_KIND: FilletSizeKind = 'radius';

/** The overflow of a new fillet: by the convexity of the overflowed edge, as the kernel's default. */
export const DEFAULT_FILLET_OVERFLOW: Overflow = 'byConvexity';

/** The cross section of a new fillet: the arc of the rolling ball, as the kernel's default. */
export const DEFAULT_FILLET_CROSS_SECTION: FilletCrossSection = { type: 'circular' };

/** The place of the shoulder of a conic chosen anew: the parabola, halfway between the chord and the corner. */
export const DEFAULT_CONIC_RHO = 0.5;

/**
 * The step of the slider of the place of the shoulder of a conic, and its distance from both ends, which the open range
 * (0, 1) excludes: a hundredth, finer than the shapes a user tells apart.
 */
const CONIC_RHO_STEP = 0.01;

/**
 * The share of the turn of a curvature-continuous section chosen anew that its transitions take: half, as the kernel's
 * `DEFAULT_CURVATURE_SHAPE`.
 */
export const DEFAULT_CURVATURE_SHAPE = 0.5;

/** The least share of the turn the transitions of a curvature-continuous section take, as the kernel's range. */
export const CURVATURE_SHAPE_MIN = 0.1;

/** The largest share of the turn the transitions of a curvature-continuous section take, as the kernel's range. */
export const CURVATURE_SHAPE_MAX = 1;

/** The step of the slider of the shape of a curvature-continuous section: a hundredth, as fine as that of a conic. */
const CURVATURE_SHAPE_STEP = 0.01;

/** The kinds of cross section a user chooses from. */
type CrossSectionKind = FilletCrossSection['type'];

const CROSS_SECTION_OPTIONS: readonly ChoiceOption<CrossSectionKind>[] = [
  { value: 'circular', label: 'fillet.crossSection.circular' },
  { value: 'conic', label: 'fillet.crossSection.conic' },
  { value: 'curvature', label: 'fillet.crossSection.curvature' },
];

const SIZE_KIND_OPTIONS: readonly ChoiceOption<FilletSizeKind>[] = [
  { value: 'radius', label: 'fillet.size.radius' },
  { value: 'chordWidth', label: 'fillet.size.chordWidth' },
];

/**
 * The cross section of the kind `kind`: the circle, a conic that keeps the place of the shoulder of `current` if it is
 * one and starts at the parabola otherwise, or a curvature-continuous section that keeps the shape and G3 of `current`
 * if it is one and starts at `DEFAULT_CURVATURE_SHAPE` without G3 otherwise.
 *
 * # Preconditions
 * None.
 */
export function crossSectionOfKind(kind: CrossSectionKind, current: FilletCrossSection): FilletCrossSection {
  switch (kind) {
    case 'circular':
      return { type: 'circular' };
    case 'conic':
      return current.type === 'conic' ? current : { type: 'conic', rho: DEFAULT_CONIC_RHO };
    case 'curvature':
      return current.type === 'curvature' ? current : { type: 'curvature', shape: DEFAULT_CURVATURE_SHAPE, g3: false };
  }
}

/**
 * The parameters with the cross section of the kind `kind` ([`crossSectionOfKind`]): a chord width is offered with the
 * circle alone, so another cross section measures its sizes by the radius.
 *
 * # Preconditions
 * None.
 */
export function withCrossSectionKind(spec: FilletSpec, kind: CrossSectionKind): FilletSpec {
  const crossSection = crossSectionOfKind(kind, spec.crossSection);
  return { ...spec, crossSection, sizeKind: crossSection.type === 'circular' ? spec.sizeKind : 'radius' };
}

/**
 * The text of where the springs of a set lie: their distance from the edge in millimetres and the angle between the
 * faces there in degrees, for `fillet.springDistance`.
 *
 * # Preconditions
 * None.
 */
function springsText(springs: Springs, locale: Parameters<typeof formatNumber>[0], t: ReturnType<typeof useTranslate>) {
  return t('fillet.springDistance', {
    d: `${formatNumber(locale, springs.distance)} ${t('unit.mm')}`,
    a: `${formatNumber(locale, displayValue('angle', springs.angle))}${t('unit.deg')}`,
  });
}

/** The code of the error of a fillet that cannot keep an overflowed edge. */
const OVERFLOW_FAILURE = 'Operation.Blend.Overflow';

/**
 * Whether the choice of the overflow is why the fillet failed: it keeps the edges, and the kernel reports an edge it
 * cannot keep. Another choice builds the fillet there, which is what the marked field tells the user.
 *
 * # Preconditions
 * None.
 */
export function overflowAtFault(spec: SpecOf<'fillet'>, failure: string | null): boolean {
  return spec.overflow === 'keepEdge' && failure === OVERFLOW_FAILURE;
}

const OVERFLOW_OPTIONS: readonly ChoiceOption<Overflow>[] = [
  { value: 'byConvexity', label: 'fillet.overflow.byConvexity' },
  { value: 'keepEdge', label: 'fillet.overflow.keepEdge' },
  { value: 'keepSurface', label: 'fillet.overflow.keepSurface' },
];

/**
 * The numbers of a fillet: the size of every set, and of every control its size, its rho and the fraction of a place
 * inside an edge; the shape of a conic or of a curvature-continuous cross section.
 */
export const FILLET_MEASURES: FeatureMeasures<FilletSpec> = {
  unit: (parameter) =>
    parameter.type === 'controlRho' ||
    parameter.type === 'controlFraction' ||
    parameter.type === 'conicShape' ||
    parameter.type === 'curvatureShape'
      ? 'percent'
      : 'length',
  // A control place at 0 lies inside a ring edge, at the start of its range; on an edge with a vertex the kernel
  // refuses it, and the page shows that.
  range: (parameter) =>
    parameter.type === 'controlSize'
      ? 'nonNegative'
      : parameter.type === 'controlFraction'
        ? 'shareBelowWhole'
        : parameter.type === 'controlRho' || parameter.type === 'conicShape' || parameter.type === 'curvatureShape'
          ? 'fraction'
          : 'positive',
  value(spec, parameter) {
    switch (parameter.type) {
      case 'size':
        return spec.sets[parameter.set]?.size ?? null;
      case 'controlSize':
        return spec.sets[parameter.set]?.controls[parameter.control]?.size ?? null;
      case 'controlRho':
        return spec.sets[parameter.set]?.controls[parameter.control]?.rho ?? null;
      case 'controlFraction': {
        const place = spec.sets[parameter.set]?.controls[parameter.control]?.place;
        return place?.type === 'along' ? place.fraction : null;
      }
      case 'extent':
      case 'first':
      case 'second':
      case 'chamferFirst':
      case 'chamferSecond':
      case 'chamferAngle':
      case 'distance':
      case 'angle':
      case 'twist':
      case 'holeDiameter':
      case 'holeDepth':
      case 'headDiameter':
      case 'headDepth':
      case 'endOffset':
      case 'startOffset':
      case 'draft':
      case 'secondDraft':
      case 'conicShape':
      case 'curvatureShape':
      case 'headAngle':
      case 'tipAngle':
      case 'threadDiameter':
      case 'threadPitch':
      case 'threadDepth':
      case 'engagement':
      case 'pitch':
      case 'height':
      case 'revolutions':
      case 'taper':
      case 'startAngle':
      case 'spacing':
      case 'count':
      case 'increment':
      case 'upToOffset':
      case 'modifiedPlace':
      case 'thickness':
      case 'secondThickness':
      case 'strength':
      case 'vector':
      case 'factor':
      case 'share':
      case 'degree':
      case 'controlPoints':
      case 'tolerance':
      case 'moveOffset':
      case 'moveWeight':
      case 'width':
      case 'moveRadius':
      case 'softness':
      case 'tension':
      case 'fullness':
        return null;
    }
  },
  withValue(spec, parameter, value) {
    if (parameter.type === 'size') {
      const set = spec.sets[parameter.set];
      return set ? withSet<RoundSet, FilletSpec>(spec, parameter.set, { ...set, size: value }) : spec;
    }
    if (parameter.type !== 'controlSize' && parameter.type !== 'controlRho' && parameter.type !== 'controlFraction') {
      return spec;
    }
    const controls = spec.sets[parameter.set]?.controls ?? [];
    return withControls(
      spec,
      parameter.set,
      controls.map((c, i) => (i === parameter.control ? withControlValue(c, parameter.type, value) : c)),
    );
  },
};

/**
 * The control `control` with its size, its rho or the fraction of its place set to `value`; a place at a vertex has no
 * fraction and stays.
 *
 * # Preconditions
 * None.
 */
export function withControlValue(
  control: Control,
  kind: 'controlSize' | 'controlRho' | 'controlFraction',
  value: number,
): Control {
  switch (kind) {
    case 'controlSize':
      return { ...control, size: value };
    case 'controlRho':
      return { ...control, rho: value };
    case 'controlFraction':
      return control.place.type === 'along' ? { ...control, place: { ...control.place, fraction: value } } : control;
  }
}

/** The selection field of the set at an index. */
function setField(index: number): SelectionField<'fillet'> {
  return blendSetField<RoundSet, FilletSpec>(index, { label: 'fillet.targets', hint: 'fillet.targetsHint' });
}

/**
 * Whether the cross section `section` has its shape in its range: a conic its shoulder strictly between 0 and 1, a
 * curvature-continuous section its shape from `CURVATURE_SHAPE_MIN` to `CURVATURE_SHAPE_MAX`.
 *
 * # Preconditions
 * None.
 */
export function shaped(section: FilletCrossSection): boolean {
  switch (section.type) {
    case 'circular':
      return true;
    case 'conic':
      return section.rho > 0 && section.rho < 1;
    case 'curvature':
      return section.shape >= CURVATURE_SHAPE_MIN && section.shape <= CURVATURE_SHAPE_MAX;
  }
}

/**
 * Whether every set has targets and a positive size, every control a value, and the cross section its shape in its
 * range.
 */
function complete(spec: FilletSpec): boolean {
  return (
    shaped(spec.crossSection) &&
    spec.sets.length > 0 &&
    spec.sets.every(
      (set) => set.targets.length > 0 && set.size > 0 && set.controls.every((c) => c.size !== null || c.rho !== null),
    )
  );
}

/**
 * The parameters of a new fillet: one set with the default radius, measured as the radius, taking tangent edges along
 * and overflowing by convexity, that rounds `on` if it is an edge (e.g. what a context menu was opened on), else the
 * selected edges and faces.
 *
 * # Preconditions
 * None.
 */
export function newFillet(state: AppState, on: PickedObject | null = null): FilletSpec {
  return {
    type: 'fillet',
    sets: [{ targets: newTargets(state, on), size: DEFAULT_FILLET_RADIUS, controls: [] }],
    sizeKind: DEFAULT_FILLET_SIZE_KIND,
    propagate: true,
    propagatesOver: 'bodyAsRounded',
    overflow: DEFAULT_FILLET_OVERFLOW,
    crossSection: DEFAULT_FILLET_CROSS_SECTION,
    transition: DEFAULT_FILLET_TRANSITION,
  };
}

/** Properties of the list of the control places of a set. */
interface ControlListProps {
  readonly spec: FilletSpec;
  readonly index: number;
  readonly change: (spec: FilletSpec) => void;
  /** The control places of the set the kernel reported, with the size and the rho of a conic at each. */
  readonly markers: readonly Marker[];
}

/**
 * The control places of a set: a row per control in the order of the set, then one per vertex of the set's runs
 * without a control, each with the size there (empty where the course has no control, showing the value it takes;
 * a value typed at a vertex without a control adds one), the rho of a conic (likewise), the fraction of a place inside
 * an edge, and a button that removes a control. An empty field shows in its place the value the kernel reported
 * there, or before a report the value of a run without controls: the size of the set, the rho of the section.
 */
function ControlList({ spec, index, change, markers }: ControlListProps) {
  const t = useTranslate();
  const { app } = useUiContext();
  const set = spec.sets[index];
  if (!set) {
    return null;
  }
  const section = spec.crossSection;
  const sizeLabel = spec.sizeKind === 'radius' ? 'fillet.radius' : 'fillet.chordWidth';
  const reported = (i: number) => markers.find((m) => m.control === i);
  const shownSize = (i: number) => reported(i)?.value ?? set.size;
  const shownRho = (i: number, rho: number) => reported(i)?.rho ?? rho;
  const replace = (i: number, control: Control) =>
    change(
      withControls(
        spec,
        index,
        set.controls.map((c, j) => (j === i ? control : c)),
      ),
    );
  // The vertices of the runs without a control: a value typed there adds one.
  const free = markers.filter((m) => m.control === null && m.vertex !== null);
  let vertices = 0;
  let along = 0;
  const label = (vertex: boolean) =>
    vertex ? t('fillet.control.vertex', { n: ++vertices }) : t('fillet.control.along', { n: ++along });
  return (
    <>
      {set.controls.map((control, i) => (
        // The controls have no identity but their position.
        // oxlint-disable-next-line react/no-array-index-key
        <div key={i}>
          <div className="pm-row">
            <span className="pm-label">{label(control.place.type === 'vertex')}</span>
            <button
              className="pm-x"
              title={t('fillet.removeControl')}
              aria-label={t('fillet.removeControl')}
              onClick={() => {
                // The expressions of the control go with it, and those of the later ones follow them.
                app.actions.removeNumbers('control', i, { set: index });
                change(
                  withControls(
                    spec,
                    index,
                    set.controls.filter((_, j) => j !== i),
                  ),
                );
              }}
            >
              {t('pm.removeSymbol')}
            </button>
          </div>
          <MeasureField
            label={sizeLabel}
            number={{ type: 'controlSize', set: index, control: i }}
            unit="length"
            range="nonNegative"
            value={control.size}
            change={(size) => replace(i, { ...control, size })}
            absent={{ shown: shownSize(i), clear: () => replace(i, { ...control, size: null }) }}
          />
          {section.type === 'conic' && (
            <MeasureField
              label="fillet.control.rho"
              number={{ type: 'controlRho', set: index, control: i }}
              unit="percent"
              range="fraction"
              value={control.rho}
              change={(rho) => replace(i, { ...control, rho })}
              absent={{ shown: shownRho(i, section.rho), clear: () => replace(i, { ...control, rho: null }) }}
            />
          )}
          {control.place.type === 'along' && (
            <MeasureField
              label="fillet.control.fraction"
              number={{ type: 'controlFraction', set: index, control: i }}
              unit="percent"
              range={FILLET_MEASURES.range({ type: 'controlFraction', set: index, control: i })}
              value={control.place.fraction}
              change={(fraction) => replace(i, withControlValue(control, 'controlFraction', fraction))}
            />
          )}
        </div>
      ))}
      {free.map((marker) => {
        const vertex = marker.vertex;
        return (
          vertex !== null && (
            <div key={`v${vertex}`}>
              <div className="pm-row">
                <span className="pm-label">{label(true)}</span>
              </div>
              <MeasureField
                label={sizeLabel}
                // The number of the control a value typed here adds, after those of the set.
                number={{ type: 'controlSize', set: index, control: set.controls.length }}
                unit="length"
                range="nonNegative"
                value={null}
                change={(size) =>
                  change(withControls(spec, index, [...set.controls, { ...newControl(set, 'vertex', vertex), size }]))
                }
                absent={{ shown: marker.value, clear: () => undefined }}
              />
            </div>
          )
        );
      })}
    </>
  );
}

function FilletPage({ spec, change, failure }: FeaturePageProps<'fillet'>) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const markers = useAppState(controlMarkersOf);
  const springs = useAppState(springsOf);
  const section = spec.crossSection;
  const sizeLabel = spec.sizeKind === 'radius' ? 'fillet.radius' : 'fillet.chordWidth';
  // "Variable" shows the controls; it changes nothing until a control is added. A fillet with controls is variable.
  const [chosen, setChosen] = useState<FilletKind>('constant');
  const shownKind: FilletKind = spec.sets.some((set) => set.controls.length > 0) ? 'variable' : chosen;
  return (
    <>
      <Section title="fillet.kind" icon="fillet">
        <ChoiceField
          label="fillet.kind"
          value={shownKind}
          options={KIND_OPTIONS}
          change={(next) => {
            setChosen(next);
            // A constant fillet has no controls.
            if (next === 'constant') {
              change({ ...spec, sets: spec.sets.map((set) => ({ ...set, controls: [] })) });
            }
          }}
        />
        {shownKind === 'variable' && (
          <ChoiceField
            label="fillet.transition"
            value={spec.transition}
            options={TRANSITION_OPTIONS}
            change={(transition) => change({ ...spec, transition })}
          />
        )}
      </Section>
      {spec.sets.map((set, index) => (
        // The sets have no identity but their position.
        // oxlint-disable-next-line react/no-array-index-key
        <Section key={index} title="fillet.set" icon="fillet">
          <SelectionBox field={setField(index)} spec={spec} change={change} />
          <MeasureField
            label={sizeLabel}
            number={{ type: 'size', set: index }}
            unit="length"
            value={set.size}
            change={(size) => change(withSet<RoundSet, FilletSpec>(spec, index, { ...set, size }))}
          />
          {springs
            .filter((s) => s.set === index)
            .map((s) => (
              <div key={`springs${s.set}`} className="pm-note">
                {springsText(s, locale, t)}
              </div>
            ))}
          {shownKind === 'variable' && (
            <>
              <SelectionBox field={controlsField(index)} spec={spec} change={change} />
              <ControlList spec={spec} index={index} change={change} markers={markers.filter((m) => m.set === index)} />
            </>
          )}
          {spec.sets.length > 1 && (
            <RemoveSetButton
              label="fillet.removeSet"
              index={index}
              remove={() => change({ ...spec, sets: spec.sets.filter((_, i) => i !== index) })}
            />
          )}
        </Section>
      ))}
      <Section title="fillet.options" icon="fillet">
        <AddSetButton
          label="fillet.addSet"
          index={spec.sets.length}
          add={() =>
            change({ ...spec, sets: [...spec.sets, { targets: [], size: DEFAULT_FILLET_RADIUS, controls: [] }] })
          }
        />
        <CheckField
          label="fillet.propagate"
          checked={spec.propagate}
          change={(propagate) => change({ ...spec, propagate })}
        />
        <ChoiceField
          label="fillet.overflow"
          value={spec.overflow}
          options={overflowOptions(spec.overflow)}
          invalid={overflowAtFault(spec, failure)}
          change={(overflow) => change({ ...spec, overflow })}
        />
        <ChoiceField
          label="fillet.crossSection"
          value={section.type}
          options={CROSS_SECTION_OPTIONS}
          change={(kind) => change(withCrossSectionKind(spec, kind))}
        />
        {section.type === 'circular' && (
          <>
            <ChoiceField
              label="fillet.size"
              value={spec.sizeKind}
              options={SIZE_KIND_OPTIONS}
              change={(sizeKind) => change({ ...spec, sizeKind })}
            />
            {spec.sizeKind === 'chordWidth' && <div className="pm-note">{t('fillet.chordHint')}</div>}
          </>
        )}
        {section.type === 'conic' && (
          <SliderField
            label="fillet.rho"
            value={section.rho}
            min={CONIC_RHO_STEP}
            max={1 - CONIC_RHO_STEP}
            step={CONIC_RHO_STEP}
            shown={formatNumber(locale, section.rho)}
            change={(rho) => change({ ...spec, crossSection: { type: 'conic', rho } })}
          />
        )}
        {section.type === 'curvature' && (
          <>
            <SliderField
              label="fillet.shape"
              value={section.shape}
              min={CURVATURE_SHAPE_MIN}
              max={CURVATURE_SHAPE_MAX}
              step={CURVATURE_SHAPE_STEP}
              shown={formatNumber(locale, section.shape)}
              change={(shape) => change({ ...spec, crossSection: { ...section, shape } })}
            />
            <CheckField
              label="fillet.g3"
              checked={section.g3}
              change={(g3) => change({ ...spec, crossSection: { ...section, g3 } })}
            />
            <div className="pm-note">{t('fillet.curvatureHint')}</div>
          </>
        )}
      </Section>
    </>
  );
}

/**
 * The options of the overflow of a fillet with the choice `overflow`: the three a user chooses from, and on a translated
 * part the one it holds, which is shown and not offered otherwise.
 *
 * # Preconditions
 * None.
 */
export function overflowOptions(overflow: Overflow): readonly ChoiceOption<Overflow>[] {
  return overflow === 'keepEdgeOrFallback'
    ? [...OVERFLOW_OPTIONS, { value: overflow, label: 'fillet.overflow.keepEdgeOrFallback' }]
    : OVERFLOW_OPTIONS;
}

/**
 * The numbers of a fillet, as the kernel lists them: the size of each set; of each control the size and the rho of a
 * conic where it has them, and the place of one inside an edge; the shape of a conic or a curvature-continuous cross
 * section.
 */
export function filletNumbers(spec: FilletSpec): readonly Revived<FeatureParameter>[] {
  const conic = spec.crossSection.type === 'conic';
  const controls = spec.sets.flatMap((set, index) => set.controls.map((control, i) => ({ control, set: index, i })));
  return [
    ...spec.sets.map((_, set) => ({ type: 'size', set }) as const),
    ...controls.flatMap(({ control, set, i }) =>
      control.size === null ? [] : [{ type: 'controlSize', set, control: i } as const],
    ),
    ...controls.flatMap(({ control, set, i }) =>
      control.rho === null || !conic ? [] : [{ type: 'controlRho', set, control: i } as const],
    ),
    ...controls.flatMap(({ control, set, i }) =>
      control.place.type === 'along' ? [{ type: 'controlFraction', set, control: i } as const] : [],
    ),
    ...(conic ? [{ type: 'conicShape' } as const] : []),
    ...(spec.crossSection.type === 'curvature' ? [{ type: 'curvatureShape' } as const] : []),
  ];
}

/** The fillet feature in the registry. */
export const FILLET_FEATURE: FeatureModule<'fillet'> = {
  kind: 'fillet',
  icon: 'fillet',
  label: 'token.Fillet',
  numbers: filletNumbers,
  fields: (spec) => spec.sets.flatMap((_, index) => [setField(index), controlsField(index), fromField(index)]),
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: FilletPage,
  measures: FILLET_MEASURES,
  markers: filletMarkers,
  manipulator: null,
  commands: [
    command({
      id: 'fillet',
      icon: 'fillet',
      label: 'token.Fillet',
      tip: 'tip.fillet',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, FILLET_FEATURE, newFillet(state, uiState.menu?.target ?? null), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['fillet'],
  group: 'modify',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  // Placed on an edge only: a face offers a sketch on it, and its edges are rounded by picking it on the page.
  placement: {
    command: 'fillet',
    spec: (state, on) => (on.kind === 'edge' ? newFillet(state, on) : null),
  },
  open: null,
};
