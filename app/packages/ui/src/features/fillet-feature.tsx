// The fillet feature: sets of edges (or faces, whose edges are rounded) with one radius each, whether edges that
// continue a chosen edge tangentially are taken along, and what a round does where it overflows a sharp edge.
import type { FilletSet, Overflow, Revived } from '@purrametric/protocol';
import { inputView, type AppState, viewObjects } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { useTranslate, useUiContext } from '../context';
import { Icon } from '../icons';
import { CheckField, ChoiceField, type ChoiceOption, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  nameListField,
  openPage,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';

type FilletSpec = SpecOf<'fillet'>;
type RoundSet = Revived<FilletSet>;

/** The radius of a new set in millimetres: a small round that shows on a part of usual size. */
export const DEFAULT_FILLET_RADIUS = 1;

/** The overflow of a new fillet: by the convexity of the overflowed edge, as the kernel's default. */
export const DEFAULT_FILLET_OVERFLOW: Overflow = 'byConvexity';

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

/** The id of the selection field of a set. */
function setFieldId(index: number): string {
  return `set:${index}`;
}

/** The parameters with one set changed. */
function withSet(spec: FilletSpec, index: number, set: RoundSet): FilletSpec {
  return { ...spec, sets: spec.sets.map((existing, i) => (i === index ? set : existing)) };
}

/** The radii of a fillet, one per set. */
export const FILLET_MEASURES: FeatureMeasures<FilletSpec> = {
  unit: () => 'length',
  range: () => 'positive',
  value: (spec, parameter) => (parameter.type === 'radius' ? (spec.sets[parameter.set]?.radius ?? null) : null),
  withValue(spec, parameter, radius) {
    const set = parameter.type === 'radius' ? spec.sets[parameter.set] : undefined;
    return parameter.type === 'radius' && set ? withSet(spec, parameter.set, { ...set, radius }) : spec;
  },
};

/** The selection field of the set at an index. */
function setField(index: number): SelectionField<'fillet'> {
  return nameListField(
    { id: setFieldId(index), label: 'fillet.targets', hint: 'fillet.targetsHint', kinds: ['edge', 'face'] },
    (spec) => spec.sets[index]?.targets ?? [],
    (spec, targets) => {
      const set = spec.sets[index];
      return set ? withSet(spec, index, { ...set, targets }) : spec;
    },
  );
}

/** Whether every set has targets and a positive radius. */
function complete(spec: FilletSpec): boolean {
  return spec.sets.length > 0 && spec.sets.every((set) => set.targets.length > 0 && set.radius > 0);
}

/**
 * The parameters of a new fillet: one set with the default radius, taking tangent edges along and overflowing by
 * convexity, that rounds `on` if it is an edge (e.g. what a context menu was opened on), else the selected edges and faces.
 *
 * # Preconditions
 * None.
 */
export function newFillet(state: AppState, on: PickedObject | null = null): FilletSpec {
  const objects = viewObjects(inputView(state));
  const targets =
    on?.kind === 'edge'
      ? [on.name]
      : state.selection.filter((name) => {
          const kind = objects.get(name)?.kind;
          return kind === 'face' || kind === 'edge';
        });
  return {
    type: 'fillet',
    sets: [{ targets, radius: DEFAULT_FILLET_RADIUS }],
    propagate: true,
    overflow: DEFAULT_FILLET_OVERFLOW,
  };
}

function FilletPage({ spec, change, failure }: FeaturePageProps<'fillet'>) {
  const t = useTranslate();
  const { ui } = useUiContext();
  return (
    <>
      {spec.sets.map((set, index) => (
        // The sets have no identity but their position.
        // oxlint-disable-next-line react/no-array-index-key
        <Section key={index} title="fillet.set" icon="fillet">
          <SelectionBox field={setField(index)} spec={spec} change={change} />
          <MeasureField
            label="fillet.radius"
            unit="length"
            value={set.radius}
            change={(radius) => change(withSet(spec, index, { ...set, radius }))}
          />
          {spec.sets.length > 1 && (
            <div className="pm-buttons">
              <button
                className="pm-btn"
                onClick={() => {
                  ui.setState({ activeField: setFieldId(0) });
                  change({ ...spec, sets: spec.sets.filter((_, i) => i !== index) });
                }}
              >
                <Icon name="trash" />
                {t('fillet.removeSet')}
              </button>
            </div>
          )}
        </Section>
      ))}
      <Section title="fillet.options" icon="fillet">
        <div className="pm-buttons">
          <button
            className="pm-btn"
            onClick={() => {
              ui.setState({ activeField: setFieldId(spec.sets.length) });
              change({ ...spec, sets: [...spec.sets, { targets: [], radius: DEFAULT_FILLET_RADIUS }] });
            }}
          >
            {t('fillet.addSet')}
          </button>
        </div>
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

/** The fillet feature in the registry. */
export const FILLET_FEATURE: FeatureModule<'fillet'> = {
  kind: 'fillet',
  icon: 'fillet',
  label: 'token.Fillet',
  fields: (spec) => spec.sets.map((_, index) => setField(index)),
  previewable: complete,
  previewModes: true,
  complete,
  Page: FilletPage,
  measures: FILLET_MEASURES,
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
  toolbar: ['fillet'],
  treeMenu: [],
  // Placed on an edge only: a face offers a sketch on it, and its edges are rounded by picking it on the page.
  placement: {
    command: 'fillet',
    spec: (state, on) => (on.kind === 'edge' ? newFillet(state, on) : null),
  },
  open: null,
};
