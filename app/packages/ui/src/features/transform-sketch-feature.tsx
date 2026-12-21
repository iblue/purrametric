// Transform Sketch: a feature in the tree after a sketch that moves the sketch itself, or makes a copy of it that is a
// sketch of its own, or a linked copy that shows its geometry wherever it lies; each placed by a turn about an origin
// and a shift, which the handles of the 3D view change as the fields of the page do. The page chooses the sketch, the
// Result (each with a sentence that says what it makes), where a copy lies before the motion, the origin and the axes
// of the motion, and the motion; what a copy cannot take over of its source it lists, and OK waits until the user
// confirmed it (see `UiState.pageConfirmation`). A double click opens the page; Edit sketch opens a copy in the
// sketcher. Copy puts a sketch on the clipboard; Paste opens the page of a new copy of it to drag into place.
import type { CopyLossView, FeatureView, NameId, Revived } from '@purrametric/protocol';
import { type AppState, liesInSpace, liesOnFaces } from '@purrametric/store';
import { useEffect, useState } from 'react';

import { command, ctrl, inModel } from '../commands/command';
import { useAppState, useNameLabel, useNameText, useTranslate, useUi, useUiContext } from '../context';
import { type Locale, type MessageKey, pluralKey, type PluralKey } from '../i18n/i18n';
import type { IconName } from '../icons';
import type { UiState } from '../ui-store';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  type CodeOption,
  IconChoiceField,
  SelectionBox,
  Section,
} from './fields';
import {
  type FeatureManipulator,
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  ON_BOTH_TABS,
  openPage,
  type PickedObject,
  type SpecField,
  type SpecOf,
} from './feature-module';
import { pickedSketch, selectedOf, showsSketch, sketchFeature } from './hiding';
import {
  chosenPlane,
  DEFAULT_PLANE_CHOICE,
  optionalPointChoiceField,
  planeChoiceField,
  POINT_KINDS,
} from './plane-choice';
import { facesField, NO_FACES } from './surface-sketch-feature';
import { TURN_AND_SHIFT_NUMBERS, type TurnAndShift, TurnAndShiftFields, turnAndShiftHandles } from './turn-and-shift';

type TransformSketchSpec = SpecOf<'transformSketch'>;

/** What a Transform Sketch makes of its sketch: the sketch moved itself, a copy, or a linked copy. */
type SketchResult = TransformSketchSpec['result'];

/** Where a copy lies before the motion, by kind: where its source lies, on a plane or a Face, on Faces, in space. */
type PlacementKind = TransformSketchSpec['placement']['type'];

/** A feature of the part. */
type Feature = Revived<FeatureView>;

/** The motion that moves nothing: what a new Transform Sketch has. */
export const NEUTRAL_SKETCH_MOTION: TurnAndShift = { shift: [0, 0, 0], axis: 'z', angle: 0 };

/** The codes of the errors of the numbers of the motion. */
const NUMBER_FAILURES: ReadonlySet<string> = new Set(['Parameter.MotionUndetermined']);

/** Whether the result of `spec` lies on Faces, which place it: on Faces, or where a sketch on Faces lies. */
function resultOnFaces(features: readonly Feature[], spec: TransformSketchSpec): boolean {
  return spec.placement.type === 'faces' || (spec.placement.type === 'source' && liesOnFaces(features, spec.source));
}

/** Where a sketch lies before the motion. */
type Placement = TransformSketchSpec['placement'];

/** Where the source lies. */
const AT_SOURCE: Placement = { type: 'source' };

/**
 * Where a new copy of `source` lies: in the plane its source lies in, if that is a base plane or a construction plane,
 * or in space as its source, so that the copy needs nothing of its source and outlives it. Where the source lies for
 * any other: a Face may have changed since the source was drawn on it, and a moved source lies on no plane the part
 * has.
 *
 * # Cost
 * O(features).
 */
function ownPlacement(features: readonly Feature[], source: NameId): Placement {
  const moved = features.some(
    ({ spec, suppressed }) =>
      spec.type === 'transformSketch' && spec.source === source && spec.result === 'move' && !suppressed,
  );
  const spec = features.find((feature) => feature.name === source)?.spec;
  if (moved) {
    return AT_SOURCE;
  }
  if (spec?.type === 'spatialSketch') {
    return { type: 'space' };
  }
  if (spec?.type !== 'sketch') {
    return AT_SOURCE;
  }
  const { placement, flip } = spec;
  const lasting =
    placement.type === 'base' ||
    features.some((feature) => feature.name === placement.reference && feature.spec.type === 'plane');
  return lasting ? { type: 'plane', placement, flip } : AT_SOURCE;
}

/**
 * Where a new result lies: a copy where it needs nothing of its source (see `ownPlacement`), a move and a linked copy
 * where their source lies.
 */
function startingPlacement(features: readonly Feature[], source: NameId, result: SketchResult): Placement {
  return result === 'copy' ? ownPlacement(features, source) : AT_SOURCE;
}

/** Whether two placements are the same; Faces are compared with none, as no new result starts on Faces of its own. */
function samePlacement(a: Placement, b: Placement): boolean {
  if (a.type === 'plane' && b.type === 'plane') {
    const [p, q] = [a.placement, b.placement];
    const same =
      p.type === 'base' ? q.type === 'base' && p.plane === q.plane : q.type === 'on' && p.reference === q.reference;
    return same && a.flip === b.flip;
  }
  return a.type === b.type && a.type !== 'faces';
}

/**
 * The parameters with another sketch or another result: a result that lies where it started (see `startingPlacement`)
 * lies where the new one starts, and a placement the user chose stays; a move lies where its source lies.
 */
function remade(
  features: readonly Feature[],
  spec: TransformSketchSpec,
  to: Partial<Pick<TransformSketchSpec, 'source' | 'result'>>,
): TransformSketchSpec {
  const next = { ...spec, ...to };
  const untouched = samePlacement(spec.placement, startingPlacement(features, spec.source, spec.result));
  return next.result === 'move' || untouched
    ? { ...next, placement: startingPlacement(features, next.source, next.result) }
    : next;
}

/** The field of the sketch transformed: one sketch, replaced by a pick of another. */
const SOURCE: SpecField<TransformSketchSpec> = {
  id: 'source',
  label: 'transformSketch.source',
  hint: 'transformSketch.sourceHint',
  kinds: ['sketchCurve', 'region'],
  items: (spec) => [{ kind: 'name', name: spec.source }],
  pick(spec, hit, state) {
    const source = pickedSketch(hit, state);
    return source === null ? null : remade(state.part?.features ?? [], spec, { source });
  },
  // A Transform Sketch always has a sketch: removing it changes nothing.
  remove: (spec) => spec,
  renamed: (spec, rename) => ({ ...spec, source: rename(spec.source) }),
};

/** The field of the plane or Face of a copy on one. */
const PLANE = planeChoiceField<TransformSketchSpec>(
  { id: 'plane', label: 'sketch.placement' },
  (spec) => (spec.placement.type === 'plane' ? spec.placement.placement : DEFAULT_PLANE_CHOICE),
  (spec, placement) =>
    spec.placement.type === 'plane' ? { ...spec, placement: { ...spec.placement, placement } } : spec,
);

/** The field of the Faces of a copy on Faces, with its origin where the first was picked (see `facesField`). */
const FACES = facesField<TransformSketchSpec>(
  'faces',
  (spec) => (spec.placement.type === 'faces' ? spec.placement : NO_FACES),
  (spec, laid) => ({ ...spec, placement: { type: 'faces', faces: laid.faces, origin: laid.origin } }),
);

/** The field of the origin of the motion: a point, or none for the origin of the sketch. */
const ORIGIN = optionalPointChoiceField<TransformSketchSpec>(
  { id: 'origin', label: 'transformSketch.origin', hint: 'transformSketch.originHint', kinds: POINT_KINDS },
  (spec) => spec.origin,
  (spec, origin) => ({ ...spec, origin }),
);

/**
 * The parameters with the result placed as `kind` says: a plane starts on the plane the user points at (see
 * `chosenPlane`) or the default plane, Faces start without a Face and move nothing, since the Faces place the copy.
 */
function placedAs(state: AppState, spec: TransformSketchSpec, kind: PlacementKind): TransformSketchSpec {
  switch (kind) {
    case 'source':
      return { ...spec, placement: { type: 'source' } };
    case 'space':
      return { ...spec, placement: { type: 'space' } };
    case 'plane':
      return {
        ...spec,
        placement: { type: 'plane', placement: chosenPlane(state, null) ?? DEFAULT_PLANE_CHOICE, flip: false },
      };
    case 'faces':
      return { ...spec, placement: { type: 'faces', ...NO_FACES }, origin: null, motion: NEUTRAL_SKETCH_MOTION };
  }
}

/** The icon, the name and the sentence of what each result makes, which names the sketch as `{source}`. */
const RESULTS: {
  readonly [R in SketchResult]: { readonly icon: IconName; readonly label: MessageKey; readonly note: MessageKey };
} = {
  move: { icon: 'transformSketch', label: 'transformSketch.result.move', note: 'transformSketch.result.moveNote' },
  copy: { icon: 'copy', label: 'transformSketch.result.copy', note: 'transformSketch.result.copyNote' },
  link: { icon: 'linkedSketch', label: 'transformSketch.result.link', note: 'transformSketch.result.linkNote' },
};

/** The note of each result in the tree, after the name of a Transform Sketch, which names the sketch as `{source}`. */
const TREE_NOTES: { readonly [R in SketchResult]: MessageKey } = {
  move: 'transformSketch.note.move',
  copy: 'transformSketch.note.copy',
  link: 'transformSketch.note.link',
};

/** What the row of a Transform Sketch in the tree says after its name, and its tooltip. */
export interface TreeNoteTexts {
  /** What it does, naming its sketch, e.g. (copy of Sketch 1). */
  readonly text: MessageKey;
  /** The sentence of its result. */
  readonly tip: MessageKey;
}

/** The texts of the note of a Transform Sketch in the tree, by its result; both name the sketch as `{source}`. */
export function treeNote(spec: TransformSketchSpec): TreeNoteTexts {
  return { text: TREE_NOTES[spec.result], tip: RESULTS[spec.result].note };
}

/** The feature the open page edits, as the part has it, or none for a new one. */
function useEdited(): Feature | null {
  return useAppState((state) => {
    const target = state.mode.kind === 'editFeature' ? state.mode.draft.target : null;
    return target === null ? null : (state.part?.features.find((feature) => feature.name === target) ?? null);
  });
}

/** The features of the part, none without a part. */
function useFeatures(): readonly Feature[] {
  return useAppState((state) => state.part?.features ?? NO_FEATURES);
}

/** No features: one array, so that a selection without a part gives the same value. */
const NO_FEATURES: readonly Feature[] = [];

/** How the texts of what a copy does not keep name objects and count them, in the language of the page. */
interface LossWords {
  readonly t: ReturnType<typeof useTranslate>;
  readonly nameLabel: (name: NameId) => string;
  readonly locale: Locale;
}

/**
 * The texts of what a copy does not keep of its source, one per fact, its objects by their labels and counts; a count
 * of none says nothing.
 */
function lossTexts(loss: Revived<CopyLossView>, { t, nameLabel, locale }: LossWords): readonly string[] {
  // A fact counted, in the form of its count; none for none.
  const counted = (stem: PluralKey, count: number) =>
    count === 0 ? [] : [t(pluralKey(locale, stem, count), { count })];
  switch (loss.type) {
    case 'held':
      return [
        t('transformSketch.loss.held', {
          derivation: nameLabel(loss.derivation),
          sources: loss.sources.map(nameLabel).join(', '),
        }),
      ];
    case 'boundary':
      return [
        t('transformSketch.loss.boundary', { derivation: nameLabel(loss.derivation) }),
        ...counted('transformSketch.loss.boundaryConstraints', loss.constraints.length),
      ];
    case 'turns':
      return [
        ...counted('transformSketch.loss.turnPoints', loss.points.length),
        ...counted('transformSketch.loss.turnCurves', loss.entities.length),
        ...counted('transformSketch.loss.turnConstraints', loss.constraints.length),
      ];
  }
}

/** The question about what a copy of `source`, linked or not, takes over: the key of `UiState.pageConfirmation`. */
function lossKey(source: NameId, link: boolean): string {
  return `${source}:${link ? 'link' : 'copy'}`;
}

/**
 * What a copy of `source`, linked as `link` says, does not take over as it is, as the kernel finds it, with what
 * happens to each, and the check box that confirms it: the page cannot be applied before (see
 * `UiState.pageConfirmation`). While the answer is pending the page cannot be applied either; a copy that takes over
 * everything asks nothing.
 */
function LossesSection({ source, link }: { readonly source: NameId; readonly link: boolean }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const nameText = useNameText();
  const locale = useUi((state) => state.locale);
  const { app, ui } = useUiContext();
  const key = lossKey(source, link);
  const confirmed = useUi((state) => state.pageConfirmation?.key === key && state.pageConfirmation.confirmed);
  const [losses, setLosses] = useState<{ readonly key: string; readonly list: readonly Revived<CopyLossView>[] }>();
  useEffect(() => {
    // An answer about another question is dropped.
    let current = true;
    ui.setState({ pageConfirmation: { key, confirmed: false } });
    void app.actions.copyLosses(source, link).then((list) => {
      if (current && list !== null) {
        setLosses({ key, list });
        if (list.length === 0) {
          ui.setState({ pageConfirmation: null });
        }
      }
    });
    return () => {
      current = false;
      ui.setState({ pageConfirmation: null });
    };
  }, [app, ui, source, link, key]);
  if (losses?.key !== key) {
    return <div className="pm-note">{t('transformSketch.lossPending')}</div>;
  }
  if (losses.list.length === 0) {
    return null;
  }
  return (
    <Section title="transformSketch.lossSection" icon="warning">
      <div className="pm-note">{t('transformSketch.lossNote', { source: nameText(source) })}</div>
      <ul className="pm-losses">
        {losses.list
          .flatMap((loss) => lossTexts(loss, { t, nameLabel, locale }))
          .map((text, i) => (
            // The texts have no identity but their position in the kernel's list.
            // oxlint-disable-next-line react/no-array-index-key
            <li key={i}>{text}</li>
          ))}
      </ul>
      <CheckField
        label="transformSketch.confirm"
        checked={confirmed}
        change={(checked) => ui.setState({ pageConfirmation: { key, confirmed: checked } })}
      />
    </Section>
  );
}

/**
 * Whether the page asks what a copy takes over: for a copy or a linked copy that takes its source anew, i.e. a new
 * one, or one whose sketch or result the page changes (a copy keeps its sketch only while both stay).
 */
function asksLosses(edited: Feature | null, spec: TransformSketchSpec): boolean {
  if (spec.result === 'move') {
    return false;
  }
  const before = edited?.spec;
  return before?.type !== 'transformSketch' || before.source !== spec.source || before.result !== spec.result;
}

/**
 * Whether the sketch the page places lies in space, in a plane or on Faces: as a placement of its own says, else as its
 * source lies; none where that source is gone, so that nothing the page knows tells.
 */
function placedInSpace(features: readonly Feature[], { placement, source }: TransformSketchSpec): boolean | null {
  if (placement.type !== 'source') {
    return placement.type === 'space';
  }
  return features.some((feature) => feature.name === source) ? liesInSpace(features, source) : null;
}

/**
 * The options of where a copy lies, for a sketch in space or not (`inSpace`), or every one where that is not known: the
 * kernel then refuses a placement in the other space. That of its source names it.
 */
function placementOptions(
  inSpace: boolean | null,
  source: string,
  t: ReturnType<typeof useTranslate>,
): readonly CodeOption<PlacementKind>[] {
  return [
    { value: 'source', code: t('transformSketch.where.source', { source }) },
    ...(inSpace === true
      ? []
      : ([
          { value: 'plane', code: t('transformSketch.where.plane') },
          { value: 'faces', code: t('transformSketch.where.faces') },
        ] as const)),
    ...(inSpace === false ? [] : ([{ value: 'space', code: t('transformSketch.where.space') }] as const)),
  ];
}

/** The options of the axes of the motion. */
const AXES_OPTIONS: readonly ChoiceOption<TransformSketchSpec['axes']>[] = [
  { value: 'sketch', label: 'transformSketch.axes.sketch' },
  { value: 'world', label: 'transformSketch.axes.world' },
];

/**
 * The page of a Transform Sketch: its sketch; the Result with the sentence of what it makes (no Move of a sketch on
 * Faces) and, under it, what the copy does not take over, to confirm; where a copy lies before the motion; and the
 * origin and the axes of the motion and the motion, unless the result lies on Faces, which place it.
 */
function TransformSketchPage({ spec, failure, change }: FeaturePageProps<'transformSketch'>) {
  const t = useTranslate();
  const nameText = useNameText();
  const { app } = useUiContext();
  const edited = useEdited();
  const features = useFeatures();
  const source = nameText(spec.source);
  const onFaces = resultOnFaces(features, spec);
  const results: readonly SketchResult[] = liesOnFaces(features, spec.source)
    ? ['copy', 'link']
    : ['move', 'copy', 'link'];
  const { placement } = spec;
  const invalid = failure !== null && NUMBER_FAILURES.has(failure);
  return (
    <>
      <Section title="transformSketch.sketchSection" icon="sketch">
        <SelectionBox field={SOURCE} spec={spec} change={change} />
      </Section>
      <Section title="transformSketch.resultSection" icon="transformSketch">
        <IconChoiceField
          label="transformSketch.result"
          value={spec.result}
          options={results.map((result) => ({
            value: result,
            icon: RESULTS[result].icon,
            label: RESULTS[result].label,
          }))}
          change={(result) => change(remade(features, spec, { result }))}
          named
        />
        <div className="pm-note">{t(RESULTS[spec.result].note, { source })}</div>
      </Section>
      {asksLosses(edited, spec) && <LossesSection source={spec.source} link={spec.result === 'link'} />}
      {spec.result !== 'move' && (
        <Section title="transformSketch.placementSection" icon="plane">
          <ChoiceField
            label="transformSketch.where"
            value={placement.type}
            options={placementOptions(placedInSpace(features, spec), source, t)}
            change={(kind) => {
              if (kind !== placement.type) {
                change(placedAs(app.store.getState(), spec, kind));
              }
            }}
          />
          {placement.type === 'source' && spec.result === 'copy' && (
            <div className="pm-note">{t('transformSketch.where.sourceNote', { source })}</div>
          )}
          {placement.type === 'plane' && (
            <>
              <SelectionBox field={PLANE} spec={spec} change={change} />
              <CheckField
                label="sketch.flip"
                checked={placement.flip}
                change={(flip) => change({ ...spec, placement: { ...placement, flip } })}
              />
            </>
          )}
          {placement.type === 'faces' && <SelectionBox field={FACES} spec={spec} change={change} />}
        </Section>
      )}
      {onFaces ? (
        <div className="pm-note">{t('transformSketch.onFacesNote')}</div>
      ) : (
        <>
          <Section title="transformSketch.originSection" icon="origin">
            <SelectionBox field={ORIGIN} spec={spec} change={change} />
            <ChoiceField
              label="transformSketch.axes"
              value={spec.axes}
              options={AXES_OPTIONS}
              change={(axes) => change({ ...spec, axes })}
            />
          </Section>
          <Section title="transformSketch.motionSection" icon="transformSketch">
            <TurnAndShiftFields
              motion={spec.motion}
              change={(motion) => change({ ...spec, motion: { ...motion, shift: [...motion.shift] } })}
              invalid={invalid}
            />
          </Section>
        </>
      )}
    </>
  );
}

/** The handles of the shift and the turn of a Transform Sketch (see `turnAndShiftHandles`). */
const TURN_AND_SHIFT = turnAndShiftHandles<TransformSketchSpec>(
  (spec) => spec.motion,
  (spec, motion) => ({ ...spec, motion: { ...motion, shift: [...motion.shift] } }),
);

/**
 * The manipulator of a Transform Sketch, at the origin of the motion moved by the shift, with the axes of the motion,
 * as the kernel reports it (none where the result lies on Faces): the arrows, squares and arcs of its shift and turn.
 * A sketch is not scaled.
 */
const TRANSFORM_SKETCH_MANIPULATOR: FeatureManipulator<TransformSketchSpec> = {
  ...TURN_AND_SHIFT,
  scaled: (spec) => spec,
};

/**
 * The parameters of a new Transform Sketch of `source`: where it starts (see `startingPlacement`), about its origin
 * along its axes, moving nothing; a move of it, or a copy of a sketch on Faces, which is not moved.
 *
 * # Preconditions
 * `source` is a feature of the part that puts a sketch into the model.
 */
export function newTransformSketch(state: AppState, source: NameId): TransformSketchSpec {
  const features = state.part?.features ?? [];
  const result = liesOnFaces(features, source) ? 'copy' : 'move';
  return {
    type: 'transformSketch',
    source,
    result,
    placement: startingPlacement(features, source, result),
    origin: null,
    axes: 'sketch',
    motion: NEUTRAL_SKETCH_MOTION,
  };
}

/**
 * The parameters of a new copy of `source`, pasted: on the plane the user points at (`on`, else the one selected face
 * or construction plane, see `chosenPlane`) for a source in a plane, else where a copy starts (see
 * `startingPlacement`); moving nothing, to be dragged into place.
 *
 * # Preconditions
 * `source` is a feature of the part that puts a sketch into the model.
 */
export function pastedCopy(state: AppState, source: NameId, on: PickedObject | null): TransformSketchSpec {
  const features = state.part?.features ?? [];
  const plane = liesInSpace(features, source) ? null : chosenPlane(state, on);
  const copy = remade(features, newTransformSketch(state, source), { result: 'copy' });
  return plane === null ? copy : { ...copy, placement: { type: 'plane', placement: plane, flip: false } };
}

/**
 * The sketch on the clipboard if it still belongs to the part (see `ClipboardSketch`) and the part still has it, else
 * none.
 *
 * # Cost
 * O(features).
 */
export function clipboardSketch(state: AppState, ui: Pick<UiState, 'clipboard'>): NameId | null {
  const { clipboard } = ui;
  if (clipboard === null || clipboard.part !== state.partNumber) {
    return null;
  }
  return sketchFeature(state, clipboard.sketch)?.name ?? null;
}

/** Whether the parameters are complete: a copy on Faces has its first Face. */
function complete(spec: TransformSketchSpec): boolean {
  return spec.placement.type !== 'faces' || spec.placement.faces.length > 0;
}

/** Transform Sketch in the registry. */
export const TRANSFORM_SKETCH_FEATURE: FeatureModule<'transformSketch'> = {
  kind: 'transformSketch',
  icon: 'transformSketch',
  label: 'token.TransformSketch',
  numbers: () => TURN_AND_SHIFT_NUMBERS,
  fields: (spec) => [
    SOURCE,
    ...(spec.placement.type === 'plane' ? [PLANE] : []),
    ...(spec.placement.type === 'faces' ? [FACES] : [ORIGIN]),
  ],
  previewable: complete,
  previewModes: false,
  kernelDecides: false,
  focus: null,
  complete,
  Page: TransformSketchPage,
  measures: null,
  markers: null,
  manipulator: TRANSFORM_SKETCH_MANIPULATOR,
  commands: [
    command({
      id: 'transformSketch',
      icon: 'transformSketch',
      label: 'token.TransformSketch',
      tip: 'tip.transformSketch',
      enabled: (context) => inModel(context) && selectedOf(context.state, showsSketch) !== null,
      run({ app, ui, state }) {
        const sketch = selectedOf(state, showsSketch);
        if (sketch) {
          openPage(app, ui, TRANSFORM_SKETCH_FEATURE, newTransformSketch(state, sketch.name), null);
        }
      },
    }),
    command({
      id: 'copySketch',
      icon: 'copy',
      label: 'command.copySketch',
      tip: 'tip.copySketch',
      shortcut: ctrl('c'),
      enabled: (context) => inModel(context) && selectedOf(context.state, showsSketch) !== null,
      run({ ui, state }) {
        const sketch = selectedOf(state, showsSketch);
        if (sketch) {
          ui.setState({ clipboard: { sketch: sketch.name, part: state.partNumber } });
        }
      },
    }),
    command({
      id: 'pasteSketch',
      icon: 'paste',
      label: 'command.pasteSketch',
      tip: 'tip.pasteSketch',
      shortcut: ctrl('v'),
      enabled: (context) => inModel(context) && clipboardSketch(context.state, context.uiState) !== null,
      run({ app, ui, state, uiState }) {
        const source = clipboardSketch(state, uiState);
        if (source !== null) {
          const spec = pastedCopy(state, source, uiState.menu?.target ?? null);
          openPage(app, ui, TRANSFORM_SKETCH_FEATURE, spec, null);
        }
      },
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['transformSketch', 'pasteSketch'],
  group: 'sketches',
  tabs: ON_BOTH_TABS,
  // Edit sketch opens a copy; hide, show and copy act on a copy and a linked copy (see `showsSketch`).
  treeMenu: ['editSketch', 'transformSketch', 'copySketch', 'hideSketch', 'showSketch'],
  placement: null,
  open: null,
};
