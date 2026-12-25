// The page of a pattern of the sketch, new or existing, which takes the place of the page of the sketch while the tool
// of the pattern is active: what is repeated, where the instances go and which are skipped. OK and Cancel are Enter and
// Escape of the tool. Also the list of the patterns the selection belongs to, on the page of the sketch.
import type { NameId, Revived, SketchPatternView, SketchView } from '@purrametric/protocol';
import { named } from '@purrametric/store';
import type { KeyboardEvent } from 'react';

import { commandById } from '../../commands/registry';
import { ErrorBox, PageHeader } from '../../components/PageHeader';
import { useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  DirectionToggle,
  MeasureField,
  PickBox,
  Section,
  WholeNumberField,
} from '../../features/fields';
import { SkipList } from '../../features/pattern';
import { MIN_INSTANCES, withoutSkip } from '../../features/pattern-instances';
import { requestErrorMessage } from '../../i18n/errors';
import { Icon } from '../../icons';
import { inTurn } from '../../sketch-turn';
import { editInTurn } from './edit-in-turn';
import {
  changedPattern,
  type CircularDraft,
  type CurveDraft,
  type CurveSpacing,
  type DirectionDraft,
  directionIn,
  keptByDirection,
  keptByTurn,
  type KeptStep,
  MAX_PATTERN_INSTANCES,
  type PatternDraft,
  type PatternField,
  patternFields,
  patternOps,
  type PatternSlot,
  patternsOf,
  type StepDraft,
  type TurnKind,
  turnKind,
  withCircular,
  withCurve,
  withDirection,
  withSecond,
  withSpacing,
  withTurnKind,
} from './pattern-draft';
import { openingPattern } from './pattern-tool';

/** What the length or the opening of a step spans, in the order the page lists it. */
const SPACINGS: readonly ChoiceOption<StepDraft['spacing']>[] = [
  { value: 'step', label: 'sketch.pattern.spacing.step' },
  { value: 'whole', label: 'sketch.pattern.spacing.whole' },
];

/** How a circular pattern spreads, in the order the page lists it. */
const TURNS: readonly ChoiceOption<TurnKind>[] = [{ value: 'full', label: 'sketch.pattern.fullTurn' }, ...SPACINGS];

/** How far apart the instances along a curve lie, in the order the page lists it. */
const CURVE_SPACINGS: readonly ChoiceOption<CurveSpacing>[] = [
  { value: 'even', label: 'sketch.pattern.spacing.even' },
  { value: 'distance', label: 'sketch.pattern.spacing.distance' },
];

/** How the instances along a curve lie to what is repeated, in the order the page lists it. */
const ORIENTATIONS: readonly ChoiceOption<'turned' | 'shifted'>[] = [
  { value: 'turned', label: 'sketch.pattern.orientation.turned' },
  { value: 'shifted', label: 'sketch.pattern.orientation.shifted' },
];

/** Properties of the size of a step. */
interface StepSizeProps {
  readonly step: StepDraft;
  /** The step there is that stays, or none for a new one. */
  readonly kept: KeptStep | null;
  readonly unit: 'length' | 'angle';
  readonly change: (step: Partial<StepDraft>) => void;
}

/**
 * The length or the opening of a step, with its way for a new one; of one there is the number of its dimension, or
 * where to change it if no number does.
 */
function StepSize({ step, kept, unit, change }: StepSizeProps) {
  const t = useTranslate();
  if (kept !== null && kept.dimension === null) {
    return <div className="pm-note">{t('sketch.pattern.sizeAtStep')}</div>;
  }
  return (
    <MeasureField
      label={unit === 'length' ? 'sketch.pattern.distance' : 'sketch.pattern.angle'}
      unit={unit}
      range={unit === 'length' ? 'positive' : 'belowFullTurn'}
      value={step.size}
      change={(size) => change({ size })}
      leading={kept === null && <DirectionToggle pressed={step.reverse} change={(reverse) => change({ reverse })} />}
    />
  );
}

/** What of a direction or of a layout says how many instances there are. */
type Counted = Pick<DirectionDraft, 'count' | 'countExpression'>;

/** Properties of the number of instances. */
interface CountProps {
  readonly counted: Counted;
  readonly change: (counted: Partial<Counted>) => void;
}

/**
 * The number of instances along a direction or a curve or about the axis, what is repeated included, or an expression
 * of variables it follows.
 */
function Count({ counted: { count, countExpression }, change }: CountProps) {
  return (
    <WholeNumberField
      label="pattern.count"
      value={count}
      min={MIN_INSTANCES}
      max={MAX_PATTERN_INSTANCES}
      change={(value) => change({ count: value })}
      driver={{ expression: countExpression, change: (text) => change({ countExpression: text }) }}
    />
  );
}

/**
 * Changes the pattern of the page in its turn (see `inTurn`): `edit` makes the changed one of the pattern the page
 * holds then.
 */
type ChangePattern = (edit: (draft: PatternDraft) => PatternDraft) => void;

/** Properties of the parts of the page. */
interface PartProps {
  readonly draft: PatternDraft;
  readonly change: ChangePattern;
}

/** The box of a field of the page that takes picks. */
function PatternBox({ draft, change, field }: PartProps & { readonly field: PatternField }) {
  return <PickBox field={field} spec={draft} takeOut={(item) => change((now) => field.remove(now, item))} />;
}

/** The rows of a direction: the line it runs along, what its length spans, the length and the number of instances. */
function DirectionRows({
  draft,
  change,
  slot,
  direction,
  field,
}: PartProps & { readonly slot: PatternSlot; readonly direction: DirectionDraft; readonly field: PatternField }) {
  const set = (edit: (now: DirectionDraft) => Partial<DirectionDraft>) =>
    change((now) => {
      const held = directionIn(now, slot);
      return held ? withDirection(now, slot, edit(held)) : now;
    });
  return (
    <>
      <PatternBox draft={draft} change={change} field={field} />
      <ChoiceField
        label="pattern.spacingMode"
        value={direction.spacing}
        options={SPACINGS}
        change={(spacing) => set((now) => withSpacing(now, spacing, now.count))}
      />
      <StepSize step={direction} kept={keptByDirection(direction)} unit="length" change={(step) => set(() => step)} />
      <Count counted={direction} change={(counted) => set(() => counted)} />
    </>
  );
}

/** The two directions of a linear pattern, the second to switch on. */
function LinearSections({ draft, change }: PartProps) {
  const fields = patternFields(draft);
  const [first, second] = [directionIn(draft, 'first'), directionIn(draft, 'second')];
  return (
    <>
      <Section title="pattern.first" icon="sketchLinearPattern">
        {first && fields.first && (
          <DirectionRows draft={draft} change={change} slot="first" direction={first} field={fields.first} />
        )}
      </Section>
      <Section title="pattern.second" icon="sketchLinearPattern">
        <CheckField
          label="pattern.useSecond"
          checked={second !== null}
          change={(on) => change((now) => withSecond(now, on))}
        />
        {second && fields.second && (
          <DirectionRows draft={draft} change={change} slot="second" direction={second} field={fields.second} />
        )}
      </Section>
    </>
  );
}

/** Where the instances of a circular pattern go: what they turn about, how they spread, the angle and their number. */
function CircularSection({ draft, change, layout }: PartProps & { readonly layout: CircularDraft }) {
  const { guide } = patternFields(draft);
  const { turn } = layout;
  const set = (edit: (now: CircularDraft) => CircularDraft) => change((now) => withCircular(now, edit));
  return (
    <Section title="pm.parameters" icon="sketchCircularPattern">
      {guide && <PatternBox draft={draft} change={change} field={guide} />}
      <ChoiceField
        label="pattern.spacingMode"
        value={turnKind(layout)}
        options={TURNS}
        change={(kind) => set((now) => withTurnKind(now, kind))}
      />
      {turn && (
        <StepSize
          step={turn}
          kept={keptByTurn(layout)}
          unit="angle"
          change={(step) => set((now) => ({ ...now, turn: now.turn && { ...now.turn, ...step } }))}
        />
      )}
      <Count counted={layout} change={(counted) => set((now) => ({ ...now, ...counted }))} />
    </Section>
  );
}

/** Where the instances along a curve go: the curve and the end they begin at, how far apart, how turned, how many. */
function CurveSection({ draft, change, layout }: PartProps & { readonly layout: CurveDraft }) {
  const { guide } = patternFields(draft);
  const set = (changed: Partial<CurveDraft>) => change((now) => withCurve(now, (held) => ({ ...held, ...changed })));
  return (
    <Section title="pm.parameters" icon="sketchCurvePattern">
      {guide && <PatternBox draft={draft} change={change} field={guide} />}
      <CheckField
        label="sketch.pattern.fromEnd"
        checked={layout.reverse}
        change={(reverse) => {
          set({ reverse });
        }}
      />
      <ChoiceField
        label="pattern.spacingMode"
        value={layout.spacing}
        options={CURVE_SPACINGS}
        change={(spacing) => {
          set({ spacing });
        }}
      />
      {layout.spacing === 'distance' && (
        <MeasureField
          label="sketch.pattern.distance"
          unit="length"
          range="positive"
          value={layout.size}
          change={(size) => {
            set({ size });
          }}
          driver={{
            expression: layout.sizeExpression,
            change: (sizeExpression) => {
              set({ sizeExpression });
            },
          }}
        />
      )}
      <ChoiceField
        label="sketch.pattern.orientation"
        value={layout.turned ? 'turned' : 'shifted'}
        options={ORIENTATIONS}
        change={(orientation) => {
          set({ turned: orientation === 'turned' });
        }}
      />
      <Count counted={layout} change={set} />
    </Section>
  );
}

/** What says that the page has not taken the entry of a field: a wrong one, or one the kernel still evaluates. */
const UNSETTLED_ENTRY = 'input[aria-invalid="true"], input[aria-busy="true"]';

/**
 * The page of the pattern `draft`. The view shows the kernel's preview of it; why there is none the page says. Enter
 * and Escape act as in the view while a field of the page has the keys, Enter only once every entry has a value.
 */
export function PatternPage({ draft }: { readonly draft: PatternDraft }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const refused = useUi((state) => state.sketchRefused);
  const tool = useUi((state) => state.sketchTool);
  const command = commandById(`tool.${tool}`);
  const { layout, pattern, skipped } = draft;
  const change: ChangePattern = (edit) =>
    inTurn(ui, () => {
      const { sketchPattern } = ui.getState();
      if (sketchPattern) {
        ui.setState({ sketchPattern: edit(sketchPattern) });
      }
    });
  const makes = patternOps(draft) !== null && refused === null;
  const keyed = (event: KeyboardEvent<HTMLElement>) => {
    // A button and a list take the keys themselves, and what a method of input still composes takes them to end it.
    if (!(event.target instanceof HTMLInputElement) || event.nativeEvent.isComposing) {
      return;
    }
    if (event.key === 'Escape') {
      ui.getState().sketchKey?.('escape');
    } else if (event.key === 'Enter' && makes && event.currentTarget.querySelector(UNSETTLED_ENTRY) === null) {
      ui.getState().sketchKey?.('enter');
    }
  };
  return (
    <div className="pm-keyed" onKeyDown={keyed}>
      <PageHeader
        icon={command.icon}
        title={pattern === null ? t(command.label) : nameLabel(pattern)}
        ok={{
          enabled: makes,
          run: () => ui.getState().sketchKey?.('enter'),
          label: t('common.ok'),
          icon: 'ok',
        }}
        cancel={{
          enabled: true,
          run: () => ui.getState().sketchKey?.('escape'),
          label: t('common.cancel'),
          icon: 'cancel',
        }}
      />
      {refused && <ErrorBox message={requestErrorMessage(locale, refused, nameLabel)} />}
      <Section title="pattern.seedSection" icon="select">
        <PatternBox draft={draft} change={change} field={patternFields(draft).seeds} />
      </Section>
      {layout.kind === 'linear' && <LinearSections draft={draft} change={change} />}
      {layout.kind === 'circular' && <CircularSection draft={draft} change={change} layout={layout} />}
      {layout.kind === 'curve' && <CurveSection draft={draft} change={change} layout={layout} />}
      <Section title="pattern.skipSection" icon={command.icon}>
        <SkipList
          skip={skipped}
          hint="pattern.skipHint"
          change={(_, index) => change((now) => changedPattern(now, { skipped: withoutSkip(now.skipped, index) }))}
        />
      </Section>
    </div>
  );
}

/** Properties of the list of the patterns of a selection. */
interface PatternListProps {
  readonly sketch: Revived<SketchView>;
  readonly selection: readonly NameId[];
}

/**
 * The patterns the selection belongs to, each with a button that opens its page, one that dissolves it into entities
 * of their own and one that takes it away with its instances; nothing without one.
 */
export function PatternList({ sketch, selection }: PatternListProps) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app, ui } = useUiContext();
  const patterns = patternsOf(selection, sketch);
  const edit = ({ name }: Revived<SketchPatternView>) =>
    inTurn(ui, () => {
      const now = app.store.getState().sketch;
      const opening = now && openingPattern(name, now);
      if (opening) {
        ui.setState(opening);
      }
    });
  return (
    patterns.length > 0 && (
      <Section title="sketch.patterns" icon="sketchLinearPattern">
        <ul className="pm-list">
          {patterns.map((pattern) => (
            <li key={pattern.name}>
              <span>{nameLabel(pattern.name)}</span>
              <button
                className="pm-li-btn"
                title={t('sketch.editPattern')}
                aria-label={t('sketch.editPattern')}
                onClick={() => edit(pattern)}
              >
                <Icon name="edit" />
              </button>
              <button
                className="pm-li-btn"
                title={t('sketch.dissolvePattern')}
                aria-label={t('sketch.dissolvePattern')}
                onClick={() => editInTurn(app, ui, [{ type: 'dissolvePattern', pattern: named(pattern.name) }])}
              >
                <Icon name="breakLink" />
              </button>
              <button
                className="pm-x"
                title={t('sketch.removePattern')}
                aria-label={t('sketch.removePattern')}
                onClick={() => editInTurn(app, ui, [{ type: 'removePattern', pattern: named(pattern.name) }])}
              >
                {t('pm.removeSymbol')}
              </button>
            </li>
          ))}
        </ul>
      </Section>
    )
  );
}
