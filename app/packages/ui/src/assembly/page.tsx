// The pages of the assembly in the feature settings: Insert Component and Replace Part with the parts to choose from,
// Move Component with its shift, the component patterns and Mirror Components with their seeds, directions and plane,
// and Exploded View with its steps. A page holds what the user chose; the kernel is asked when it applies, or, on the
// pages that move, when a motion is entered.
import type {
  AssemblyView,
  AxisChoice,
  BaseAxis,
  ComponentPatternSpec,
  ExplodeMotionView,
  MirrorPlaneSpec,
  NameId,
  Revived,
} from '@purrametric/protocol';
import {
  type AssemblyPage,
  contentHash,
  documentKind,
  type InsertedSource,
  samePath,
  type StoredPart,
} from '@purrametric/store';
import { useEffect, useState } from 'react';

import { DOCUMENT_TEXTS, nameOfFile } from '../commands/part-document';
import { commandAction, PageHeader } from '../components/PageHeader';
import { useCommandContext } from '../components/use-commands';
import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { ArmRows, SecondArmRows } from '../features/circular-pattern-feature';
import { CheckField, MeasureField, Section, WholeNumberField } from '../features/fields';
import { MIN_INSTANCES, SkipList, WorldAxisField } from '../features/pattern';
import { formatNumber, type Locale, type MessageKey, type Translate } from '../i18n/i18n';
import type { IconName } from '../icons';
import type { ModeConfirmation, ModePageProps } from '../modes/mode';
import { componentText } from './commands';
import { definitionText, occurrenceText } from './labels';
import {
  AXIS_FIELD,
  explodeRequest,
  FIRST_FIELD,
  moveRequest,
  PLANE_FIELD,
  SECOND_FIELD,
  SEEDS_FIELD,
  withSecondDirection,
} from './pages';

/** The icon and the title of a page. */
function pageHead(page: AssemblyPage, t: Translate): { readonly icon: IconName; readonly title: string } {
  switch (page.kind) {
    case 'insert':
      return { icon: 'insertComponent', title: t('command.insertComponent') };
    case 'replace':
      return { icon: 'replacePart', title: t('asm.menu.replace') };
    case 'move':
      return { icon: 'moveComponent', title: t('command.moveComponent') };
    case 'pattern':
      return page.spec.layout.type === 'linear'
        ? { icon: 'componentLinearPattern', title: t('command.componentLinearPattern') }
        : { icon: 'componentCircularPattern', title: t('command.componentCircularPattern') };
    case 'mirror':
      return { icon: 'mirrorComponents', title: t('command.mirrorComponents') };
    case 'explode':
      return { icon: 'explodedView', title: t('command.explodedView') };
  }
}

/** The page of the assembly that is open, under a head with the commands that end it. */
export function AssemblyPageColumn({ confirmation }: ModePageProps) {
  const mode = useAppState((state) => state.mode);
  return mode.kind === 'assembly' && confirmation !== null ? (
    <OpenPage page={mode.page} confirmation={confirmation} />
  ) : null;
}

/** Puts another state of the open page in its place. */
function useChange(): (page: AssemblyPage) => void {
  const { app } = useUiContext();
  return (page) => app.actions.setAssemblyPage(page);
}

/** A page with its head. */
function OpenPage({ page, confirmation }: { readonly page: AssemblyPage; readonly confirmation: ModeConfirmation }) {
  const t = useTranslate();
  const context = useCommandContext();
  const head = pageHead(page, t);
  return (
    <>
      <PageHeader
        icon={head.icon}
        title={head.title}
        ok={commandAction(context, confirmation.ok)}
        cancel={commandAction(context, confirmation.cancel)}
      />
      <PageBody page={page} />
    </>
  );
}

/** The fields of a page. */
function PageBody({ page }: { readonly page: AssemblyPage }) {
  switch (page.kind) {
    case 'insert':
      return <InsertPage page={page} />;
    case 'replace':
      return <ReplacePage page={page} />;
    case 'move':
      return <MovePage page={page} />;
    case 'pattern':
      return <PatternPage page={page} />;
    case 'mirror':
      return <MirrorPage page={page} />;
    case 'explode':
      return <ExplodePage page={page} />;
  }
}

/** Properties of the choice of a definition. */
interface SourceChooserProps {
  readonly chosen: InsertedSource | null;
  readonly choose: (source: InsertedSource) => void;
  /** Whether the definitions of the assembly are offered as well (Insert Component), not only parts from outside. */
  readonly inAssembly: boolean;
  /** What to do next, under what is chosen; none if there is nothing to say. */
  readonly note: MessageKey | null;
}

/** Properties of an entry of a list to choose from. */
interface ChoiceProps {
  readonly text: string;
  readonly active: boolean;
  readonly choose: () => void;
}

/** An entry of a list to choose from: a click chooses it. */
function Choice({ text, active, choose }: ChoiceProps) {
  return (
    <li role="option" aria-selected={active} className={`pm-choice${active ? ' active' : ''}`} onClick={choose}>
      {text}
    </li>
  );
}

/** The parts of the library, a file, and the definitions of the assembly to choose from. */
function SourceChooser({ chosen, choose, inAssembly, note }: SourceChooserProps) {
  const t = useTranslate();
  const { app, environment } = useCommandContext();
  const view = useAppState((state) => state.assembly?.view ?? null);
  const [stored, setStored] = useState<readonly StoredPart[] | null>(null);
  useEffect(() => {
    let live = true;
    void app.actions.listStored().then((entries) => {
      if (live) {
        setStored(entries ?? []);
      }
    });
    return () => {
      live = false;
    };
  }, [app]);
  const fromLibrary = async (name: string) => {
    const content = await app.actions.loadStored(name);
    if (content !== null) {
      choose({
        source: { type: 'file', content, label: name, library: { library: name, hash: contentHash(content) } },
        label: name,
      });
    }
  };
  const fromFile = async () => {
    const opened = await environment.openFile();
    if (opened.kind === 'read') {
      const label = nameOfFile(opened.name) ?? t(DOCUMENT_TEXTS[documentKind(opened.content)].unnamed);
      choose({ source: { type: 'file', content: opened.content, label, library: null }, label });
    }
  };
  const definitions =
    inAssembly && view !== null ? view.definitions.filter((definition) => definition.id !== view.root) : [];
  return (
    <>
      <Section title="asm.insert.chosen" icon="part">
        <div className="pm-note">{chosen === null ? t('asm.insert.choose') : chosen.label}</div>
        {note !== null && <div className="pm-note">{t(note)}</div>}
      </Section>
      <Section title="asm.insert.library" icon="open">
        {stored !== null && stored.length === 0 && <div className="pm-note">{t('asm.insert.libraryEmpty')}</div>}
        {stored !== null && stored.length > 0 && (
          <ul className="pm-list" role="listbox" aria-label={t('asm.insert.library')}>
            {stored.map((entry) => (
              <Choice
                key={entry.name}
                text={entry.name}
                active={chosen?.source.type === 'file' && chosen.source.library?.library === entry.name}
                choose={() => void fromLibrary(entry.name)}
              />
            ))}
          </ul>
        )}
        <div className="pm-buttons">
          <button type="button" className="pm-btn" onClick={() => void fromFile()}>
            {t('asm.insert.file')}
          </button>
        </div>
      </Section>
      {definitions.length > 0 && (
        <Section title="asm.insert.definitions" icon="assembly">
          <ul className="pm-list" role="listbox" aria-label={t('asm.insert.definitions')}>
            {definitions.map((definition) => {
              const label = definitionText(definition, t);
              return (
                <Choice
                  key={definition.id}
                  text={label}
                  active={chosen?.source.type === 'existing' && chosen.source.definition === definition.id}
                  choose={() => choose({ source: { type: 'existing', definition: definition.id }, label })}
                />
              );
            })}
          </ul>
        </Section>
      )}
    </>
  );
}

/** Insert Component: what to insert, then a click in the view places it. */
function InsertPage({ page }: { readonly page: AssemblyPage & { kind: 'insert' } }) {
  const change = useChange();
  return (
    <>
      <SourceChooser
        chosen={page.source}
        choose={(source) => change({ ...page, source })}
        inAssembly
        note={page.source === null ? null : 'asm.insert.place'}
      />
    </>
  );
}

/** Replace Part: the component, and the part that takes the place of its part. */
function ReplacePage({ page }: { readonly page: AssemblyPage & { kind: 'replace' } }) {
  const t = useTranslate();
  const change = useChange();
  const state = useAppState((current) => current);
  return (
    <>
      <Section title="asm.component" icon="part">
        <div className="pm-note">{componentText({ state, t }, page.component) ?? ''}</div>
      </Section>
      <SourceChooser
        chosen={page.source}
        choose={(source) => change({ ...page, source })}
        inAssembly={false}
        note="asm.replace.choose"
      />
    </>
  );
}

/** Properties of a box of components. */
interface ComponentBoxProps {
  /** The field the box is, which takes the picks of the view while it is active. */
  readonly field: string;
  readonly label: MessageKey;
  readonly hint: MessageKey;
  readonly names: readonly NameId[];
  /** Takes a component out of the box; none for a box whose item only a pick replaces. */
  readonly remove: ((name: NameId) => void) | null;
}

/** The components a field of a page holds; a click makes it the field the picks of the view go to. */
function ComponentBox({ field, label, hint, names, remove }: ComponentBoxProps) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const state = useAppState((current) => current);
  const hover = useAppState((current) => current.hover);
  const active = useUi((current) => current.activeField === field);
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t(label)}</div>
      <div
        className={`pm-selbox${active ? ' active' : ''}`}
        role="listbox"
        aria-label={t(label)}
        onClick={() => ui.setState({ activeField: field })}
      >
        {names.length === 0 && <div className="pm-selhint">{t(hint)}</div>}
        {names.map((name) => (
          <div
            key={name}
            className={`pm-selitem${hover === name ? ' hover' : ''}`}
            role="option"
            aria-selected="true"
            onPointerEnter={() => app.actions.setHover(name)}
            onPointerLeave={() => app.actions.setHover(null)}
          >
            <span>{componentText({ state, t }, name) ?? ''}</span>
            {remove !== null && (
              <button
                className="pm-x"
                title={t('pm.removeItem')}
                aria-label={t('pm.removeItem')}
                onClick={(event) => {
                  event.stopPropagation();
                  app.actions.setHover(null);
                  remove(name);
                }}
              >
                {t('pm.removeSymbol')}
              </button>
            )}
          </div>
        ))}
      </div>
    </div>
  );
}

/** Properties of a box that shows one choice, a direction or a plane, and takes a pick in its place. */
interface ChoiceBoxProps {
  readonly field: string;
  readonly label: MessageKey;
  readonly hint: MessageKey;
  /** The text of the choice, none while there is none. */
  readonly text: string | null;
}

/** A choice taken from the view: a click makes it the field the picks of the view go to. */
function ChoiceBox({ field, label, hint, text }: ChoiceBoxProps) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const active = useUi((current) => current.activeField === field);
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t(label)}</div>
      <div
        className={`pm-selbox${active ? ' active' : ''}`}
        role="listbox"
        aria-label={t(label)}
        onClick={() => ui.setState({ activeField: field })}
      >
        {text === null ? (
          <div className="pm-selhint">{t(hint)}</div>
        ) : (
          <div className="pm-selitem" role="option" aria-selected="true">
            <span>{text}</span>
          </div>
        )}
      </div>
    </div>
  );
}

/** Move Component: the component, a shift typed in, and the handles in the view. */
function MovePage({ page }: { readonly page: AssemblyPage & { kind: 'move' } }) {
  const t = useTranslate();
  const { app } = useUiContext();
  const [shift, setShift] = useState<readonly [number, number, number]>([0, 0, 0]);
  const request = moveRequest(page, { kind: 'shift', shift });
  const moved = shift.some((value) => value !== 0);
  const at = (axis: 0 | 1 | 2) => (value: number) => {
    const next: [number, number, number] = [shift[0], shift[1], shift[2]];
    next[axis] = value;
    setShift(next);
  };
  return (
    <>
      <Section title="asm.component" icon="moveComponent">
        <ComponentBox
          field="component"
          label="asm.component"
          hint="asm.move.componentHint"
          names={page.component === null ? [] : [page.component]}
          remove={null}
        />
        <div className="pm-note">{t('asm.move.dragHint')}</div>
      </Section>
      <Section title="asm.move.shift" icon="moveComponent">
        <MeasureField label="asm.move.shiftX" unit="length" range="any" value={shift[0]} change={at(0)} />
        <MeasureField label="asm.move.shiftY" unit="length" range="any" value={shift[1]} change={at(1)} />
        <MeasureField label="asm.move.shiftZ" unit="length" range="any" value={shift[2]} change={at(2)} />
        <div className="pm-buttons">
          <button
            type="button"
            className="pm-btn"
            disabled={request === null || !moved}
            onClick={() => {
              if (request !== null) {
                void app.actions.assemblyRequest(request).then((done) => done && setShift([0, 0, 0]));
              }
            }}
          >
            {t('asm.move.apply')}
          </button>
        </div>
      </Section>
    </>
  );
}

/** The text of the direction or the axis `choice` of a pattern, carried by the occurrence at `carrier` if on a face. */
function axisText(
  view: Revived<AssemblyView> | null,
  choice: Revived<AxisChoice>,
  carrier: readonly NameId[] | null,
  t: Translate,
): string {
  switch (choice.type) {
    case 'base':
      return t(`pattern.worldAxis.${choice.axis}`);
    case 'on': {
      const occurrence =
        view === null || carrier === null ? undefined : view.occurrences.find((o) => samePath(o.path, carrier));
      return occurrence === undefined || view === null
        ? t('pattern.direction')
        : t('asm.onFace', { component: occurrenceText(view, occurrence, t) });
    }
    case 'dimension':
      return t('pattern.direction');
  }
}

/** Properties of the fields of a direction of a pattern. */
interface DirectionFieldsProps {
  readonly field: string;
  readonly title: MessageKey;
  readonly choice: Revived<AxisChoice>;
  readonly carrier: readonly NameId[] | null;
  readonly flip: boolean;
  readonly setWorldAxis: (axis: BaseAxis) => void;
  readonly setFlip: (flip: boolean) => void;
}

/** The direction or the axis of a pattern: a face picked in the view, or an axis of the world, and its sense. */
function DirectionFields({ field, title, choice, carrier, flip, setWorldAxis, setFlip }: DirectionFieldsProps) {
  const t = useTranslate();
  const view = useAppState((state) => state.assembly?.view ?? null);
  return (
    <>
      <ChoiceBox field={field} label={title} hint="asm.directionHint" text={axisText(view, choice, carrier, t)} />
      <WorldAxisField axis={choice} setWorldAxis={setWorldAxis} flip={flip} setFlip={setFlip} />
    </>
  );
}

/**
 * A component pattern: its seeds, its directions or its axis, and, for a pattern that exists, the instances to skip,
 * which a click on an instance adds.
 */
function PatternPage({ page }: { readonly page: AssemblyPage & { kind: 'pattern' } }) {
  const change = useChange();
  const { spec } = page;
  const set = (next: Revived<ComponentPatternSpec>) => change({ ...page, spec: next });
  const icon = spec.layout.type === 'linear' ? 'componentLinearPattern' : 'componentCircularPattern';
  return (
    <>
      <Section title="asm.seeds" icon={icon}>
        <ComponentBox
          field={SEEDS_FIELD}
          label="asm.seeds"
          hint="asm.seedsHint"
          names={spec.seeds}
          remove={(name) => set({ ...spec, seeds: spec.seeds.filter((seed) => seed !== name) })}
        />
      </Section>
      {spec.layout.type === 'linear' ? (
        <LinearFields spec={spec} layout={spec.layout} set={set} />
      ) : (
        <CircularFields spec={spec} layout={spec.layout} set={set} />
      )}
      {page.target !== null && (
        <Section title="pattern.skipSection" icon={icon}>
          <SkipList skip={spec.skip} hint="asm.pattern.skipHint" change={(skip) => set({ ...spec, skip })} />
        </Section>
      )}
    </>
  );
}

/** The layout of a linear pattern. */
type LinearLayout = Revived<ComponentPatternSpec>['layout'] & { type: 'linear' };

/** The layout of a circular pattern. */
type CircularLayout = Revived<ComponentPatternSpec>['layout'] & { type: 'circular' };

/** A direction of a linear pattern. */
type LinearDirection = LinearLayout['first'];

/** Properties of the fields of a layout. */
interface LayoutFieldsProps<L> {
  readonly spec: Revived<ComponentPatternSpec>;
  readonly layout: L;
  readonly set: (spec: Revived<ComponentPatternSpec>) => void;
}

/** The carriers of a pattern with that of the direction `index` taken away, as the direction is now an axis of the world. */
function withoutCarrier(carriers: readonly (readonly NameId[] | null)[], index: number) {
  return carriers.map((carrier, i) => (i === index ? null : carrier));
}

/**
 * The directions of a linear pattern: per direction where it runs, its spacing, the number of instances and the
 * increment of the spacing; whether there is a second one, and whether it copies the seeds only.
 */
function LinearFields({ spec, layout, set }: LayoutFieldsProps<LinearLayout>) {
  const rows = (index: 0 | 1, current: LinearDirection) => {
    const put = (next: LinearDirection, carriers = spec.carriers) =>
      set({
        ...spec,
        layout: index === 0 ? { ...layout, first: next } : { ...layout, second: next },
        carriers,
      });
    return (
      <>
        <DirectionFields
          field={index === 0 ? FIRST_FIELD : SECOND_FIELD}
          title="pattern.direction"
          choice={current.direction}
          carrier={spec.carriers[index] ?? null}
          flip={current.flip}
          setWorldAxis={(axis) =>
            put({ ...current, direction: { type: 'base', axis } }, withoutCarrier(spec.carriers, index))
          }
          setFlip={(flip) => put({ ...current, flip })}
        />
        <MeasureField
          label="pattern.spacing"
          unit="length"
          value={current.spacing}
          change={(spacing) => put({ ...current, spacing })}
        />
        <WholeNumberField
          label="pattern.count"
          value={current.count}
          min={MIN_INSTANCES}
          change={(count) => put({ ...current, count })}
        />
        <MeasureField
          label="pattern.increment"
          unit="length"
          range="any"
          value={current.increment}
          change={(increment) => put({ ...current, increment })}
        />
      </>
    );
  };
  return (
    <>
      <Section title="pattern.first" icon="componentLinearPattern">
        {rows(0, layout.first)}
      </Section>
      <Section title="pattern.second" icon="componentLinearPattern">
        <CheckField
          label="pattern.useSecond"
          checked={layout.second !== null}
          change={(second) => set(withSecondDirection(spec, second))}
        />
        {layout.second !== null && (
          <>
            {rows(1, layout.second)}
            <CheckField
              label="pattern.seedOnly"
              checked={layout.seedOnly}
              change={(seedOnly) => set({ ...spec, layout: { ...layout, seedOnly } })}
            />
          </>
        )}
      </Section>
    </>
  );
}

/** The axis of a circular pattern and its arms: the first, and a second one if it has one. */
function CircularFields({ spec, layout, set }: LayoutFieldsProps<CircularLayout>) {
  const put = (next: CircularLayout, carriers = spec.carriers) => set({ ...spec, layout: next, carriers });
  return (
    <>
      <Section title="pattern.first" icon="componentCircularPattern">
        <DirectionFields
          field={AXIS_FIELD}
          title="pattern.axis"
          choice={layout.axis}
          carrier={spec.carriers[0] ?? null}
          flip={layout.flip}
          setWorldAxis={(axis) => put({ ...layout, axis: { type: 'base', axis } }, withoutCarrier(spec.carriers, 0))}
          setFlip={(flip) => put({ ...layout, flip })}
        />
        <ArmRows
          arm={layout.first}
          which="first"
          ofFeature={false}
          failure={null}
          change={(first) => put({ ...layout, first })}
        />
      </Section>
      <Section title="pattern.second" icon="componentCircularPattern">
        <SecondArmRows
          second={layout.second}
          first={layout.first}
          ofFeature={false}
          failure={null}
          change={(second) => put({ ...layout, second })}
        />
      </Section>
    </>
  );
}

/** The text of the plane of a mirror. */
function planeText(view: Revived<AssemblyView> | null, plane: Revived<MirrorPlaneSpec> | null, t: Translate) {
  if (plane === null) {
    return null;
  }
  if (plane.type === 'base') {
    return t(`plane.${plane.plane}`);
  }
  const occurrence = view?.occurrences.find((o) => samePath(o.path, plane.source.path));
  return occurrence === undefined || view === null
    ? t('mirror.plane')
    : t('asm.onFace', { component: occurrenceText(view, occurrence, t) });
}

/** Mirror Components: the seeds and the plane. */
function MirrorPage({ page }: { readonly page: AssemblyPage & { kind: 'mirror' } }) {
  const t = useTranslate();
  const change = useChange();
  const view = useAppState((state) => state.assembly?.view ?? null);
  return (
    <Section title="mirror.section" icon="mirrorComponents">
      <ComponentBox
        field={SEEDS_FIELD}
        label="asm.seeds"
        hint="asm.seedsHint"
        names={page.seeds}
        remove={(name) => change({ ...page, seeds: page.seeds.filter((seed) => seed !== name) })}
      />
      <ChoiceBox
        field={PLANE_FIELD}
        label="mirror.plane"
        hint="asm.mirror.planeHint"
        text={planeText(view, page.plane, t)}
      />
    </Section>
  );
}

/** The text of the motion of a step of an exploded view. */
function motionText(motion: Revived<ExplodeMotionView>, t: Translate, locale: Locale): string {
  switch (motion.type) {
    case 'translate':
      return t('explode.translate', { distance: `${formatNumber(locale, motion.distance)} ${t('unit.mm')}` });
    case 'rotate':
      return t('explode.rotate', { angle: `${formatNumber(locale, (motion.angle * 180) / Math.PI)}${t('unit.deg')}` });
    case 'spread':
      return t('explode.spread', { factor: formatNumber(locale, motion.factor) });
  }
}

/** Exploded View: its steps, the components the next step moves, the spread, and whether it is shown. */
function ExplodePage({ page }: { readonly page: AssemblyPage & { kind: 'explode' } }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app } = useUiContext();
  const change = useChange();
  const locale = useUi((state) => state.locale);
  const view = useAppState((state) => state.assembly?.view ?? null);
  const [factor, setFactor] = useState(1);
  const explode = view?.explodes.find((candidate) => candidate.name === page.view) ?? null;
  const shown = view?.exploded === page.view;
  const spread = explodeRequest(page, { type: 'spread', factor });
  return (
    <>
      <Section title="explode.steps" icon="explodedView">
        {explode === null || explode.steps.length === 0 ? (
          <div className="pm-selhint">{t('explode.noSteps')}</div>
        ) : (
          <ul className="pm-list" aria-label={t('explode.steps')}>
            {explode.steps.map((step) => (
              <li key={step.name}>
                <span>
                  {t('explode.stepText', { step: nameLabel(step.name), motion: motionText(step.motion, t, locale) })}
                </span>
                <button
                  className="pm-x"
                  title={t('explode.removeStep')}
                  aria-label={t('explode.removeStep')}
                  onClick={() =>
                    void app.actions.assemblyRequest({ type: 'deleteAssemblyObject', name: step.name, quality: null })
                  }
                >
                  {t('pm.removeSymbol')}
                </button>
              </li>
            ))}
          </ul>
        )}
        <div className="pm-buttons">
          <button
            type="button"
            className="pm-btn"
            onClick={() =>
              void app.actions.assemblyRequest({ type: 'showExploded', view: shown ? null : page.view, quality: null })
            }
          >
            {t(shown ? 'explode.collapse' : 'explode.show')}
          </button>
        </div>
      </Section>
      <Section title="explode.moved" icon="moveComponent">
        <ComponentBox
          field="moved"
          label="explode.moved"
          hint="explode.movedHint"
          names={page.moved}
          remove={(name) => change({ ...page, moved: page.moved.filter((moved) => moved !== name) })}
        />
        <div className="pm-note">{t('asm.move.dragHint')}</div>
      </Section>
      <Section title="explode.applySpread" icon="explodedView">
        <MeasureField label="explode.factor" unit="factor" value={factor} change={setFactor} />
        <div className="pm-buttons">
          <button
            type="button"
            className="pm-btn"
            title={t('explode.spreadHint')}
            disabled={spread === null}
            onClick={() => spread !== null && void app.actions.assemblyRequest(spread)}
          >
            {t('explode.applySpread')}
          </button>
        </div>
      </Section>
    </>
  );
}
