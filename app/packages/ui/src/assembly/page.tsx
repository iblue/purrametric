// The pages of the assembly in the feature settings: Insert Component and Replace Part with the parts to choose from,
// Move Component with its shift, the component patterns and Mirror Components with their seeds, directions and plane,
// Exploded View with its steps, and Mate with its kind and references. A page holds what the user chose; the kernel is
// asked when it applies, or, on the pages that move, when a motion is entered; a mate is previewed as it changes.
import type {
  AlignmentView,
  AlongView,
  AssemblyView,
  AxisChoice,
  BaseAxis,
  ComponentPatternSpec,
  ExplodeMotionView,
  InterferenceOptionsView,
  InterferenceRegionView,
  MateReferenceView,
  MateSpec,
  MateView,
  MirrorPlaneSpec,
  NameId,
  OccurrencePairView,
  Revived,
  SideView,
} from '@purrametric/protocol';
import {
  type AssemblyDocument,
  type AssemblyPage,
  contentHash,
  documentKind,
  type InsertedSource,
  type InterferenceScope,
  type MateDraft,
  type MateKindDraft,
  samePath,
  type StoredPart,
} from '@purrametric/store';
import { useEffect, useState } from 'react';

import { DOCUMENT_TEXTS, nameOfFile, OPENED_FILE_EXTENSIONS } from '../commands/part-document';
import { InterferenceList, regionMarks } from '../components/evaluate/InterferenceList';
import { commandAction, PageHeader } from '../components/PageHeader';
import { PageKeys } from '../components/PageKeys';
import { useCommandContext } from '../components/use-commands';
import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { ArmRows, SecondArmRows } from '../features/circular-pattern-feature';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  MeasureField,
  Section,
  WholeNumberField,
} from '../features/fields';
import { SkipList, WorldAxisField } from '../features/pattern';
import { MIN_INSTANCES } from '../features/pattern-instances';
import { formatNumber, type Locale, type MessageKey, type Translate } from '../i18n/i18n';
import type { IconName } from '../icons';
import type { ModeConfirmation, ModePageProps } from '../modes/mode';
import { componentText } from './commands';
import { calculateInterference, CHECKED_FIELD, checkedScope, currentCheck, solidText } from './interference';
import { definitionText, MATE_KIND_ICONS, mateReferenceText, occurrenceText } from './labels';
import {
  MATE_KIND_GROUPS,
  matePage,
  matePreviewRequest,
  mateRoles,
  newAlong,
  offeredMateGroups,
  offeredMateKinds,
  roleReferences,
  withMateGroup,
  withMateKind,
  withMateKinds,
  withRoleReferences,
} from './mate-draft';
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
        ? { icon: 'componentLinearPattern', title: t('token.ComponentLinearPattern') }
        : { icon: 'componentCircularPattern', title: t('token.ComponentCircularPattern') };
    case 'mirror':
      return { icon: 'mirrorComponents', title: t('command.mirrorComponents') };
    case 'explode':
      return { icon: 'explodedView', title: t('command.explodedView') };
    case 'mate':
      return { icon: 'mateCoincident', title: t('command.mate') };
    case 'interference':
      return { icon: 'interference', title: t('command.interference') };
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
  const ok = commandAction(context, confirmation.ok);
  const cancel = commandAction(context, confirmation.cancel);
  return (
    <PageKeys enter={() => ok.enabled && ok.run()} escape={cancel.run}>
      <PageHeader icon={head.icon} title={head.title} ok={ok} cancel={cancel} />
      <PageBody page={page} />
    </PageKeys>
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
    case 'mate':
      return <MatePage page={page} />;
    case 'interference':
      return <InterferencePage page={page} />;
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
    const opened = await environment.openFile(OPENED_FILE_EXTENSIONS);
    if (opened.kind !== 'read') {
      return;
    }
    // A file of the earlier application is located by its kernel first.
    const content = await app.actions.takeFile(opened.content);
    if (content !== null) {
      const label = nameOfFile(opened.name) ?? t(DOCUMENT_TEXTS[documentKind(content)].unnamed);
      choose({ source: { type: 'file', content, label, library: null }, label });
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

/**
 * Properties of a box that shows the choices of a field taken from the view: one (a direction, a plane, a reference of
 * a mate), or several where the field takes several (the pieces of a path).
 */
interface ChoiceBoxProps {
  readonly field: string;
  readonly label: MessageKey;
  readonly hint: MessageKey;
  /** The texts of the choices, in their order; none while there is none. */
  readonly texts: readonly string[];
  /** Takes the choice at an index out of the box; none for a box whose choice only a pick replaces. */
  readonly remove: ((index: number) => void) | null;
}

/** The texts of a field of one choice: the choice's, or none while there is none. */
function single(text: string | null): readonly string[] {
  return text === null ? [] : [text];
}

/**
 * Choices taken from the view: a click makes the box the field the picks of the view go to, and so does taking a
 * choice out, since the box is what the next pick fills.
 */
function ChoiceBox({ field, label, hint, texts, remove }: ChoiceBoxProps) {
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
        {texts.length === 0 && <div className="pm-selhint">{t(hint)}</div>}
        {texts.map((text, index) => (
          // The choices of a box have no identity of their own beyond their place: a pick replaces or appends.
          // oxlint-disable-next-line react/no-array-index-key
          <div key={index} className="pm-selitem" role="option" aria-selected="true">
            <span>{text}</span>
            {remove !== null && (
              <button
                className="pm-x"
                title={t('pm.removeItem')}
                aria-label={t('pm.removeItem')}
                onClick={(event) => {
                  event.stopPropagation();
                  ui.setState({ activeField: field });
                  remove(index);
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
      <ChoiceBox
        field={field}
        label={title}
        hint="asm.directionHint"
        texts={single(axisText(view, choice, carrier, t))}
        remove={null}
      />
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
        texts={single(planeText(view, page.plane, t))}
        remove={null}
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

/** The scopes of a check of an assembly. */
const SCOPE_OPTIONS: readonly ChoiceOption<InterferenceScope>[] = [
  { value: 'all', label: 'interf.scope.assembly' },
  { value: 'selected', label: 'interf.scope.components' },
];

/** The options of a check of an assembly, each with the label of its box. */
const CHECK_OPTIONS: readonly (readonly [keyof InterferenceOptionsView, MessageKey])[] = [
  ['contacts', 'interf.option.contacts'],
  ['subAssemblies', 'interf.option.subAssemblies'],
  ['multiBody', 'interf.option.multiBody'],
  ['hidden', 'interf.option.hidden'],
];

/** The region of a pair as the kernel sent it, none where it refused (the user is told why). */
interface PairRegion {
  readonly pair: Revived<OccurrencePairView>;
  readonly region: Revived<InterferenceRegionView> | null;
}

/**
 * Interference Detection: the occurrences checked (every one, or the components picked), the options, Calculate, and
 * the list of the check as long as the assembly is the one it was asked of. A chosen row shows the region of its
 * pair, its two occurrences as they are and the rest faded.
 */
function InterferencePage({ page }: { readonly page: AssemblyPage & { kind: 'interference' } }) {
  const t = useTranslate();
  const { app } = useUiContext();
  const change = useChange();
  const nameOf = useNameLabel();
  const viewer = useUi((state) => state.viewer);
  const view = useAppState((state) => state.assembly?.view ?? null);
  const check = currentCheck(page, view);
  const answer = check?.answer ?? null;
  const chosen = answer !== null && page.chosen !== null && answer.pairs.includes(page.chosen) ? page.chosen : null;
  const [region, setRegion] = useState<PairRegion | null>(null);
  useEffect(() => {
    if (chosen === null) {
      return undefined;
    }
    let wanted = true;
    void app.actions.assemblyInterferenceRegion(chosen.a, chosen.b).then((found) => {
      if (wanted) {
        setRegion({ pair: chosen, region: found });
      }
    });
    return () => {
      wanted = false;
    };
  }, [app, chosen]);
  const shown = region !== null && region.pair === chosen ? region : null;
  useEffect(() => {
    if (viewer === null || shown === null || shown.region === null) {
      return undefined;
    }
    viewer.setAnalysisMarks(regionMarks(shown.region));
    return () => viewer.setAnalysisMarks(null);
  }, [viewer, shown]);
  return (
    <>
      <Section title="interf.check" icon="interference">
        <ChoiceField<InterferenceScope>
          label="interf.scopeComponents"
          value={page.scope}
          options={SCOPE_OPTIONS}
          change={(scope) => change({ ...page, scope })}
        />
        {page.scope === 'selected' && (
          <ComponentBox
            field={CHECKED_FIELD}
            label="interf.components"
            hint="interf.pickComponents"
            names={page.components}
            remove={(name) => change({ ...page, components: page.components.filter((other) => other !== name) })}
          />
        )}
        {CHECK_OPTIONS.map(([option, label]) => (
          <CheckField
            key={option}
            label={label}
            checked={page.options[option]}
            change={(on) => change({ ...page, options: { ...page.options, [option]: on } })}
          />
        ))}
        <div className="pm-buttons">
          <button
            type="button"
            className="pm-btn"
            disabled={checkedScope(page) === null || check?.pending === true}
            onClick={() => void calculateInterference(app, page)}
          >
            {t('interf.calculate')}
          </button>
        </div>
      </Section>
      <div className="pm-sec-body" aria-live="polite" aria-busy={check?.pending === true}>
        {check?.pending === true && <p className="evaluate-hint">{t('interf.pending')}</p>}
        {check !== null && !check.pending && answer === null && (
          <p className="evaluate-hint">{t('interf.unavailable')}</p>
        )}
        {answer !== null && view !== null && (
          <InterferenceList
            pairs={answer.pairs}
            solids={answer.solids.length}
            contacts={check?.options.contacts === true}
            label={(pair) =>
              t('interf.pair', {
                a: solidText(pair.a, answer.solids, view, t, nameOf),
                b: solidText(pair.b, answer.solids, view, t, nameOf),
              })
            }
            pairKey={(pair) => JSON.stringify([pair.a, pair.b])}
            chosen={chosen}
            choose={(pair) => change({ ...page, chosen: pair })}
          />
        )}
        {chosen !== null && shown === null && <p className="evaluate-hint">{t('interf.regionPending')}</p>}
      </div>
    </>
  );
}

/** The value of a choice the kernel makes as the references lie. */
const AUTO = 'auto';

/** The alignments of a mate, the kernel's choice first. */
const ALIGNMENT_OPTIONS: readonly ChoiceOption<AlignmentView | typeof AUTO>[] = [
  { value: AUTO, label: 'mate.alignment.auto' },
  { value: 'aligned', label: 'mate.alignment.aligned' },
  { value: 'antiAligned', label: 'mate.alignment.antiAligned' },
];

/** The sides of a distance, the kernel's choice first. */
const DISTANCE_SIDE_OPTIONS: readonly ChoiceOption<SideView | typeof AUTO>[] = [
  { value: AUTO, label: 'mate.side.auto' },
  { value: 'positive', label: 'mate.side.positive' },
  { value: 'negative', label: 'mate.side.negative' },
];

/** The sides of a tangency of round faces, the kernel's choice first. */
const TANGENT_SIDE_OPTIONS: readonly ChoiceOption<SideView | typeof AUTO>[] = [
  { value: AUTO, label: 'mate.side.auto' },
  { value: 'positive', label: 'mate.tangent.outside' },
  { value: 'negative', label: 'mate.tangent.inside' },
];

/**
 * The mate of the page as the kernel completed it in the last preview, or as it is stored before one: the edited
 * mate by its name; a new mate is the last of the assembly's mates, as the kernel adds it after the others.
 */
function completedMate(
  page: AssemblyPage & { kind: 'mate' },
  assembly: AssemblyDocument | null,
): Revived<MateView> | null {
  const mates = assembly?.placed?.mates ?? (page.target === null ? null : assembly?.view.mates) ?? null;
  if (mates === null) {
    return null;
  }
  return (page.target === null ? mates.at(-1) : mates.find((mate) => mate.name === page.target)) ?? null;
}

/** The modes of the place of a path mate's point, the free one first. */
const PATH_MODE_OPTIONS: readonly ChoiceOption<AlongView['type']>[] = [
  { value: 'free', label: 'mate.mode.free' },
  { value: 'distance', label: 'mate.mode.distance' },
  { value: 'share', label: 'mate.mode.share' },
];

/** The modes of the place of a slot's pin, the free one first. */
const SLOT_MODE_OPTIONS: readonly ChoiceOption<AlongView['type']>[] = [
  { value: 'free', label: 'mate.mode.free' },
  { value: 'distance', label: 'mate.mode.slotDistance' },
  { value: 'share', label: 'mate.mode.share' },
];

/**
 * The fields of a place along a path or a slot: its mode with the labels of `modes`, and the distance or the share of
 * the mode.
 */
function AlongFields({
  along,
  modes,
  change,
}: {
  readonly along: Revived<AlongView>;
  readonly modes: readonly ChoiceOption<AlongView['type']>[];
  readonly change: (next: Revived<AlongView>) => void;
}) {
  return (
    <>
      <ChoiceField
        label="mate.mode"
        value={along.type}
        options={modes}
        change={(mode) => change(along.type === mode ? along : newAlong(mode))}
      />
      {along.type === 'distance' && (
        <MeasureField
          label="mate.distance"
          unit="length"
          range="nonNegative"
          value={along.distance}
          change={(distance) => change({ type: 'distance', distance })}
        />
      )}
      {along.type === 'share' && (
        <MeasureField
          label="mate.share"
          unit="percent"
          range="share"
          value={along.share}
          change={(share) => change({ type: 'share', share })}
        />
      )}
    </>
  );
}

/** The field of whether a coupling of turns or travels goes the other way. */
function ReverseField({ checked, change }: { readonly checked: boolean; readonly change: (next: boolean) => void }) {
  return <CheckField label="mate.reverse" checked={checked} change={change} />;
}

/** The value of a distance or an angle of a kind, none for another kind. */
function measureOf(kind: MateKindDraft): number | null {
  switch (kind.type) {
    case 'distance':
      return kind.distance;
    case 'angle':
      return kind.angle;
    case 'coincident':
    case 'concentric':
    case 'lock':
    case 'parallel':
    case 'perpendicular':
    case 'tangent':
    case 'symmetric':
    case 'width':
    case 'profileCentre':
    case 'path':
    case 'linearCoupler':
    case 'hinge':
    case 'slot':
    case 'cam':
    case 'gear':
    case 'rackPinion':
    case 'screw':
    case 'universalJoint':
      return null;
  }
}

/**
 * The fields of the values of a kind other than a distance or an angle: the offset of a profile centre, the mode and
 * the place of a path or a slot, the ratio of a linear coupler or a gear, the distance per revolution of a rack and
 * pinion, the pitch of a screw, whether a coupling is reversed, the limits of a hinge's angle between its stops (with
 * both stops picked) and the alignment of its planes; none for another kind. `completed` is the mate as the kernel
 * completed it, which names the alignment of a hinge's planes the kernel chose.
 */
function KindValues({
  draft,
  setDraft,
  completed,
}: {
  readonly draft: MateDraft;
  readonly setDraft: (next: MateDraft) => void;
  readonly completed: Revived<MateSpec> | null;
}) {
  const { kind } = draft;
  switch (kind.type) {
    case 'profileCentre':
      return (
        <MeasureField
          label="mate.offset"
          unit="length"
          range="any"
          value={kind.offset}
          change={(offset) => setDraft({ ...draft, kind: { ...kind, offset } })}
        />
      );
    case 'path':
      return (
        <AlongFields
          along={kind.along}
          modes={PATH_MODE_OPTIONS}
          change={(along) => setDraft({ ...draft, kind: { ...kind, along } })}
        />
      );
    case 'slot':
      return (
        <AlongFields
          along={kind.along}
          modes={SLOT_MODE_OPTIONS}
          change={(along) => setDraft({ ...draft, kind: { ...kind, along } })}
        />
      );
    case 'gear':
      return (
        <>
          <MeasureField
            label="mate.ratio"
            unit="factor"
            range="positive"
            value={kind.ratio}
            change={(ratio) => setDraft({ ...draft, kind: { ...kind, ratio } })}
          />
          <ReverseField
            checked={kind.reverse}
            change={(reverse) => setDraft({ ...draft, kind: { ...kind, reverse } })}
          />
        </>
      );
    case 'rackPinion':
      return (
        <>
          <MeasureField
            label="mate.perRev"
            unit="length"
            range="positive"
            value={kind.perRevolution}
            change={(perRevolution) => setDraft({ ...draft, kind: { ...kind, perRevolution } })}
          />
          <ReverseField
            checked={kind.reverse}
            change={(reverse) => setDraft({ ...draft, kind: { ...kind, reverse } })}
          />
        </>
      );
    case 'screw':
      return (
        <>
          <MeasureField
            label="mate.pitch"
            unit="length"
            range="positive"
            value={kind.pitch}
            change={(pitch) => setDraft({ ...draft, kind: { ...kind, pitch } })}
          />
          <ReverseField
            checked={kind.reverse}
            change={(reverse) => setDraft({ ...draft, kind: { ...kind, reverse } })}
          />
        </>
      );
    case 'hinge': {
      const chosen = completed?.kind.type === 'hinge' ? completed.kind.planes : null;
      const stopped = kind.a3 !== null && kind.b3 !== null;
      const { limits } = draft;
      return (
        <>
          {(kind.planes !== null || chosen !== null) && (
            <ChoiceField
              label="mate.planes"
              value={kind.planes ?? AUTO}
              options={ALIGNMENT_OPTIONS}
              change={(value) => setDraft({ ...draft, kind: { ...kind, planes: value === AUTO ? null : value } })}
            />
          )}
          {stopped && (
            <CheckField
              label="mate.limit"
              checked={limits !== null}
              change={(checked) => setDraft({ ...draft, limits: checked ? [0, Math.PI] : null })}
            />
          )}
          {stopped && limits !== null && (
            <>
              <MeasureField
                label="mate.min"
                unit="angle"
                range="nonNegative"
                value={limits[0]}
                change={(min) => setDraft({ ...draft, limits: [min, limits[1]] })}
              />
              <MeasureField
                label="mate.max"
                unit="angle"
                range="nonNegative"
                value={limits[1]}
                change={(max) => setDraft({ ...draft, limits: [limits[0], max] })}
              />
            </>
          )}
        </>
      );
    }
    case 'linearCoupler':
      return (
        <MeasureField
          label="mate.ratio"
          unit="factor"
          range="any"
          value={kind.ratio}
          change={(ratio) => setDraft({ ...draft, kind: { ...kind, ratio } })}
        />
      );
    case 'coincident':
    case 'concentric':
    case 'lock':
    case 'parallel':
    case 'perpendicular':
    case 'tangent':
    case 'distance':
    case 'angle':
    case 'symmetric':
    case 'width':
    case 'cam':
    case 'universalJoint':
      return null;
  }
}

/**
 * Mate: the group and the kind, a box for every role of the kind, the distance or the angle with its limits and the
 * other values of the kind, and the alignment and side, chosen by the kernel as the references lie unless the user
 * chooses them. Every change with the required roles filled is previewed.
 */
function MatePage({ page }: { readonly page: AssemblyPage & { kind: 'mate' } }) {
  const t = useTranslate();
  const { app } = useUiContext();
  const change = useChange();
  const assembly = useAppState((state) => state.assembly);
  const { target, draft } = page;
  const setDraft = (next: MateDraft) => change({ ...page, draft: next });
  // The preview follows what the mate is to be, not what else the page holds.
  useEffect(() => {
    const request = matePreviewRequest(matePage(target, draft));
    if (request !== null) {
      void app.actions.placeRequest(request, 'previewMate');
    }
  }, [app, target, draft]);
  // A new pair of references: the kernel says which kinds it supports, and the answer goes into the page as it is then.
  const { a, b } = draft;
  useEffect(() => {
    if (a === null || b === null) {
      return;
    }
    void app.actions.mateKinds(a, b).then((answer) => {
      const { mode } = app.store.getState();
      if (answer !== null && mode.kind === 'assembly') {
        const answered = withMateKinds(mode.page, a, b, answer);
        if (answered !== mode.page) {
          app.actions.setAssemblyPage(answered);
        }
      }
    });
  }, [app, a, b]);
  const group = MATE_KIND_GROUPS[draft.kind.type];
  const groups = offeredMateGroups(page).map((value) => ({ value, label: `mate.group.${value}` }) as const);
  const kinds = offeredMateKinds(page)
    .filter((kind) => MATE_KIND_GROUPS[kind] === group)
    .map((kind) => ({ value: kind, label: `mate.kind.${kind}` }) as const);
  const reference = (chosen: Revived<MateReferenceView>) =>
    assembly === null ? '' : mateReferenceText(assembly, chosen, t);
  const completed = completedMate(page, assembly)?.spec ?? null;
  const measure = measureOf(draft.kind);
  const unit = draft.kind.type === 'angle' ? 'angle' : 'length';
  const setMeasure = (value: number) =>
    setDraft({
      ...draft,
      kind: draft.kind.type === 'angle' ? { type: 'angle', angle: value } : { type: 'distance', distance: value },
    });
  const sides = draft.kind.type === 'tangent' ? TANGENT_SIDE_OPTIONS : DISTANCE_SIDE_OPTIONS;
  return (
    <>
      <Section title="mate.references" icon={MATE_KIND_ICONS[draft.kind.type]}>
        <ChoiceField
          label="mate.group"
          value={group}
          options={groups}
          change={(chosen) => setDraft(withMateGroup(page, chosen))}
        />
        <ChoiceField
          label="mate.type"
          value={draft.kind.type}
          options={kinds}
          change={(kind) => setDraft(withMateKind(draft, kind))}
        />
        {mateRoles(draft.kind.type).map((role) => {
          const held = roleReferences(draft, role.field);
          return (
            <ChoiceBox
              key={role.field}
              field={role.field}
              label={role.label}
              hint={role.hint}
              texts={held.map(reference)}
              remove={(index) =>
                setDraft(
                  withRoleReferences(
                    draft,
                    role.field,
                    held.filter((_, other) => other !== index),
                  ),
                )
              }
            />
          );
        })}
        <KindValues draft={draft} setDraft={setDraft} completed={completed} />
        {(draft.alignment !== null || completed?.alignment != null) && (
          <ChoiceField
            label="mate.alignment"
            value={draft.alignment ?? AUTO}
            options={ALIGNMENT_OPTIONS}
            change={(value) => setDraft({ ...draft, alignment: value === AUTO ? null : value })}
          />
        )}
        {(draft.side !== null || completed?.side != null) && (
          <ChoiceField
            label="mate.side"
            value={draft.side ?? AUTO}
            options={sides}
            change={(value) => setDraft({ ...draft, side: value === AUTO ? null : value })}
          />
        )}
      </Section>
      {measure !== null && (
        <Section title={draft.kind.type === 'angle' ? 'mate.angle' : 'mate.distance'} icon="dimension">
          <MeasureField
            label={draft.kind.type === 'angle' ? 'mate.angle' : 'mate.distance'}
            unit={unit}
            range="nonNegative"
            value={measure}
            change={setMeasure}
          />
          <CheckField
            label="mate.limit"
            checked={draft.limits !== null}
            change={(checked) => setDraft({ ...draft, limits: checked ? [measure, measure] : null })}
          />
          {draft.limits !== null && (
            <>
              <MeasureField
                label="mate.min"
                unit={unit}
                range="nonNegative"
                value={draft.limits[0]}
                change={(min) => setDraft({ ...draft, limits: [min, draft.limits?.[1] ?? min] })}
              />
              <MeasureField
                label="mate.max"
                unit={unit}
                range="nonNegative"
                value={draft.limits[1]}
                change={(max) => setDraft({ ...draft, limits: [draft.limits?.[0] ?? max, max] })}
              />
            </>
          )}
        </Section>
      )}
    </>
  );
}
