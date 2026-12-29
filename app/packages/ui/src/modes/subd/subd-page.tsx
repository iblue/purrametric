// The page of the feature settings while a cage is open: first why the last request or the conversion failed (its elements
// are highlighted while the pointer is over the message), then the settings of the handle on the selection or the page of
// the chosen tool. Below them, folded until the user opens them: the selection as counts per kind with the kinds a click
// selects, the matches, the display with the option of the feature, and what Check finds. The commands that end the mode
// are the buttons of its head.
import type { Revived, SubdElement, SubdFindingsView, SubdKind, SubdMatchView } from '@purrametric/protocol';
import { selectedOfKind, type SubdDisplay, type SubdRefusal, type SubdState } from '@purrametric/store';

import { commandById } from '../../commands/registry';
import { commandAction, ErrorBox, PageHeader } from '../../components/PageHeader';
import { useCommandContext } from '../../components/use-commands';
import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { CheckField, ChoiceField, type ChoiceOption, ObjectList, Section, ValueRow } from '../../features/fields';
import { requestErrorMessage } from '../../i18n/errors';
import { Icon } from '../../icons';
import type { ModePageProps } from '../mode';
import { HandleSection } from './handle-section';
import { ToolSection } from './tool-page';

/** The kinds of elements, in the order the page lists them, with the key of the field that switches the kind. */
const KINDS: readonly { readonly kind: SubdKind; readonly key: 'vertices' | 'edges' | 'faces' }[] = [
  { kind: 'vertex', key: 'vertices' },
  { kind: 'edge', key: 'edges' },
  { kind: 'face', key: 'faces' },
];

const DISPLAYS: readonly ChoiceOption<SubdDisplay>[] = [
  { value: 'box', label: 'subd.display.box' },
  { value: 'both', label: 'subd.display.both' },
  { value: 'smooth', label: 'subd.display.smooth' },
];

const FACES: readonly ChoiceOption<SubdState['facesOption']>[] = [
  { value: 'merged', label: 'subd.faces.merged' },
  { value: 'perCageFace', label: 'subd.faces.perCageFace' },
];

/** The selection as counts per kind, with the switches of the kinds a click selects. */
function SelectionSection({ open }: { readonly open: SubdState }) {
  const t = useTranslate();
  const { app } = useUiContext();
  return (
    <Section title="subd.selection" icon="select" closed>
      {KINDS.map(({ kind, key }) => (
        <div className="pm-row" key={kind}>
          <span className="pm-label">
            <CheckField
              label={`subd.kinds.${key}`}
              checked={open.kinds[key]}
              change={(on) => app.actions.setSubdKinds({ ...open.kinds, [key]: on })}
            />
          </span>
          <span className="pm-field">
            {t(`subd.count.${kind}.${selectedOfKind(open.selection, kind).length === 1 ? 'one' : 'other'}`, {
              count: selectedOfKind(open.selection, kind).length,
            })}
          </span>
        </div>
      ))}
    </Section>
  );
}

/** The elements of a list as buttons that select them and highlight them while the pointer is over. */
function FoundList({ label, found }: { readonly label: string; readonly found: readonly Revived<SubdElement>[] }) {
  const { app } = useUiContext();
  if (found.length === 0) {
    return null;
  }
  return (
    <button
      type="button"
      className="pm-btn"
      onPointerEnter={() => app.actions.setSubdHover(found)}
      onPointerLeave={() => app.actions.setSubdHover([])}
      onClick={() => app.actions.setSubdSelection(found)}
    >
      <Icon name="select" />
      {label}
    </button>
  );
}

/** What Check found with its elements: each list can be selected. */
function Checked({ findings }: { readonly findings: Revived<SubdFindingsView> }) {
  const t = useTranslate();
  return (
    <div className="pm-buttons">
      <FoundList
        label={t('subd.findings.selectIrregular')}
        found={findings.irregularVertices.map((entry) => entry.vertex)}
      />
      <FoundList label={t('subd.findings.selectNonQuad')} found={findings.nonQuadFaces} />
      <FoundList label={t('subd.findings.selectAutomaticCorners')} found={findings.automaticCorners} />
      <FoundList
        label={t('subd.findings.selectCornerFrames')}
        found={findings.cornerFrames.map((entry) => entry.vertex)}
      />
    </div>
  );
}

/**
 * The findings of the cage as the last view counted them, and the button that checks with the elements. A check opens the
 * section to show what it found; the next edit, which makes that void, folds it.
 */
function FindingsSection({ open }: { readonly open: SubdState }) {
  const t = useTranslate();
  const context = useCommandContext();
  const { findings } = open;
  return (
    <Section
      key={open.checked === null ? 'counted' : 'checked'}
      title="subd.findings"
      icon="subdCheck"
      closed={open.checked === null}
    >
      <ValueRow
        label="subd.findings.irregular"
        value={t('subd.findings.irregularValue', {
          count: findings.irregularVertices,
          valence: findings.highestValence,
        })}
      />
      <ValueRow label="subd.findings.nonQuad" value={String(findings.nonQuadFaces)} />
      <ValueRow label="subd.findings.boundaryLoops" value={String(findings.boundaryLoops)} />
      <ValueRow label="subd.findings.automaticCorners" value={String(findings.automaticCorners)} />
      <ValueRow label="subd.findings.cornerFrames" value={String(findings.cornerFrames)} />
      <ValueRow label="subd.findings.refused" value={t(findings.refused ? 'common.yes' : 'common.no')} />
      <div className="pm-buttons">
        <button type="button" className="pm-btn" onClick={() => commandById('subd.check').run(context)}>
          <Icon name="subdCheck" />
          {t('subd.cmd.check')}
        </button>
      </div>
      {open.checked !== null && <Checked findings={open.checked} />}
    </Section>
  );
}

/** The vertices of a match as elements of the cage, in the order of its chain. */
function chainOf(match: Revived<SubdMatchView>): readonly Revived<SubdElement>[] {
  return match.chain.map((number) => ({ kind: 'vertex', number, image: 0 }));
}

/**
 * A key for each match: what it is made of, and for a match equal to an earlier one its number among them. A match has no
 * identity of its own beyond its place in the list, which changes when one is removed.
 */
function matchKeys(matches: readonly Revived<SubdMatchView>[]): readonly string[] {
  const seen = new Map<string, number>();
  return matches.map((match) => {
    const made = `${match.chain.join(',')}|${match.target.join(',')}|${match.continuity}`;
    const earlier = seen.get(made) ?? 0;
    seen.set(made, earlier + 1);
    return `${made}|${earlier}`;
  });
}

/**
 * The matches the feature keeps: for each its chain, its continuity and its target, with the button that removes it as
 * one step of the history. The pointer over an entry highlights its chain in the cage and its target in the model.
 */
function MatchesSection({ open }: { readonly open: SubdState }) {
  const t = useTranslate();
  const { app } = useUiContext();
  if (open.matches.length === 0) {
    return null;
  }
  const keys = matchKeys(open.matches);
  return (
    <Section title="subd.matches" icon="subdMatch" closed>
      {open.matches.map((match, index) => (
        <div
          key={keys[index]}
          className="pm-selitem"
          data-match={index}
          onPointerEnter={() => {
            app.actions.setSubdHover(chainOf(match));
            app.actions.setHover(match.target[0] ?? null);
          }}
          onPointerLeave={() => {
            app.actions.setSubdHover([]);
            app.actions.setHover(null);
          }}
        >
          <span>
            {t('subd.matches.chain', { chain: match.chain.join(', ') })}
            {' · '}
            {t(`subd.matches.${match.continuity}`)}
          </span>
          <ObjectList label="subd.matches.target" names={match.target} empty="subd.matches.target" />
          <button
            type="button"
            className="pm-x"
            title={t('subd.matches.remove')}
            aria-label={t('subd.matches.remove')}
            onClick={() => {
              app.actions.setSubdHover([]);
              app.actions.setHover(null);
              void app.actions.removeSubdMatch(index);
            }}
          >
            {t('pm.removeSymbol')}
          </button>
        </div>
      ))}
    </Section>
  );
}

/** The reason of the last refusal or of the failed conversion; the pointer over it highlights its elements. */
function Failure({ error }: { readonly error: SubdRefusal }) {
  const locale = useUi((state) => state.locale);
  const nameLabel = useNameLabel();
  const { app } = useUiContext();
  return (
    <div
      onPointerEnter={() => app.actions.setSubdHover(error.type === 'subd' ? error.error.elements : [])}
      onPointerLeave={() => app.actions.setSubdHover([])}
    >
      <ErrorBox message={requestErrorMessage(locale, error, nameLabel)} />
    </div>
  );
}

/** What the page shows first: the chosen tool, the handle on the selection, or how to begin. */
function FirstSection({ open }: { readonly open: SubdState }) {
  const t = useTranslate();
  if (open.tool !== null) {
    return <ToolSection open={{ ...open, tool: open.tool }} />;
  }
  if (open.selection.size > 0) {
    return <HandleSection />;
  }
  return (
    <Section title="subd.tool" icon="subd">
      <div className="pm-note">{t('subd.hint.chooseTool')}</div>
    </Section>
  );
}

/** The page of the open cage. */
export function SubdColumn({ confirmation }: ModePageProps) {
  const nameLabel = useNameLabel();
  const context = useCommandContext();
  const { app } = useUiContext();
  const open = useAppState((state) => state.subd);
  if (open === null || confirmation === null) {
    return null;
  }
  const cages = context.state.part?.features.find((feature) => feature.name === open.feature)?.optimizationCages;
  const { mode } = context.state;
  const failure: SubdRefusal | null =
    open.refusal ?? (open.error === null ? null : { type: 'subd', error: open.error });
  return (
    <>
      <PageHeader
        icon="subd"
        title={nameLabel(open.feature)}
        ok={commandAction(context, confirmation.ok)}
        cancel={commandAction(context, confirmation.cancel)}
      />
      {failure !== null && <Failure error={failure} />}
      {cages?.thickness && mode.kind === 'subd' && (
        <div className="pm-note">{context.t(mode.thickness ? 'opt.editThickness' : 'opt.editProfile')}</div>
      )}
      <FirstSection open={open} />
      <SelectionSection open={open} />
      <MatchesSection open={open} />
      <Section title="subd.display" icon="subdDisplayBoth" closed>
        <ChoiceField
          label="subd.display"
          value={open.display}
          options={DISPLAYS}
          change={(display) => app.actions.setSubdDisplay(display)}
        />
        {!cages && (
          <ChoiceField
            label="subd.faces"
            value={open.facesOption}
            options={FACES}
            change={(faces) => app.actions.setSubdFaces(faces)}
          />
        )}
      </Section>
      <FindingsSection open={open} />
    </>
  );
}
