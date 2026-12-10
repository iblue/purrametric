// Interference detection of a part: which solids of the applied part share volume, with the volume each pair shares,
// and on request where solids touch. The kernel classifies and measures; this panel chooses the solids and the option,
// asks on Calculate, lists the pairs by how they meet, and for the chosen pair draws the region the kernel sends while
// the rest of the model fades.
import type {
  BodyPairView,
  ContactView,
  InterferenceRegionView,
  NameId,
  RegionMeshView,
  Revived,
} from '@purrametric/protocol';
import { bodiesOf, type EvaluationQuery } from '@purrametric/store';
import type { AnalysisMarks, MarkArea, MarkStyle, Rgba } from '@purrametric/viewer/api';
import { type ReactNode, useEffect, useMemo, useState } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { CheckField, Section } from '../../features/fields';
import { errorMessage, type NameTextOf, requestErrorMessage } from '../../i18n/errors';
import { formatMeasures, type Locale, type Translate } from '../../i18n/i18n';
import { MessageText } from '../MessageText';
import { EvaluateFrame, SegmentedField, SelectHint } from './EvaluateFrame';
import { pointsOf } from './marks';

/** Which solids are checked: every solid of the applied part, or the bodies owning the selection. */
type Scope = 'all' | 'selected';

/** The colour of the region two solids share: red, translucent where nothing lies in front of it. */
const SHARED_COLOR: Rgba = [0.86, 0.13, 0.13, 0.8];

/** The colour of where two solids touch: amber, apart from the red of what they share. */
const CONTACT_COLOR: Rgba = [0.95, 0.6, 0.05, 0.9];

/** The width of a curve along which two solids touch, in CSS pixels: wider than the model's edges it lies on. */
const CONTACT_LINE_PX = 3.5;

/** The diameter of a point where two solids touch, in CSS pixels. */
const CONTACT_POINT_PX = 9;

/** The curves where two solids touch, seen faintly through the faces in front of them. */
const CONTACT_LINE: MarkStyle = { color: CONTACT_COLOR, width: CONTACT_LINE_PX, behind: 'faint' };

/** The points where two solids touch, seen faintly through the faces in front of them. */
const CONTACT_POINT: MarkStyle = { color: CONTACT_COLOR, width: CONTACT_POINT_PX, behind: 'faint' };

/** The pairs of an answer by how they meet, each group in the order of the answer. */
interface PairGroups {
  readonly interferences: readonly Revived<BodyPairView>[];
  readonly contacts: readonly Revived<BodyPairView>[];
  readonly undecided: readonly Revived<BodyPairView>[];
}

/** The pairs of an answer by how they meet. */
export function pairGroups(pairs: readonly Revived<BodyPairView>[]): PairGroups {
  return {
    interferences: pairs.filter((pair) => pair.meeting.type === 'interference'),
    contacts: pairs.filter((pair) => pair.meeting.type === 'contact'),
    undecided: pairs.filter((pair) => pair.meeting.type === 'undecided'),
  };
}

/**
 * The marks of the region of a pair: the faces of what both share in red, translucent and seen faintly through the
 * two solids, which enclose it; the faces, curves and points where they touch in amber.
 */
export function regionMarks(region: Revived<InterferenceRegionView>): AnalysisMarks {
  return {
    lines: region.curves.map((curve) => ({ points: pointsOf(curve), style: CONTACT_LINE })),
    points: pointsOf(region.points).map((point) => ({ point, style: CONTACT_POINT })),
    areas: [
      ...region.shared.map((mesh) => regionArea(mesh, SHARED_COLOR)),
      ...region.areas.map((mesh) => regionArea(mesh, CONTACT_COLOR)),
    ],
  };
}

/** The mesh of faces of a region as an area of the marks in `color`, seen faintly through the faces in front of it. */
function regionArea(mesh: Revived<RegionMeshView>, color: Rgba): MarkArea {
  return { positions: mesh.positions, normals: mesh.normals, triangles: mesh.triangles, color, behind: 'faint' };
}

/** Where two solids touch, with the measure of its kind. */
function contactText(contact: Revived<ContactView>, locale: Locale, t: Translate): string {
  const number = (value: number) => formatMeasures(locale, [value]).join('');
  switch (contact.type) {
    case 'point':
      return t('interf.contact.point');
    case 'curve':
      return t('interf.contact.curve', { length: number(contact.length) });
    case 'area':
      return t('interf.contact.area', { area: number(contact.area) });
  }
}

/** What a row says of how its pair meets: the volume shared, where it touches, or why it is undecided. */
function meetingText(pair: Revived<BodyPairView>, locale: Locale, t: Translate, nameOf: NameTextOf): ReactNode {
  const meeting = pair.meeting;
  switch (meeting.type) {
    case 'interference':
      return t('interf.volume', { volume: formatMeasures(locale, [meeting.volume]).join('') });
    case 'contact':
      return contactText(meeting.contact, locale, t);
    case 'undecided':
      return <MessageText message={errorMessage(locale, meeting.error, nameOf)} />;
  }
}

/** Whether a row shows the pair of `a` and `b`. */
function isPair(pair: Revived<BodyPairView>, chosen: readonly [NameId, NameId] | null): boolean {
  return chosen !== null && pair.a === chosen[0] && pair.b === chosen[1];
}

/** Properties of the table of a group of pairs. */
interface PairTableProps {
  readonly caption: string;
  readonly pairs: readonly Revived<BodyPairView>[];
  readonly chosen: readonly [NameId, NameId] | null;
  readonly choose: (pair: readonly [NameId, NameId] | null) => void;
}

/** A group of pairs: a row per pair, the two solids and how they meet; a click chooses the pair or lets it go. */
function PairTable({ caption, pairs, chosen, choose }: PairTableProps) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  return (
    <table className="interference-table">
      <caption>{caption}</caption>
      <tbody>
        {pairs.map((pair) => (
          <tr
            key={`${pair.a}-${pair.b}`}
            aria-selected={isPair(pair, chosen)}
            onClick={() => choose(isPair(pair, chosen) ? null : [pair.a, pair.b])}
          >
            <th scope="row">{t('interf.pair', { a: nameOf(pair.a), b: nameOf(pair.b) })}</th>
            <td className={pair.meeting.type === 'undecided' ? 'interference-problem' : undefined}>
              {meetingText(pair, locale, t, nameOf)}
            </td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/**
 * The Evaluate tool Interference Detection of a part. Calculate checks every solid of the applied part (its sheets
 * passed over) or the bodies owning the selection, listing contacts too if asked. The list is of the part as it was
 * when asked: once the part changes it is gone until Calculate asks again. A chosen row shows the region of its pair,
 * the rest of the model faded; closing the panel drops the list and the region.
 */
export function InterferencePanel() {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const viewer = useUi((state) => state.viewer);
  const nameOf = useNameLabel();
  const { app, ui } = useUiContext();
  const [scope, setScope] = useState<Scope>('all');
  const [contacts, setContacts] = useState(false);
  const [chosen, setChosen] = useState<readonly [NameId, NameId] | null>(null);
  const part = useAppState((state) => state.part);
  // The part as it was when Calculate was pressed: the answer holds it, a changed part makes the answer stale.
  const [askedOf, setAskedOf] = useState<typeof part>(null);
  const selected = useAppState(
    useShallow((state) => {
      const owning = new Set(state.selection.flatMap((name) => [...bodiesOf(state.views.Main, name)]));
      return state.views.Main.bodies.filter((body) => owning.has(body.name)).map((body) => body.name);
    }),
  );
  const ready = useAppState((state) => state.connection.status === 'ready' && state.mode.kind === 'model');
  const bodies = useAppState((state) => state.views.Main.bodies);
  const check = useAppState((state) => state.evaluations.interference);
  const region = useAppState((state) => state.evaluations.interferenceRegion);
  const query = useMemo(
    (): EvaluationQuery<'interference'> | null =>
      !ready || part === null || (scope === 'selected' && selected.length === 0)
        ? null
        : { type: 'interference', bodies: scope === 'all' ? [] : selected, contacts },
    [ready, part, scope, selected, contacts],
  );
  useEffect(() => () => void app.actions.evaluate('interference', null), [app]);
  // The first render after a change of the part must not show the answer for the part before.
  const current = askedOf !== null && askedOf === part ? check : null;
  const answer = current !== null && !current.pending ? (current.value?.interference ?? null) : null;
  const groups = useMemo(() => pairGroups(answer?.pairs ?? []), [answer]);
  const shown = answer?.pairs.some((pair) => isPair(pair, chosen)) === true ? chosen : null;
  const regionQuery = useMemo(
    (): EvaluationQuery<'interferenceRegion'> | null =>
      shown === null ? null : { type: 'interferenceRegion', a: shown[0], b: shown[1], quality: null },
    [shown],
  );
  useEffect(() => {
    void app.actions.evaluate('interferenceRegion', regionQuery);
    return () => void app.actions.evaluate('interferenceRegion', null);
  }, [app, regionQuery]);
  const regionValue = region !== null && region.query === regionQuery ? (region.value?.region ?? null) : null;
  useEffect(() => {
    if (viewer === null || regionValue === null) {
      return undefined;
    }
    viewer.setAnalysisMarks(regionMarks(regionValue));
    return () => viewer.setAnalysisMarks(null);
  }, [viewer, regionValue]);
  // The two solids of the chosen pair show as they are, the rest of the model fades.
  const focus = useMemo(
    () => (shown === null ? null : bodies.filter((body) => shown.includes(body.name)).flatMap((body) => body.faces)),
    [bodies, shown],
  );
  useEffect(() => {
    ui.setState({ evaluateFocus: focus });
    return () => ui.setState({ evaluateFocus: null });
  }, [ui, focus]);
  return (
    <EvaluateFrame icon="interference" title="command.interference">
      <Section title="interf.check">
        <SegmentedField<Scope>
          value={scope}
          options={[
            { value: 'all', label: 'interf.scope.all' },
            { value: 'selected', label: 'interf.scope.selected' },
          ]}
          change={setScope}
          stacked
          label="interf.scope"
        />
        {scope === 'selected' && selected.length === 0 && <SelectHint text="interf.pickBodies" />}
        <CheckField label="interf.option.contacts" checked={contacts} change={setContacts} />
        <div className="pm-buttons">
          <button
            type="button"
            className="pm-btn"
            disabled={query === null}
            onClick={() => {
              setChosen(null);
              setAskedOf(part);
              void app.actions.evaluate('interference', query);
            }}
          >
            {t('interf.calculate')}
          </button>
        </div>
      </Section>
      <div aria-live="polite" aria-busy={current?.pending === true}>
        {current?.pending === true && <p className="evaluate-hint">{t('interf.pending')}</p>}
        {current?.error && (
          <p className="evaluate-problem" role="alert">
            <MessageText message={requestErrorMessage(locale, current.error, nameOf)} />
          </p>
        )}
        {current !== null && !current.pending && current.error === null && answer === null && (
          <p className="evaluate-hint">{t('interf.unavailable')}</p>
        )}
        {answer !== null && (
          <>
            {groups.interferences.length === 0 ? (
              <p className="evaluate-hint">{t('interf.none', { count: answer.solids.length })}</p>
            ) : (
              <PairTable
                caption={t('interf.group.interferences', { count: groups.interferences.length })}
                pairs={groups.interferences}
                chosen={shown}
                choose={setChosen}
              />
            )}
            {current?.query.contacts === true && groups.contacts.length === 0 && (
              <p className="evaluate-hint">{t('interf.noContacts')}</p>
            )}
            {groups.contacts.length !== 0 && (
              <PairTable
                caption={t('interf.group.contacts', { count: groups.contacts.length })}
                pairs={groups.contacts}
                chosen={shown}
                choose={setChosen}
              />
            )}
            {groups.undecided.length !== 0 && (
              <PairTable
                caption={t('interf.group.undecided', { count: groups.undecided.length })}
                pairs={groups.undecided}
                chosen={shown}
                choose={setChosen}
              />
            )}
          </>
        )}
        {shown !== null && region?.pending === true && <p className="evaluate-hint">{t('interf.regionPending')}</p>}
        {shown !== null && region?.error && (
          <p className="evaluate-problem" role="alert">
            <MessageText message={requestErrorMessage(locale, region.error, nameOf)} />
          </p>
        )}
      </div>
    </EvaluateFrame>
  );
}
