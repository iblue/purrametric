// Interference detection of a part: which solids of the applied part share volume, with the volume each pair shares,
// and on request where solids touch. The kernel classifies and measures; this panel chooses the solids and the option,
// asks on Calculate, lists the pairs by how they meet, and for the chosen pair draws the region the kernel sends while
// the rest of the model fades.
import type { BodyPairView, Revived } from '@purrametric/protocol';
import { bodiesOf, type EvaluationQuery } from '@purrametric/store';
import { useEffect, useMemo, useState } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { CheckField, Section } from '../../features/fields';
import { requestErrorMessage } from '../../i18n/errors';
import { MessageText } from '../MessageText';
import { EvaluateFrame, SegmentedField, SelectHint } from './EvaluateFrame';
import { InterferenceList, regionMarks } from './InterferenceList';

/** Which solids are checked: every solid of the applied part, or the bodies owning the selection. */
type Scope = 'all' | 'selected';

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
  const [chosen, setChosen] = useState<Revived<BodyPairView> | null>(null);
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
  const shown = chosen !== null && answer?.pairs.includes(chosen) === true ? chosen : null;
  const regionQuery = useMemo(
    (): EvaluationQuery<'interferenceRegion'> | null =>
      shown === null ? null : { type: 'interferenceRegion', a: shown.a, b: shown.b, quality: null },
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
    () =>
      shown === null
        ? null
        : bodies.filter((body) => body.name === shown.a || body.name === shown.b).flatMap((body) => body.faces),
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
          <InterferenceList
            pairs={answer.pairs}
            solids={answer.solids.length}
            contacts={current?.query.contacts === true}
            label={(pair) => t('interf.pair', { a: nameOf(pair.a), b: nameOf(pair.b) })}
            pairKey={(pair) => `${pair.a}-${pair.b}`}
            chosen={shown}
            choose={setChosen}
          />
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
