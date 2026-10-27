// The part tests on the Debug tab: a button that runs every part test of the kernel (the first time on its own when
// the tests are shown), the form that keeps the open part as a new test, the tests grouped by their directory with
// verdict and time, and the details of the chosen test with the buttons that open its part and approve it. What the
// runner reports (names, descriptions, outcomes, failures, changes, figures) is shown as it is: debug tools are for
// developers and show what the kernel delivers raw; only their frame (titles, buttons, tooltips) comes from the i18n.
import type { PartTests, PartTestsError, PartTestsState } from '@purrametric/store';
import type { PartTestResult, TestOutcome, Verdict } from '@purrametric/protocol';
import { type ReactNode, useEffect, useState } from 'react';

import { usePartTestsState, useTranslate, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { Icon } from '../icons';

/** The key of the text of a verdict. */
const VERDICT_KEYS: Readonly<Record<Verdict, MessageKey>> = {
  unchanged: 'tests.verdict.unchanged',
  changed: 'tests.verdict.changed',
  failed: 'tests.verdict.failed',
};

/** The time of a test: the sum of the times of its features, in ms. */
function totalTime(test: PartTestResult): number {
  return test.times.reduce((sum, f) => sum + f.time, 0);
}

/** The directory of a test (its name up to the last `/`) and its own name after it. */
export function splitName(test: string): { readonly directory: string; readonly leaf: string } {
  const at = test.lastIndexOf('/');
  return at < 0 ? { directory: '', leaf: test } : { directory: test.slice(0, at), leaf: test.slice(at + 1) };
}

/** The tests grouped by their directory, in the order of the report (sorted by name). */
export function byDirectory(tests: readonly PartTestResult[]): [string, PartTestResult[]][] {
  const groups = new Map<string, PartTestResult[]>();
  for (const t of tests) {
    const { directory } = splitName(t.test);
    const group = groups.get(directory);
    if (group === undefined) {
      groups.set(directory, [t]);
    } else {
      group.push(t);
    }
  }
  return [...groups.entries()];
}

/** The outcome of a regeneration as the runner reports it. */
function outcomeText(outcome: TestOutcome): string {
  switch (outcome.type) {
    case 'built':
      return 'built';
    case 'featureFailed':
      return `featureFailed ${outcome.name} ${outcome.error}`;
    case 'bug':
      return `bug ${outcome.name} ${outcome.kind}`;
  }
}

/** Why the last request failed: the answer of the development server as it is, or a text of the frame. */
function ErrorLine({ error }: { readonly error: PartTestsError }) {
  const t = useTranslate();
  return <div className="debug-error">{error.kind === 'server' ? error.detail : t('tests.unsaved')}</div>;
}

/** The form that keeps the open part as a new test: its name (directory and name) and its description. */
function Draft({ state, tests }: { readonly state: PartTestsState; readonly tests: PartTests }) {
  const t = useTranslate();
  const [name, setName] = useState('');
  const [description, setDescription] = useState('');
  return (
    <form
      className="debug-section tests-draft"
      onSubmit={(event) => {
        event.preventDefault();
        void tests.actions.save(name.trim(), description.trim());
      }}
    >
      <h3 className="debug-heading">{t('tests.draftTitle')}</h3>
      <label className="tests-label">
        {t('tests.draftName')}
        <input
          className="tests-input"
          value={name}
          placeholder={t('tests.draftNamePlaceholder')}
          onChange={(event) => setName(event.target.value)}
        />
      </label>
      <label className="tests-label">
        {t('tests.draftDescription')}
        <textarea
          className="tests-input"
          rows={3}
          value={description}
          onChange={(event) => setDescription(event.target.value)}
        />
      </label>
      <div className="tests-hint">{t('tests.draftHint')}</div>
      <div className="tests-buttons">
        <button type="submit" className="tests-run" disabled={state.status === 'running' || name.trim() === ''}>
          <Icon name="save" />
          {t('tests.draftSave')}
        </button>
        <button type="button" className="tests-run" onClick={() => tests.actions.cancelDraft()}>
          {t('common.cancel')}
        </button>
      </div>
    </form>
  );
}

/** The button that runs the tests, and the line of the last run. */
function RunBar({ state, tests }: { readonly state: PartTestsState; readonly tests: PartTests }) {
  const t = useTranslate();
  const report = state.report;
  const count = (verdict: Verdict) => report?.tests.filter((r) => r.verdict === verdict).length ?? 0;
  return (
    <div className="debug-title tests-bar">
      <button
        className="tests-run"
        disabled={state.status === 'running'}
        title={t('tests.runTip')}
        onClick={() => void tests.actions.run()}
      >
        <Icon name="continue" />
        {t(state.status === 'running' ? 'tests.running' : 'tests.run')}
      </button>
      <div className="debug-status">
        {report === null ? (
          <div className="debug-state">{t('tests.none')}</div>
        ) : (
          <div className="debug-state">
            {t('tests.summary', {
              count: report.tests.length,
              unchanged: count('unchanged'),
              changed: count('changed'),
              failed: count('failed'),
            })}
          </div>
        )}
        {state.error !== null && <ErrorLine error={state.error} />}
      </div>
    </div>
  );
}

/** The tests of the report, grouped by directory; a click chooses one. */
function TestList({ state, tests }: { readonly state: PartTestsState; readonly tests: PartTests }) {
  const t = useTranslate();
  if (state.report === null) {
    return null;
  }
  return (
    <section className="debug-section">
      {byDirectory(state.report.tests).map(([directory, group]) => (
        <div key={directory} className="tests-group">
          <h3 className="debug-heading">{directory}</h3>
          <ul className="tests-list">
            {group.map((test) => (
              <li key={test.test}>
                <button
                  className={`tests-row tests-${test.verdict}${test.test === state.selected ? ' active' : ''}`}
                  title={t(VERDICT_KEYS[test.verdict])}
                  onClick={() => tests.actions.select(test.test === state.selected ? null : test.test)}
                >
                  <span className="tests-mark" aria-label={t(VERDICT_KEYS[test.verdict])} />
                  <span className="tests-name">{splitName(test.test).leaf}</span>
                  {test.test === state.opened && <Icon name="part" />}
                  <span className="tests-time">{t('tests.time', { time: totalTime(test) })}</span>
                </button>
              </li>
            ))}
          </ul>
        </div>
      ))}
    </section>
  );
}

/** One field of the details: its label above its value, as in the inspector. */
function Field({ label, children }: { readonly label: string; readonly children: ReactNode }) {
  return (
    <div className="debug-field">
      <dt>{label}</dt>
      <dd>{children}</dd>
    </div>
  );
}

/** A list of texts of the runner under a label, or nothing if it is empty. */
function Texts({ label, texts }: { readonly label: MessageKey; readonly texts: readonly string[] }) {
  const t = useTranslate();
  if (texts.length === 0) {
    return null;
  }
  return (
    <Field label={t(label)}>
      <ul className="tests-texts">
        {texts.map((text, index) => (
          // oxlint-disable-next-line react/no-array-index-key
          <li key={index}>{text}</li>
        ))}
      </ul>
    </Field>
  );
}

/** The details of the chosen test: what the runner reports about it, and the button that opens its part. */
function Details({
  test,
  state,
  tests,
}: {
  readonly test: PartTestResult;
  readonly state: PartTestsState;
  readonly tests: PartTests;
}) {
  const t = useTranslate();
  const snapshot = test.snapshot;
  return (
    <section className="debug-section tests-details">
      <h3 className="debug-heading">{test.test}</h3>
      <div className="tests-buttons">
        <button className="tests-run" title={t('tests.openTip')} onClick={() => void tests.actions.open(test.test)}>
          <Icon name="open" />
          {t('tests.open')}
        </button>
        {test.verdict === 'changed' && (
          <button
            className="tests-run"
            title={t('tests.approveTip')}
            disabled={state.status === 'running'}
            onClick={() => void tests.actions.approve([test.test])}
          >
            <Icon name="ok" />
            {t('tests.approve')}
          </button>
        )}
      </div>
      <dl className="debug-fields">
        <Field label={t('tests.verdict')}>{t(VERDICT_KEYS[test.verdict])}</Field>
        <Field label={t('tests.description')}>{test.description}</Field>
        {snapshot !== null && <Field label={t('tests.outcome')}>{outcomeText(snapshot.outcome)}</Field>}
        {snapshot !== null && <Field label={t('tests.hash')}>{snapshot.hash}</Field>}
        <Texts label="tests.failures" texts={test.failures.map((f) => f.reason)} />
        <Texts label="tests.changes" texts={test.changes} />
        <Texts
          label="tests.times"
          texts={test.times.map((f) => `${f.feature}: ${t('tests.time', { time: f.time })}`)}
        />
      </dl>
      {snapshot?.bodies.map((body) => (
        <dl key={body.name} className="debug-fields tests-body">
          <Field label={t('tests.body')}>{body.name}</Field>
          {(
            [
              ['solid', String(body.solid)],
              ['shells', String(body.shells)],
              ['faces', String(body.faces)],
              ['edges', String(body.edges)],
              ['vertices', String(body.vertices)],
              ['genus', String(body.genus)],
              ['volume', String(body.volume)],
              ['area', String(body.area)],
              ['centroid', body.centroid.join(', ')],
            ] as const
          ).map(([field, value]) => (
            <Field key={field} label={field}>
              {value}
            </Field>
          ))}
        </dl>
      ))}
    </section>
  );
}

/** The part tests of the Debug tab, or nothing where the build offers none. They run when first shown. */
export function PartTestsPanel() {
  const state = usePartTestsState();
  const tests = useUiContext().partTests;
  const unrun = state !== null && state.report === null && state.error === null && state.status === 'idle';
  useEffect(() => {
    if (unrun) {
      void tests?.actions.run();
    }
  }, [unrun, tests]);
  if (state === null || tests === null) {
    return null;
  }
  const selected = state.report?.tests.find((r) => r.test === state.selected) ?? null;
  return (
    <div className="debug-panel tests-panel">
      <RunBar state={state} tests={tests} />
      {state.draft && <Draft state={state} tests={tests} />}
      <TestList state={state} tests={tests} />
      {selected !== null && <Details test={selected} state={state} tests={tests} />}
    </div>
  );
}
