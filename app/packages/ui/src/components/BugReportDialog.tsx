// The panel of a bug report: the user's note on what was tried and what went wrong, the faces, edges and vertices the
// user marks in the 3D view with a note on each, then where the report went. It opens from the title bar at any time
// and leaves the 3D view free: while it is open, a click there marks an object instead of acting in the mode. It
// changes nothing of the part.
import type { MarkedKind } from '@purrametric/store';
import { useState } from 'react';

import { useBugReporterState, useNameText, useTranslate, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { Icon } from '../icons';

/** The key of the text of each kind of marked object. */
const KIND_KEYS: Readonly<Record<MarkedKind, MessageKey>> = {
  face: 'bug.kind.face',
  edge: 'bug.kind.edge',
  vertex: 'bug.kind.vertex',
};

/** The panel, or nothing while no report is being made. */
export function BugReportDialog() {
  const t = useTranslate();
  const nameText = useNameText();
  const reporter = useUiContext().bugReporter;
  const state = useBugReporterState();
  const [note, setNote] = useState('');
  if (reporter === null || state === null || !state.open) {
    return null;
  }
  const written = state.status === 'written' && state.directory !== null;
  const close = () => {
    reporter.actions.close();
    if (written) {
      setNote('');
    }
  };
  return (
    <form
      className="dialog bug-dialog"
      role="dialog"
      aria-labelledby="bug-title"
      onKeyDown={(event) => event.key === 'Escape' && close()}
      onSubmit={(event) => {
        event.preventDefault();
        void reporter.actions.report(note.trim());
      }}
    >
      <h2 id="bug-title" className="dialog-title">
        <Icon name="bugReport" />
        {t('command.bugReport')}
      </h2>
      {written ? (
        <p className="dialog-hint bug-written">{t('bug.written', { directory: state.directory })}</p>
      ) : (
        <>
          <label className="dialog-label">
            {t('bug.note')}
            <textarea
              className="bug-note"
              rows={4}
              // The panel is opened to write this note.
              // oxlint-disable-next-line jsx-a11y/no-autofocus
              autoFocus
              value={note}
              onChange={(event) => setNote(event.target.value)}
            />
          </label>
          <section className="bug-objects" aria-label={t('bug.objects')}>
            <h3 className="bug-subtitle">{t('bug.objects')}</h3>
            {state.objects.length === 0 && <p className="dialog-hint">{t('bug.objectsHint')}</p>}
            <ul className="bug-object-list">
              {state.objects.map((object) => (
                <li key={object.name} className="bug-object">
                  <div className="bug-object-head">
                    <span className="bug-object-kind">{t(KIND_KEYS[object.kind])}</span>
                    <span className="bug-object-name">{nameText(object.name)}</span>
                    <button
                      type="button"
                      className="bug-object-remove"
                      title={t('bug.unmark')}
                      aria-label={t('bug.unmark')}
                      onClick={() => reporter.actions.toggleObject(object.name, object.kind)}
                    >
                      {t('pm.removeSymbol')}
                    </button>
                  </div>
                  <input
                    className="bug-object-note"
                    aria-label={t('bug.objectNote', { name: nameText(object.name) })}
                    placeholder={t('bug.objectNotePlaceholder')}
                    value={object.note}
                    onChange={(event) => reporter.actions.annotate(object.name, event.target.value)}
                  />
                </li>
              ))}
            </ul>
          </section>
          <p className="dialog-hint">{t('bug.hint')}</p>
        </>
      )}
      {state.status === 'writing' && <p className="dialog-hint">{t('bug.writing')}</p>}
      {state.error !== null && (
        <p className="dialog-error bug-error">
          {state.error.kind === 'server' ? state.error.detail : t('bug.uncaptured')}
        </p>
      )}
      <div className="dialog-buttons">
        {!written && (
          <button type="submit" className="dialog-button primary" disabled={state.status === 'writing'}>
            {t('bug.send')}
          </button>
        )}
        <button type="button" className="dialog-button" onClick={close}>
          {t(written ? 'common.close' : 'common.cancel')}
        </button>
      </div>
    </form>
  );
}
