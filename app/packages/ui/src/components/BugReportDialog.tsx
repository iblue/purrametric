// The dialog of a bug report: the user's note on what was tried and what went wrong, then where the report went. It
// opens from the title bar at any time, over whatever is open, and changes nothing of the part.
import { useState } from 'react';

import { useBugReporterState, useTranslate, useUiContext } from '../context';
import { Icon } from '../icons';

/** The dialog, or nothing while no report is being made. */
export function BugReportDialog() {
  const t = useTranslate();
  const reporter = useUiContext().bugReporter;
  const state = useBugReporterState();
  const [note, setNote] = useState('');
  if (reporter === null || state === null || !state.open) {
    return null;
  }
  const close = () => {
    reporter.actions.close();
    if (state.status === 'written') {
      setNote('');
    }
  };
  return (
    <div className="bug-backdrop" onKeyDown={(event) => event.key === 'Escape' && close()}>
      <form
        className="bug-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="bug-title"
        onSubmit={(event) => {
          event.preventDefault();
          void reporter.actions.report(note.trim());
        }}
      >
        <h2 id="bug-title" className="bug-title">
          <Icon name="bugReport" />
          {t('bug.title')}
        </h2>
        {state.status === 'written' && state.directory !== null ? (
          <p className="bug-written">{t('bug.written', { directory: state.directory })}</p>
        ) : (
          <>
            <label className="bug-label">
              {t('bug.note')}
              <textarea
                className="bug-note"
                rows={5}
                // The dialog is opened to write this note.
                // oxlint-disable-next-line jsx-a11y/no-autofocus
                autoFocus
                value={note}
                onChange={(event) => setNote(event.target.value)}
              />
            </label>
            <p className="bug-hint">{t('bug.hint')}</p>
          </>
        )}
        {state.status === 'writing' && <p className="bug-hint">{t('bug.writing')}</p>}
        {state.error !== null && (
          <p className="bug-error">{state.error.kind === 'server' ? state.error.detail : t('bug.uncaptured')}</p>
        )}
        <div className="bug-buttons">
          {state.status !== 'written' && (
            <button type="submit" className="bug-button primary" disabled={state.status === 'writing'}>
              {t('bug.send')}
            </button>
          )}
          <button type="button" className="bug-button" onClick={close}>
            {t(state.status === 'written' ? 'common.close' : 'common.cancel')}
          </button>
        </div>
      </form>
    </div>
  );
}
