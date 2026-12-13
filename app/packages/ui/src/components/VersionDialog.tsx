// The dialog Version: the version of the application, the commit and the time it was built, the version of the kernel
// it is connected to and that of their protocol, with a button that copies them, e.g. into a bug report. It is modal
// and opens from the menu About of the title bar; Escape closes it wherever the focus is.
import { useCallback } from 'react';

import { type AppBuild, versionRows, versionText } from '../build-info';
import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { useEscape } from './use-escape';

/** Properties of the dialog Version. */
export interface VersionDialogProps {
  readonly build: AppBuild;
}

/** The dialog, or nothing while it is closed. */
export function VersionDialog({ build }: VersionDialogProps) {
  const { ui, environment } = useUiContext();
  const open = useUi((state) => state.versionOpen);
  const locale = useUi((state) => state.locale);
  const t = useTranslate();
  const kernel = useAppState((state) => (state.connection.status === 'ready' ? state.connection.build : null));
  const close = useCallback(() => ui.setState({ versionOpen: false }), [ui]);
  useEscape(open, close);
  if (!open) {
    return null;
  }
  const rows = versionRows(build, kernel, locale, t);
  return (
    <div className="dialog-backdrop">
      <div
        className="dialog part-dialog version-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="version-title"
      >
        <h2 id="version-title" className="dialog-title">
          <Icon name="info" />
          {t('command.showVersion')}
        </h2>
        <dl className="version-list">
          {rows.map((row) => (
            <div key={row.label} className="version-row">
              <dt>{row.label}</dt>
              <dd>{row.value}</dd>
            </div>
          ))}
        </dl>
        <div className="dialog-buttons">
          <button type="button" className="dialog-button" onClick={() => void environment.copyText(versionText(rows))}>
            {t('version.copy')}
          </button>
          <button
            type="button"
            className="dialog-button primary"
            // The dialog is opened to be read and closed.
            // oxlint-disable-next-line jsx-a11y/no-autofocus
            autoFocus
            onClick={close}
          >
            {t('common.close')}
          </button>
        </div>
      </div>
    </div>
  );
}
