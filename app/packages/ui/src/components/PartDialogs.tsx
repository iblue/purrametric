// The dialogs about the part as the user's document: the library of the parts stored in the browser, to open one from
// (or a file instead) and to remove parts from, the naming of an unnamed part before it is stored, downloaded or
// exported, the variables of the part (see `EquationsDialog`), the choices of an export as STL (`StlDialog`), and the
// bill of materials of an assembly (`BomDialog`). All are modal: they take the keys while they are open (the shortcuts
// of the commands wait), and Escape closes them wherever the focus is.
import { partName, type StoredPart } from '@purrametric/store';
import { useEffect, useState } from 'react';

import { BomDialog } from '../assembly/BomDialog';
import { dialogAfterNaming, nameAnd, openFromFile } from '../commands/part-document';
import { EquationsDialog } from './EquationsDialog';
import { useUi, useUiContext } from '../context';
import { formatTime, type MessageKey } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import type { NamingPurpose, PartDialog } from '../ui-store';
import { StlDialog } from './StlDialog';
import { useCommandContext } from './use-commands';

/** The open dialog about the part, or nothing. */
export function PartDialogs() {
  const { ui } = useUiContext();
  const dialog = useUi((state) => state.partDialog);
  const open = dialog !== null;
  useEffect(() => {
    if (!open) {
      return;
    }
    // In the capture phase, so that Escape closes the dialog wherever the focus is, before anything else sees it.
    const keyed = (event: KeyboardEvent) => {
      if (event.key === 'Escape') {
        event.preventDefault();
        event.stopPropagation();
        ui.setState({ partDialog: null });
      }
    };
    window.addEventListener('keydown', keyed, true);
    return () => window.removeEventListener('keydown', keyed, true);
  }, [open, ui]);
  if (dialog === null) {
    return null;
  }
  switch (dialog.kind) {
    case 'library':
      return <LibraryDialog />;
    case 'equations':
      return <EquationsDialog />;
    case 'naming':
      return <NamingDialog dialog={dialog} />;
    case 'exportStl':
      return <StlDialog />;
    case 'bom':
      return <BomDialog />;
  }
}

/** The library: the stored parts, the most recently stored first, each to open or to remove. */
function LibraryDialog() {
  const context = useCommandContext();
  const { app, ui, environment, t, state, uiState } = context;
  /** The stored parts; undefined while they are read, none if they cannot be. */
  const [entries, setEntries] = useState<readonly StoredPart[] | null | undefined>(undefined);
  useEffect(() => {
    let current = true;
    void app.actions.listStored().then((listed) => {
      if (current) {
        setEntries(listed);
      }
    });
    return () => {
      current = false;
    };
  }, [app]);
  const close = () => ui.setState({ partDialog: null });
  const { document } = state;
  const remove = (name: string) => {
    if (environment.confirm(t('confirm.removeStored', { name }))) {
      // The parts are read again after a removal, also one that failed: the list shows what the library holds.
      void app.actions
        .removeStored(name)
        .then(() => app.actions.listStored())
        .then(setEntries);
    }
  };
  return (
    <div className="dialog-backdrop">
      <section className="dialog part-dialog" role="dialog" aria-modal="true" aria-labelledby="library-title">
        <h2 id="library-title" className="dialog-title">
          <Icon name="open" />
          {t('library.title')}
        </h2>
        {entries === undefined ? (
          <p className="dialog-hint">{t('library.loading')}</p>
        ) : entries === null ? (
          <p className="dialog-error">{t('library.unreadable')}</p>
        ) : entries.length === 0 ? (
          <p className="dialog-hint">{t('library.empty')}</p>
        ) : (
          <ul className="library-list" aria-label={t('library.list')}>
            {entries.map((entry, index) => (
              <li key={entry.name} className="library-entry">
                <button
                  type="button"
                  className="library-open"
                  // The newest part is the one most likely opened; Enter opens it.
                  // oxlint-disable-next-line jsx-a11y/no-autofocus
                  autoFocus={index === 0}
                  onClick={() => {
                    close();
                    void app.actions.openStored(entry.name);
                  }}
                >
                  <span className="library-name">{entry.name}</span>
                  {document.stored && document.name === entry.name && (
                    <span className="library-current">{t('library.current')}</span>
                  )}
                  <span className="library-saved">{formatTime(uiState.locale, entry.saved)}</span>
                </button>
                <button
                  type="button"
                  className="library-remove"
                  title={t('library.remove', { name: entry.name })}
                  aria-label={t('library.remove', { name: entry.name })}
                  onClick={() => remove(entry.name)}
                >
                  <Icon name="trash" />
                </button>
              </li>
            ))}
          </ul>
        )}
        <div className="dialog-buttons">
          <button
            type="button"
            className="dialog-button"
            onClick={() => {
              close();
              void openFromFile(context);
            }}
          >
            {t('library.openFile')}
          </button>
          <button type="button" className="dialog-button" onClick={close}>
            {t('common.cancel')}
          </button>
        </div>
      </section>
    </div>
  );
}

/** Properties of the naming dialog. */
interface NamingDialogProps {
  readonly dialog: Extract<PartDialog, { readonly kind: 'naming' }>;
}

/** The icon, the title and the button of the naming dialog for what follows the naming. */
const NAMING_TEXTS: Readonly<
  Record<NamingPurpose, { readonly icon: IconName; readonly title: MessageKey; readonly button: MessageKey }>
> = {
  store: { icon: 'save', title: 'naming.titleStore', button: 'command.savePart' },
  download: { icon: 'download', title: 'naming.titleDownload', button: 'command.downloadPart' },
  exportStep: { icon: 'exportStep', title: 'naming.titleExportStep', button: 'command.exportStep' },
  exportStl: { icon: 'exportStl', title: 'naming.titleExportStl', button: 'command.exportStl' },
};

/**
 * The name an unnamed part gets, then it is stored, downloaded or exported, and the dialog that follows the naming opens
 * (`dialogAfterNaming`); the dialog stays if that is not done.
 */
function NamingDialog({ dialog }: NamingDialogProps) {
  const context = useCommandContext();
  const { ui, t } = context;
  const [text, setText] = useState(dialog.suggestion);
  /** Set while the part is stored, downloaded or exported. */
  const [working, setWorking] = useState(false);
  const name = partName(text);
  const close = () => ui.setState({ partDialog: null });
  const texts = NAMING_TEXTS[dialog.purpose];
  return (
    <div className="dialog-backdrop">
      <form
        className="dialog part-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="naming-title"
        onSubmit={(event) => {
          event.preventDefault();
          if (name === null || working) {
            return;
          }
          setWorking(true);
          void nameAnd(context, name, dialog.purpose).then((done) =>
            done ? ui.setState({ partDialog: dialogAfterNaming(dialog.purpose) }) : setWorking(false),
          );
        }}
      >
        <h2 id="naming-title" className="dialog-title">
          <Icon name={texts.icon} />
          {t(texts.title)}
        </h2>
        <label className="dialog-label">
          {t('naming.name')}
          <input
            className="dialog-input"
            // The dialog is opened to type the name.
            // oxlint-disable-next-line jsx-a11y/no-autofocus
            autoFocus
            value={text}
            onFocus={(event) => event.currentTarget.select()}
            onChange={(event) => setText(event.target.value)}
          />
        </label>
        <div className="dialog-buttons">
          <button type="submit" className="dialog-button primary" disabled={name === null || working}>
            {t(texts.button)}
          </button>
          <button type="button" className="dialog-button" onClick={close}>
            {t('common.cancel')}
          </button>
        </div>
      </form>
    </div>
  );
}
