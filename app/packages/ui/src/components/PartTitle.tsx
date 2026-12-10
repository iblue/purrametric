// The name of the part in the title bar, which the user renames in place: a click turns it into a field, Enter or
// leaving the field renames the part, Escape keeps the name.
import { isReady, openDocumentKind, partName } from '@purrametric/store';
import { useRef, useState } from 'react';

import { DOCUMENT_TEXTS, renameTo } from '../commands/part-document';
import { useAppState, useTranslate } from '../context';
import { useCurrentCommandContext } from './use-commands';

/** The name of the part, or the field it is renamed in. */
export function PartTitle() {
  const t = useTranslate();
  const current = useCurrentCommandContext();
  const name = useAppState((state) => state.document.name);
  const ready = useAppState(isReady);
  const texts = DOCUMENT_TEXTS[useAppState(openDocumentKind)];
  /** The text of the field while the part is renamed, none while its name shows. */
  const [text, setText] = useState<string | null>(null);
  /** Set by Escape, so that leaving the field keeps the name. */
  const kept = useRef(false);
  if (text === null) {
    return (
      <button
        type="button"
        className={`doc-title${name === null ? ' unnamed' : ''}`}
        title={t(texts.renameTip)}
        disabled={!ready}
        onClick={() => {
          kept.current = false;
          setText(name ?? '');
        }}
      >
        {name ?? t(texts.unnamed)}
      </button>
    );
  }
  return (
    <input
      className="doc-title-input"
      aria-label={t(texts.rename)}
      // The field is opened to type the name.
      // oxlint-disable-next-line jsx-a11y/no-autofocus
      autoFocus
      value={text}
      onFocus={(event) => event.currentTarget.select()}
      onChange={(event) => setText(event.target.value)}
      onKeyDown={(event) => {
        if (event.key === 'Enter' || event.key === 'Escape') {
          kept.current = event.key === 'Escape';
          event.currentTarget.blur();
        }
      }}
      // Leaving the field ends the renaming, by Enter, Escape or elsewhere; only Escape keeps the name.
      onBlur={() => {
        const typed = kept.current ? null : partName(text);
        setText(null);
        if (typed !== null && typed !== name) {
          void renameTo(current(), typed);
        }
      }}
    />
  );
}
