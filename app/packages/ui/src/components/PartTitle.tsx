// The name of the part in the title bar, which the user renames in place: a click turns it into a field, Enter or
// leaving the field renames the part, Escape keeps the name.
import { isReady, partName } from '@purrametric/store';
import { useRef, useState } from 'react';

import type { CommandContext } from '../commands/command';
import { renameTo } from '../commands/part-document';

/** Properties of the name of the part. */
export interface PartTitleProps {
  readonly context: CommandContext;
}

/** The name of the part, or the field it is renamed in. */
export function PartTitle({ context }: PartTitleProps) {
  const { state, t } = context;
  const { name } = state.document;
  /** The text of the field while the part is renamed, none while its name shows. */
  const [text, setText] = useState<string | null>(null);
  /** Set by Escape, so that leaving the field keeps the name. */
  const kept = useRef(false);
  if (text === null) {
    return (
      <button
        type="button"
        className={`doc-title${name === null ? ' unnamed' : ''}`}
        title={t('title.renameTip')}
        disabled={!isReady(state)}
        onClick={() => {
          kept.current = false;
          setText(name ?? '');
        }}
      >
        {name ?? t('document.unnamed')}
      </button>
    );
  }
  return (
    <input
      className="doc-title-input"
      aria-label={t('title.rename')}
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
          void renameTo(context, typed);
        }
      }}
    />
  );
}
