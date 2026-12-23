// The messages of the store as toasts at the foot of the view; each disappears after a while or on a click. The
// objects a message names are references to them.
import type { NameId } from '@purrametric/protocol';
import type { Notice } from '@purrametric/store';
import { useEffect } from 'react';

import { useAppState, useNameLabel, useUi, useUiContext } from '../context';
import { noticeMessage } from '../i18n/errors';
import { Icon } from '../icons';
import { constraintLabel } from '../modes/sketch/labels';
import { MessageText } from './MessageText';

/**
 * How long a toast stays, in milliseconds: long enough to read two lines of an error, short enough not to pile up
 * while the user goes on working.
 */
export const TOAST_MS = 6000;

function Toast({ notice }: { readonly notice: Notice }) {
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameLabel = useNameLabel();
  const sketch = useAppState((state) => state.sketch);
  // A constraint of the open sketch by its kind as well: its number alone stands nowhere else in the view.
  const label = (name: NameId) => {
    const held = sketch?.constraints.find((constraint) => constraint.name === name);
    return held ? constraintLabel(locale, held.constraint, nameLabel(name)) : nameLabel(name);
  };
  useEffect(() => {
    const timer = setTimeout(() => app.actions.dismissNotice(notice.id), TOAST_MS);
    return () => clearTimeout(timer);
  }, [app, notice.id]);
  return (
    <div
      className={`toast ${notice.level}`}
      role={notice.level === 'error' ? 'alert' : 'status'}
      onClick={() => app.actions.dismissNotice(notice.id)}
    >
      <Icon name={notice.level === 'error' ? 'error' : 'info'} />
      <MessageText message={noticeMessage(locale, notice.message, label)} />
    </div>
  );
}

/** The toasts. */
export function Toasts() {
  const notices = useAppState((state) => state.notices);
  return (
    <div className="toasts">
      {notices.map((notice) => (
        <Toast key={notice.id} notice={notice} />
      ))}
    </div>
  );
}
