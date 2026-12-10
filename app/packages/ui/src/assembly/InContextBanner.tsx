// The banner of a part edited in the context of its assembly: which component's part is edited, with the commands that
// take the values it took from other components again and that end the edit.
import { occurrenceAt } from '@purrametric/store';

import { CommandButton } from '../components/CommandButton';
import { useAppState, useTranslate } from '../context';
import { occurrenceText } from './labels';

/** The banner while a part of the assembly is edited in context; nothing otherwise. */
export function InContextBanner() {
  const t = useTranslate();
  const view = useAppState((state) => state.assembly?.view ?? null);
  const editing = view?.editing ?? null;
  const occurrence = view === null || editing === null ? null : occurrenceAt(view, editing.path);
  if (view === null || occurrence === null) {
    return null;
  }
  return (
    <div className="in-context" role="status">
      <span>{t('asm.inContext.banner', { component: occurrenceText(view, occurrence, t) })}</span>
      <CommandButton id="updateInContext" look="banner" />
      <CommandButton id="exitInContext" look="banner" />
    </div>
  );
}
