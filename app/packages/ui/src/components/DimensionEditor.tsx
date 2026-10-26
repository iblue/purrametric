// The editor of a dimension's value, at the place the user clicked: Enter adds the dimension (or changes it), Escape
// drops it. A changed dimension is replaced by a new one, because the kernel's sketch has no operation that changes a
// constraint's value.
import type { SketchAction } from '@purrametric/store';
import { useState } from 'react';

import { useTranslate, useUi, useUiContext } from '../context';
import { parseNumber } from '../features/fields';
import { formatNumber } from '../i18n/i18n';
import { Icon } from '../icons';
import { displayValue, isDimension, wireValue, withValue } from '../modes/sketch/dimensions';
import type { DimensionEditing } from '../ui-store';

/** The actions that apply an entered value, or none if the value is not a positive number. */
export function dimensionActions(editing: DimensionEditing, text: string): readonly SketchAction[] | null {
  const entered = parseNumber(text);
  const { constraint, unit } = editing.draft;
  if (entered === null || entered <= 0 || !isDimension(constraint)) {
    return null;
  }
  const add: SketchAction = {
    type: 'addConstraint',
    constraint: { type: 'spec', constraint: withValue(constraint, wireValue(unit, entered)) },
  };
  return editing.replaces === null
    ? [add]
    : [{ type: 'operation', op: { type: 'removeConstraint', constraint: editing.replaces } }, add];
}

function Editor({ editing }: { readonly editing: DimensionEditing }) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const { constraint, unit } = editing.draft;
  const [text, setText] = useState(() =>
    isDimension(constraint) ? formatNumber(locale, displayValue(constraint)) : '',
  );
  const actions = dimensionActions(editing, text);
  const close = () => ui.setState({ dimension: null });
  const commit = () => {
    if (actions) {
      void app.actions.applySketchActions(actions);
      close();
    }
  };
  return (
    <div className="dim-editor" style={{ left: editing.at.x, top: editing.at.y }} role="dialog">
      <div className="dim-editor-title">{t(`dimension.title.${unit}`)}</div>
      <input
        autoFocus
        aria-label={t(`dimension.title.${unit}`)}
        className={actions ? '' : 'invalid'}
        inputMode="decimal"
        value={text}
        onChange={(event) => setText(event.target.value)}
        onKeyDown={(event) => {
          if (event.key === 'Enter') {
            commit();
          } else if (event.key === 'Escape') {
            close();
          }
        }}
      />
      <button title={t('common.ok')} aria-label={t('common.ok')} disabled={!actions} onClick={commit}>
        <Icon name="ok" />
      </button>
      <button title={t('common.cancel')} aria-label={t('common.cancel')} onClick={close}>
        <Icon name="cancel" />
      </button>
    </div>
  );
}

/** The dimension editor, while a dimension is being typed. */
export function DimensionEditor() {
  const editing = useUi((state) => state.dimension);
  // A new editor for every dimension, so that its text starts with the dimension's value.
  return editing && <Editor key={`${editing.at.x},${editing.at.y},${editing.replaces}`} editing={editing} />;
}
