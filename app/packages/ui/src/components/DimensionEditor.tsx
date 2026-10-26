// The editor of a value of the sketch, at the place the user clicked: it takes a number or an expression with units
// (see `evaluateExpression`), checked as it is typed; Enter, the button, or leaving the field applies a valid value (a
// new dimension, the value of an existing one, which keeps its name, or the distance of an offset), Escape drops it.
import type { Op } from '@purrametric/store';
import { useState } from 'react';

import { useTranslate, useUi, useUiContext } from '../context';
import { evaluateExpression } from '../features/expression';
import { formatNumber } from '../i18n/i18n';
import { Icon } from '../icons';
import { type DimensionDraft, dimensionOps, displayValue, isSigned, wireValue } from '../modes/sketch/dimensions';
import type { DimensionEditing } from '../ui-store';

/**
 * The batch that applies an entered value, or none if the text is no expression of a positive value (of a value not
 * zero for a draft that takes a sign).
 */
export function dimensionBatch(draft: DimensionDraft, text: string): readonly Op[] | null {
  const entered = evaluateExpression(text, draft.unit);
  if (entered === null || entered === 0 || (entered < 0 && !isSigned(draft))) {
    return null;
  }
  return dimensionOps(draft, wireValue(draft.unit, entered));
}

function Editor({ editing }: { readonly editing: DimensionEditing }) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const { unit } = editing.draft;
  const title = editing.draft.target.kind === 'offset' ? t('dimension.title.offset') : t(`dimension.title.${unit}`);
  const [text, setText] = useState(() => formatNumber(locale, displayValue(unit, editing.draft.value)));
  const actions = dimensionBatch(editing.draft, text);
  const close = () => ui.setState({ dimension: null });
  const commit = () => {
    if (actions) {
      void app.actions.editSketch(actions);
      close();
    }
  };
  return (
    <div className="dim-editor" style={{ left: editing.at.x, top: editing.at.y }} role="dialog">
      <div className="dim-editor-title">{title}</div>
      <input
        autoFocus
        aria-label={title}
        className={actions ? '' : 'invalid'}
        inputMode="decimal"
        value={text}
        onChange={(event) => setText(event.target.value)}
        onBlur={commit}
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
  return editing && <Editor key={`${editing.at.x},${editing.at.y}`} editing={editing} />;
}
