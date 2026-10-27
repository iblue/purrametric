// The inspector of the X-Ray and the Debug tab: what the kernel knows about the selected face, edge or vertex of the
// model (its fields as the kernel writes them, with its tessellation), while the 3D view shows the object as it is
// meshed. It asks the kernel when the selection changes (the store asks anew when the part changes), and ends when it
// closes. The fields are shown as they come: debug tools are for developers and show what the kernel delivers raw;
// only their frame (titles, buttons, tooltips) comes from the i18n.
import { useEffect } from 'react';

import { useAppState, useTranslate, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { nameKeys } from './name-keys';

/** The inspector under a heading, with a hint while nothing is inspected. */
export function Inspector({ title, hint }: { readonly title: MessageKey; readonly hint: MessageKey }) {
  const t = useTranslate();
  const { app } = useUiContext();
  const selected = useAppState((state) => (state.selection.length === 1 ? (state.selection[0] ?? null) : null));
  const inspection = useAppState((state) => state.inspection);
  const keys = nameKeys(inspection?.value.fields.map((f) => f.label) ?? []);
  useEffect(() => {
    void app.actions.inspect(selected);
  }, [app, selected]);
  useEffect(() => () => void app.actions.inspect(null), [app]);
  return (
    <section className="debug-section">
      <h3 className="debug-heading">{t(title)}</h3>
      {inspection === null ? (
        <div className="debug-empty">{t(hint)}</div>
      ) : (
        <dl className="debug-fields">
          {inspection.value.fields.map((field, index) => (
            <div key={keys[index]} className="debug-field">
              <dt>{field.label}</dt>
              <dd>{field.value}</dd>
            </div>
          ))}
        </dl>
      )}
    </section>
  );
}
