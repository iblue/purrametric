// The status bar: a hint for what the user can do now, the pointer's position in the open sketch, the sketch's
// status, what the flat of an open Surface Sketch is, and the unit.
import { sketchStatus } from '@purrametric/store';

import { useAppState, useTranslate, useUi } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { flatStatus } from '../modes/sketch/labels';

/** The status bar. */
export function StatusBar() {
  const t = useTranslate();
  const modeKind = useAppState((state) => state.mode.kind);
  const sketch = useAppState((state) => state.sketch);
  const tool = useUi((state) => state.sketchTool);
  const cursor = useUi((state) => state.cursor);
  const hint: MessageKey =
    modeKind === 'sketch' ? `hint.tool.${tool}` : modeKind === 'editFeature' ? 'hint.feature' : 'hint.model';
  const status = sketch && modeKind === 'sketch' ? sketchStatus(sketch) : null;
  const locale = useUi((state) => state.locale);
  const surface = modeKind === 'sketch' ? (sketch?.surface ?? null) : null;
  return (
    <footer className="statusbar">
      <span className="st-hint">{t(hint)}</span>
      <span className="st-coords">{cursor && t('status.coordinates', { x: cursor[0], y: cursor[1] })}</span>
      <span className={`st-sketch${status ? ` status-${status}` : ''}`}>{status && t(`sketch.status.${status}`)}</span>
      {surface && <span className="st-flat">{flatStatus(locale, surface)}</span>}
      <span className="st-units">{t('unit.mm')}</span>
    </footer>
  );
}
