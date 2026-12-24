// The status bar: a hint for what the user can do now, the pointer's position in the open sketch, the sketch's
// status, what the flat of an open Surface Sketch is, the state of the one component selected in an assembly (its
// degrees of freedom), and the unit.
import { sketchStatus } from '@purrametric/store';

import { soleComponent } from '../assembly/commands';
import { componentStatus } from '../assembly/labels';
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
  const component = useAppState(soleComponent);
  const componentState = component === null ? null : componentStatus(component, locale);
  return (
    <footer className="statusbar">
      <span className="st-hint">{t(hint)}</span>
      <span className="st-coords">
        {cursor &&
          t(sketch?.space === 'spatial' ? 'status.coordinatesInSpace' : 'status.coordinates', {
            x: cursor[0],
            y: cursor[1],
            z: cursor[2],
          })}
      </span>
      <span className={`st-sketch${status ? ` status-${status}` : ''}`}>{status && t(`sketch.status.${status}`)}</span>
      {surface && <span className="st-flat">{flatStatus(locale, surface)}</span>}
      {componentState !== null && <span className="st-component">{componentState}</span>}
      <span className="st-units">{t('unit.mm')}</span>
    </footer>
  );
}
