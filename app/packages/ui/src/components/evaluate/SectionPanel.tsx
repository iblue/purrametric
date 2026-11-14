// The section view: the model cut by a base plane moved along its normal. The cut stays when the panel closes, until
// the user switches it off; the 3D view tells that it is on.
import type { BasePlane } from '@purrametric/protocol';
import { basePlanesOf, activeView } from '@purrametric/store';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { ChoiceField, DirectionToggle, MeasureField } from '../../features/fields';
import { defaultSection, sectionExtent, startedSection } from '../../evaluate/section';
import { EvaluateFrame, ShownSwitch } from './EvaluateFrame';

/** The planes a section is cut along, in the order the user is offered them. */
const PLANES: readonly BasePlane[] = ['Front', 'Top', 'Right'];

/** The panel of the section view. */
export function SectionPanel() {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const section = useUi((state) => state.section);
  const bounds = useAppState((state) => state.views[activeView(state.mode)].bounds);
  const planes = useAppState((state) => basePlanesOf(state.connection));
  const shown = section ?? defaultSection(app.store.getState());
  const extent = sectionExtent(bounds, planes, shown.plane);
  const change = (plane: BasePlane) =>
    ui.setState({ section: startedSection(app.store.getState(), plane, shown.reversed) });
  return (
    <EvaluateFrame icon="section" title="command.section">
      <ShownSwitch
        shown={section !== null}
        change={(on) => ui.setState({ section: on ? defaultSection(app.store.getState()) : null })}
      />
      {section !== null && (
        <>
          <ChoiceField
            label="section.plane"
            value={section.plane}
            options={PLANES.map((plane) => ({ value: plane, label: `plane.${plane}` }))}
            change={change}
          />
          <MeasureField
            label="section.offset"
            unit="length"
            range="any"
            value={section.offset}
            change={(offset) => ui.setState({ section: { ...section, offset } })}
            leading={
              <DirectionToggle
                pressed={section.reversed}
                label="section.reverse"
                change={(reversed) => ui.setState({ section: { ...section, reversed } })}
              />
            }
          />
          {extent !== null && (
            <input
              className="pm-slider section-slider"
              type="range"
              aria-label={t('section.offsetSlider')}
              min={extent.min}
              max={extent.max}
              step="any"
              value={section.offset}
              onChange={(event) => ui.setState({ section: { ...section, offset: Number(event.target.value) } })}
            />
          )}
        </>
      )}
    </EvaluateFrame>
  );
}
