// The section view: the model cut by a base plane moved along its normal. The cut stays when the panel closes, until
// the user switches it off; switched off and on again, it comes back where it was.
import type { BasePlane } from '@purrametric/protocol';
import { activeView, basePlanesOf } from '@purrametric/store';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { DirectionToggle, MeasureField } from '../../features/fields';
import { defaultSection, sectionExtent, startedSection } from '../../evaluate/section';
import type { SectionState } from '../../ui-store';
import { EvaluateFrame, SegmentedField } from './EvaluateFrame';

/** The panel of the section view. */
export function SectionPanel() {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const shown = useUi((state) => state.sectionShown);
  const stored = useUi((state) => state.section);
  const bounds = useAppState((state) => state.views[activeView(state.mode)].bounds);
  const planes = useAppState((state) => basePlanesOf(state.connection));
  const section = stored ?? defaultSection(app.store.getState());
  const extent = sectionExtent(bounds, planes, section.plane);
  // Every change of the section shows it: the user sets it to see the cut.
  const set = (next: SectionState) => ui.setState({ section: next, sectionShown: true });
  return (
    <EvaluateFrame
      icon="section"
      title="command.section"
      shown={{ shown, change: (on) => ui.setState({ section, sectionShown: on }) }}
    >
      <SegmentedField<BasePlane>
        label="section.plane"
        value={section.plane}
        options={[
          { value: 'Front', label: 'section.front' },
          { value: 'Top', label: 'section.top' },
          { value: 'Right', label: 'section.right' },
        ]}
        change={(plane) => set(startedSection(app.store.getState(), plane, section.reversed))}
        trailing={
          <DirectionToggle
            pressed={section.reversed}
            label="section.reverse"
            change={(reversed) => set({ ...section, reversed })}
          />
        }
      />
      <MeasureField
        label="section.offset"
        unit="length"
        range="any"
        value={section.offset}
        change={(offset) => set({ ...section, offset })}
      />
      {extent !== null && (
        <input
          className="evaluate-slider"
          type="range"
          aria-label={t('section.offsetSlider')}
          min={extent.min}
          max={extent.max}
          step="any"
          value={section.offset}
          onChange={(event) => set({ ...section, offset: Number(event.target.value) })}
        />
      )}
    </EvaluateFrame>
  );
}
