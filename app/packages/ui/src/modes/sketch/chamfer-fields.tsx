// The fields of the chamfer tool on the page of the sketch: how the chamfer is measured, its numbers, and which of the
// two lines the first one lies on. They read as those of the chamfer of an edge.
import { useUi, useUiContext } from '../../context';
import { ChoiceField, type ChoiceOption, DirectionToggle, MeasureField } from '../../features/fields';
import type { ChamferOptions, ChamferWay } from './chamfer-tool';

/** The ways to measure a chamfer, in the order the page lists them. */
const WAYS: readonly ChoiceOption<ChamferWay>[] = [
  { value: 'equal', label: 'chamfer.measure.equal' },
  { value: 'distances', label: 'chamfer.measure.twoOffsets' },
  { value: 'distanceAngle', label: 'chamfer.measure.offsetAngle' },
];

/** The measure of the chamfer the tool cuts; an equal one has no sides to swap. */
export function ChamferFields() {
  const { ui } = useUiContext();
  const options = useUi((state) => state.chamfer);
  const change = (changed: Partial<ChamferOptions>) => ui.setState({ chamfer: { ...options, ...changed } });
  const swap = options.way !== 'equal' && (
    <DirectionToggle label="chamfer.flip" pressed={options.swapped} change={(swapped) => change({ swapped })} />
  );
  return (
    <>
      <ChoiceField label="chamfer.measure" value={options.way} options={WAYS} change={(way) => change({ way })} />
      <MeasureField
        label={options.way === 'distances' ? 'chamfer.first' : 'chamfer.width'}
        unit="length"
        value={options.first}
        change={(first) => change({ first })}
        leading={swap}
      />
      {options.way === 'distances' && (
        <MeasureField
          label="chamfer.second"
          unit="length"
          value={options.second}
          change={(second) => change({ second })}
        />
      )}
      {options.way === 'distanceAngle' && (
        <MeasureField label="chamfer.angle" unit="angle" value={options.angle} change={(angle) => change({ angle })} />
      )}
    </>
  );
}
