// Source, computing budget and elastic law. Material examples populate all engineering inputs.

import type { OptimizationGuidesView, Revived } from '@purrametric/protocol';

import { useTranslate, useUi } from '../../context';
import { fieldNumber } from '../../evaluate/structural';
import { formatNumber, type MessageKey } from '../../i18n/i18n';
import { ChoiceField, MeasureField, SelectionBox, ValueRow } from '../fields';
import { changed, EXAMPLES, type Material } from './definition';
import { Components, type Editor } from './inputs';
import { SOURCE } from './selection';

/** The nine explicit budgets are in seconds. Older setups may still use the automatic budget. */
const TIMES: readonly (number | null)[] = [null, 15, 30, 60, 120, 180, 300, 600, 1200, 1800];
const SECONDS_PER_MINUTE = 60;
/** Round the allowed increase in compliance to half a percentage point up to ten percent. */
const LOSS_STEP = 0.5;
const MAX_LOSS = 10;
/** Length in mm before a stock selection supplies the scaled value. */
const REFERENCE_FEATURE = 16;

/** Display the same computing time in the setup and its tree. */
export function useBudgetLabel(timeSeconds: number | null): string {
  const t = useTranslate();
  if (timeSeconds === null) return t('opt.automatic');
  return timeSeconds < SECONDS_PER_MINUTE
    ? t('opt.seconds', { value: timeSeconds })
    : t('opt.minutes', { value: timeSeconds / SECONDS_PER_MINUTE });
}

/** Design domain and controls of the adaptive search. */
export function Setup({ spec, change, guides }: Editor & { readonly guides: Revived<OptimizationGuidesView> | null }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const { timeSeconds, stiffnessLoss, minimumFeature } = spec.study;
  const duration = useBudgetLabel(timeSeconds);
  const least = guides?.leastFeature;
  const loss = t('opt.value', { value: formatNumber(locale, stiffnessLoss), unit: t('unit.percent') });
  return (
    <>
      <SelectionBox field={SOURCE} spec={spec} change={change} />
      <ValueRow label="opt.objective" value={t('opt.stiffness')} />
      <label className="opt-setting" title={t('opt.timeHelp')}>
        <span>
          {t('opt.time')}
          <output>{duration}</output>
        </span>
        <input
          type="range"
          min={0}
          max={TIMES.length - 1}
          step={1}
          value={TIMES.indexOf(timeSeconds)}
          aria-label={t('opt.time')}
          aria-valuetext={duration}
          onChange={(e) => change(changed(spec, { timeSeconds: TIMES[e.target.valueAsNumber] ?? null }))}
        />
      </label>
      <label className="opt-setting" title={t('opt.lossHelp')}>
        <span>
          {t('opt.loss')}
          <output>{loss}</output>
        </span>
        <input
          type="range"
          min={0}
          max={MAX_LOSS}
          step={LOSS_STEP}
          value={stiffnessLoss}
          aria-label={t('opt.loss')}
          aria-valuetext={loss}
          onChange={(e) => change(changed(spec, { stiffnessLoss: e.target.valueAsNumber }))}
        />
      </label>
      <div title={t('opt.featureHelp')}>
        <MeasureField
          label="opt.minimumFeature"
          unit="length"
          value={minimumFeature ?? guides?.suggestedRadius ?? REFERENCE_FEATURE}
          change={(value) => change(changed(spec, { minimumFeature: value }))}
        />
        <label className="opt-auto">
          <input
            type="checkbox"
            checked={minimumFeature === null}
            onChange={(e) =>
              change(
                changed(spec, {
                  minimumFeature: e.target.checked ? null : (guides?.suggestedRadius ?? REFERENCE_FEATURE),
                }),
              )
            }
          />
          {t('opt.autoFeature')}
        </label>
        {least != null && minimumFeature !== null && minimumFeature < least && (
          <p className="pm-note">
            {t('opt.leastFeature', { size: t('opt.value', { value: fieldNumber(locale, least), unit: t('unit.mm') }) })}
          </p>
        )}
      </div>
    </>
  );
}

type Example = keyof typeof EXAMPLES;
const EXAMPLE_NAMES: readonly Example[] = ['aluminium', 'steel', 'polymer'];

/** Identifies the untouched example from its properties, with no preset identifier in the part. */
export function materialName(m: Material): MessageKey {
  const match = EXAMPLE_NAMES.find((name) => {
    const example = EXAMPLES[name];
    return (
      example.density === m.density &&
      example.strength === m.strength &&
      JSON.stringify(example.elasticity) === JSON.stringify(m.elasticity)
    );
  });
  return match ? `opt.${match}` : 'opt.custom';
}

/** Elasticity of the source and principal print directions, always in model coordinates. */
export function MaterialEditor({ spec, change }: Editor) {
  const t = useTranslate();
  const { density, strength, elasticity: e } = spec.study;
  const law = (elasticity: Material['elasticity']) => change(changed(spec, { elasticity }));
  return (
    <>
      <div className="pm-row">
        <label className="pm-label" htmlFor="opt-example">
          {t('opt.example')}
        </label>
        <span className="pm-field">
          <select
            className="pm-input"
            id="opt-example"
            value=""
            onChange={(event) => {
              const name = EXAMPLE_NAMES.find((key) => key === event.target.value);
              if (name) change(changed(spec, EXAMPLES[name]));
            }}
          >
            <option value="" disabled>
              {t(materialName(spec.study))}
            </option>
            {EXAMPLE_NAMES.map((name) => (
              <option key={name} value={name}>
                {t(`opt.${name}`)}
              </option>
            ))}
          </select>
        </span>
      </div>
      <div className="pm-note">{t('opt.exampleNote')}</div>
      <ChoiceField
        label="opt.law"
        value={e.type}
        options={[
          { value: 'isotropic', label: 'opt.isotropic' },
          { value: 'orthotropic', label: 'opt.orthotropic' },
        ]}
        change={(type) => law(EXAMPLES[type === 'isotropic' ? 'aluminium' : 'polymer'].elasticity)}
      />
      <MeasureField
        label="opt.density"
        unit="factor"
        value={density}
        suffix={t('opt.kgM3')}
        change={(value) => change(changed(spec, { density: value }))}
      />
      <MeasureField
        label="opt.strength"
        unit="factor"
        value={strength}
        suffix={t('opt.unit.megapascal')}
        change={(value) => change(changed(spec, { strength: value }))}
      />
      {e.type === 'isotropic' ? (
        <>
          <MeasureField
            label="opt.young"
            unit="factor"
            value={e.young}
            suffix={t('opt.unit.megapascal')}
            change={(young) => law({ ...e, young })}
          />
          <MeasureField
            label="opt.poisson"
            unit="factor"
            range="any"
            value={e.poisson}
            suffix={null}
            change={(poisson) => law({ ...e, poisson })}
          />
        </>
      ) : (
        <>
          <Components label="opt.build" values={e.build} change={(build) => law({ ...e, build })} />
          <Components label="opt.bead" values={e.bead} change={(bead) => law({ ...e, bead })} />
          <div className="pm-note">{t('opt.axesNote')}</div>
          <Components positive label="opt.moduli" values={e.young} change={(young) => law({ ...e, young })} />
          <Components positive pair label="opt.shear" values={e.shear} change={(shear) => law({ ...e, shear })} />
          <Components pair label="opt.poisson" values={e.poisson} change={(poisson) => law({ ...e, poisson })} />
        </>
      )}
    </>
  );
}
