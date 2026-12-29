// Source, resolution and elastic law. Material examples populate all engineering inputs.

import type { OptimizationGuidesView, Revived } from '@purrametric/protocol';

import { useTranslate, useUi } from '../../context';
import { formatNumber, type MessageKey } from '../../i18n/i18n';
import { ChoiceField, MeasureField, SelectionBox, ValueRow } from '../fields';
import { changed, EXAMPLES, NORMAL_LEVEL, type Material } from './definition';
import { Components, type Editor } from './inputs';
import { SOURCE } from './selection';

/** Automatic levels ordered as on the wire. */
export const LEVELS = ['opt.coarse', 'opt.medium', 'opt.fine', 'opt.veryFine', 'opt.ultraFine'] as const;
/** Initial volume in mm³ when the automatic pitch is not available yet. */
const CUBIC_MILLIMETRE = 1;

/** Design domain and fitted grid, with the requested voxel volume retained in manual mode. */
export function Setup({ spec, change, guides }: Editor & { readonly guides: Revived<OptimizationGuidesView> | null }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const r = spec.study.resolution;
  const volume = guides ? guides.pitch ** 3 : CUBIC_MILLIMETRE;
  return (
    <>
      <SelectionBox field={SOURCE} spec={spec} change={change} />
      <ValueRow label="opt.objective" value={t('opt.stiffness')} />
      <ChoiceField
        label="opt.resolution"
        value={r.type}
        options={[
          { value: 'automatic', label: 'opt.automatic' },
          { value: 'manual', label: 'opt.manual' },
        ]}
        change={(type) =>
          change(changed(spec, { resolution: type === 'automatic' ? { type, level: NORMAL_LEVEL } : { type, volume } }))
        }
      />
      {r.type === 'automatic' ? (
        <label className="opt-resolution">
          <span>
            <span>{t('opt.coarse')}</span>
            <span>{t('opt.ultraFine')}</span>
          </span>
          <input
            type="range"
            min={0}
            max={LEVELS.length - 1}
            step={1}
            value={r.level}
            aria-label={t('opt.fineness')}
            aria-valuetext={t(LEVELS[r.level] ?? 'opt.fine')}
            onChange={(e) =>
              change(changed(spec, { resolution: { type: 'automatic', level: e.target.valueAsNumber } }))
            }
          />
          <output>{t(LEVELS[r.level] ?? 'opt.fine')}</output>
        </label>
      ) : (
        <MeasureField
          label="opt.voxel"
          unit="factor"
          value={r.volume}
          suffix={t('unit.mm3')}
          change={(value) => change(changed(spec, { resolution: { type: 'manual', volume: value } }))}
        />
      )}
      {guides && (
        <div className="opt-grid">
          <ValueRow
            label="opt.grid"
            value={t('opt.dimensions', {
              x: guides.dimensions[0],
              y: guides.dimensions[1],
              z: guides.dimensions[2],
            })}
          />
          {r.type === 'automatic' && (
            <ValueRow
              label="opt.voxel"
              value={t('opt.value', { value: formatNumber(locale, volume), unit: t('unit.mm3') })}
            />
          )}
        </div>
      )}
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
