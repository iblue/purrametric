// Instances to vary of a pattern of features on its page: numbers of the seed (parameters of seed features, dimensions
// of the sketches they use) that change from instance to instance by an increment per direction, and instances with
// numbers of their own. Which numbers a seed feature has,
// with its values and units, the kernel tells with the preview; the page only lists and edits them.
import type { FeatureParameter, NameId, Revived, SeedParameterView, VariedNumber, Vary } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';
import { useState } from 'react';

import { useAppState, useNameLabel, useTranslate } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { CheckField, ChoiceField, type CodeOption, MeasureField, WholeNumberField } from './fields';

/** Instances to vary in the parameters of a pattern. */
export type VarySpec = Revived<Vary>;

/** A number of a seed feature as the kernel reports it. */
type SeedParameter = Revived<SeedParameterView>;

/** No numbers: one array, so that a selector that finds none returns the same value every time. */
const NO_NUMBERS: readonly SeedParameter[] = [];

/** Instances to vary of a new pattern: none. */
export const NO_VARY: VarySpec = { variations: [], modified: [] };

/** The least index of an instance along a direction: the seed. */
const FIRST_INDEX = 1;

/** A number of the seed that can vary: a parameter of a seed feature or a dimension of a sketch. */
type Number = Revived<VariedNumber>;

/**
 * A key that tells numbers of the seed apart: the feature or sketch, and the kind of the parameter with its set and its
 * control, or the dimension.
 *
 * # Preconditions
 * None.
 */
export function parameterKey(feature: NameId, number: Number): string {
  if (number.type === 'dimension') {
    return `${feature}:dimension:${number.dimension}`;
  }
  const { parameter } = number;
  if ('control' in parameter) {
    return `${feature}:${parameter.type}:${parameter.set}:${parameter.control}`;
  }
  return 'set' in parameter ? `${feature}:${parameter.type}:${parameter.set}` : `${feature}:${parameter.type}`;
}

/**
 * The text of a number of a feature's parameters, e.g. "Radius 2" for the radius of the second set of a fillet, and
 * "Radius at control point 2.1" for the first control of that set.
 */
const PARAMETER_LABELS: Readonly<Record<Revived<FeatureParameter>['type'], MessageKey>> = {
  extent: 'parameter.extent',
  first: 'parameter.first',
  second: 'parameter.second',
  radius: 'parameter.radius',
  chamferFirst: 'parameter.chamferFirst',
  chamferSecond: 'parameter.chamferSecond',
  chamferAngle: 'parameter.chamferAngle',
  controlSize: 'parameter.controlSize',
  controlRho: 'parameter.controlRho',
  controlFraction: 'parameter.controlFraction',
  distance: 'parameter.distance',
  angle: 'parameter.angle',
  twist: 'parameter.twist',
  holeDiameter: 'parameter.holeDiameter',
  holeDepth: 'parameter.holeDepth',
  headDiameter: 'parameter.headDiameter',
  headDepth: 'parameter.headDepth',
};

/**
 * The numbers of the seed features of the open page of a pattern, as the kernel reported them with the preview shown
 * (or the one still in view while the next is pending).
 *
 * # Preconditions
 * None; without a pattern's page or a preview, none.
 */
export function pageSeedParameters(state: Pick<AppState, 'mode'>): readonly SeedParameter[] {
  const { mode } = state;
  if (mode.kind !== 'editFeature') {
    return NO_NUMBERS;
  }
  const answer = shownAnswer(mode.draft.preview);
  return answer?.status === 'shown' ? answer.seedParameters : NO_NUMBERS;
}

/**
 * The instances to vary with the number `number` varied, by no increment yet; unchanged if it varies already.
 *
 * # Preconditions
 * None.
 */
export function withVariation(vary: VarySpec, number: SeedParameter): VarySpec {
  const key = parameterKey(number.feature, number.number);
  if (vary.variations.some((v) => parameterKey(v.feature, v.number) === key)) {
    return vary;
  }
  return {
    ...vary,
    variations: [...vary.variations, { feature: number.feature, number: number.number, first: 0, second: 0 }],
  };
}

/** The modified instance of `vary` with the index (`first`, `second`), or one with nothing of its own yet. */
function modifiedAt(vary: VarySpec, first: number, second: number): Revived<Vary>['modified'][number] {
  return (
    vary.modified.find((m) => m.index.first === first && m.index.second === second) ?? {
      index: { first, second },
      values: [],
      first: null,
      second: null,
    }
  );
}

/** The instances to vary with `modified` in place of the modified instance of its index, last if it is new. */
function withModified(vary: VarySpec, modified: Revived<Vary>['modified'][number]): VarySpec {
  const same = (m: typeof modified) =>
    m.index.first === modified.index.first && m.index.second === modified.index.second;
  return vary.modified.some(same)
    ? { ...vary, modified: vary.modified.map((m) => (same(m) ? modified : m)) }
    : { ...vary, modified: [...vary.modified, modified] };
}

/**
 * The instances to vary with the instance (`first`, `second`) given the value `value` for the number `number`, in
 * place of a value it had for it.
 *
 * # Preconditions
 * None.
 */
export function withModifiedValue(
  vary: VarySpec,
  first: number,
  second: number,
  number: SeedParameter,
  value: number,
): VarySpec {
  const key = parameterKey(number.feature, number.number);
  const modified = modifiedAt(vary, first, second);
  const own = { feature: number.feature, number: number.number, value };
  return withModified(vary, {
    ...modified,
    values: [...modified.values.filter((v) => parameterKey(v.feature, v.number) !== key), own],
  });
}

/**
 * The instances to vary with the instance (`first`, `second`) given its own place `place` along the direction or arm
 * `along`, or none to take the place its index gives.
 *
 * # Preconditions
 * None.
 */
export function withModifiedPlace(
  vary: VarySpec,
  first: number,
  second: number,
  along: 'first' | 'second',
  place: number | null,
): VarySpec {
  return withModified(vary, { ...modifiedAt(vary, first, second), [along]: place });
}

/** Properties of the rows of the instances to vary. */
export interface VaryRowsProps {
  readonly vary: VarySpec;
  readonly change: (vary: VarySpec) => void;
  /** Whether the pattern has a second direction or arm, along which an increment applies too. */
  readonly twoDirections: boolean;
  /** The unit of the place of an instance: a length along a direction, an angle about an axis. */
  readonly placeUnit: 'length' | 'angle';
}

/**
 * The instances to vary: per varied number its increments and a button that stops varying it, and a choice that adds
 * a number to vary, for features as the seed (the numbers the preview names); per modified instance its own place
 * along each direction and its own values, a button that removes it, and the rows that add an instance or a value.
 */
export function VaryRows({ vary, change, twoDirections, placeUnit }: VaryRowsProps) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const numbers = useAppState(pageSeedParameters);
  const [index, setIndex] = useState({ first: 2, second: 1 });
  const find = (feature: NameId, number: Number) =>
    numbers.find((n) => parameterKey(n.feature, n.number) === parameterKey(feature, number));
  const text = (feature: NameId, number: Number) => {
    if (number.type === 'dimension') {
      return `${nameLabel(feature)}: ${nameLabel(number.dimension)}`;
    }
    const { parameter } = number;
    const control = 'control' in parameter ? `.${parameter.control + 1}` : '';
    const set = 'set' in parameter ? ` ${parameter.set + 1}${control}` : '';
    return `${nameLabel(feature)}: ${t(PARAMETER_LABELS[parameter.type])}${set}`;
  };
  const options: readonly CodeOption<string>[] = [
    { value: '', code: t('pattern.varyChoose') },
    ...numbers.map((n) => ({ value: parameterKey(n.feature, n.number), code: text(n.feature, n.number) })),
  ];
  const chosen = (key: string) => numbers.find((n) => parameterKey(n.feature, n.number) === key);
  const remove = (onClick: () => void) => (
    <button type="button" className="pm-x" title={t('pm.removeItem')} aria-label={t('pm.removeItem')} onClick={onClick}>
      {t('pm.removeSymbol')}
    </button>
  );
  const alongs: readonly ('first' | 'second')[] = twoDirections ? ['first', 'second'] : ['first'];
  return (
    <>
      {numbers.length === 0 && <div className="pm-selhint">{t('pattern.varyHint')}</div>}
      {vary.variations.map((variation, i) => {
        const unit = find(variation.feature, variation.number)?.angle === true ? 'angle' : 'length';
        const set = (next: typeof variation) =>
          change({ ...vary, variations: vary.variations.map((v, k) => (k === i ? next : v)) });
        return (
          <div key={parameterKey(variation.feature, variation.number)} className="pm-selwrap">
            <div className="pm-label">
              {text(variation.feature, variation.number)}
              {remove(() => change({ ...vary, variations: vary.variations.filter((_, k) => k !== i) }))}
            </div>
            <MeasureField
              label="pattern.varyFirst"
              unit={unit}
              range="any"
              value={variation.first}
              change={(first) => set({ ...variation, first })}
            />
            {twoDirections && (
              <MeasureField
                label="pattern.varySecond"
                unit={unit}
                range="any"
                value={variation.second}
                change={(second) => set({ ...variation, second })}
              />
            )}
          </div>
        );
      })}
      {numbers.length > 0 && (
        <ChoiceField
          label="pattern.varyAdd"
          value=""
          options={options}
          change={(key) => {
            const number = chosen(key);
            if (number !== undefined) {
              change(withVariation(vary, number));
            }
          }}
        />
      )}
      {vary.modified.map((modified) => {
        const { first, second } = modified.index;
        return (
          <div key={`${first}-${second}`} className="pm-selwrap">
            <div className="pm-label">
              {t('pattern.instance', { first, second })}
              {remove(() => change({ ...vary, modified: vary.modified.filter((m) => m !== modified) }))}
            </div>
            {alongs.map((along) => {
              const place = modified[along];
              return (
                <div key={along}>
                  <CheckField
                    label={along === 'first' ? 'pattern.ownPlaceFirst' : 'pattern.ownPlaceSecond'}
                    checked={place !== null}
                    change={(own) => change(withModifiedPlace(vary, first, second, along, own ? 0 : null))}
                  />
                  {place !== null && (
                    <MeasureField
                      label="pattern.ownPlace"
                      unit={placeUnit}
                      range="any"
                      value={place}
                      change={(next) => change(withModifiedPlace(vary, first, second, along, next))}
                    />
                  )}
                </div>
              );
            })}
            {modified.values.map((value) => {
              const number = find(value.feature, value.number);
              return (
                <div key={parameterKey(value.feature, value.number)}>
                  <div className="pm-label">
                    {text(value.feature, value.number)}
                    {remove(() =>
                      change(withModified(vary, { ...modified, values: modified.values.filter((v) => v !== value) })),
                    )}
                  </div>
                  <MeasureField
                    label="pattern.modifiedValue"
                    unit={number?.angle === true ? 'angle' : 'length'}
                    range="any"
                    value={value.value}
                    change={(next) => {
                      if (number !== undefined) {
                        change(withModifiedValue(vary, first, second, number, next));
                      }
                    }}
                  />
                </div>
              );
            })}
          </div>
        );
      })}
      <WholeNumberField
        label="pattern.modifiedFirst"
        value={index.first}
        min={FIRST_INDEX}
        change={(first) => setIndex({ ...index, first })}
      />
      {twoDirections && (
        <WholeNumberField
          label="pattern.modifiedSecond"
          value={index.second}
          min={FIRST_INDEX}
          change={(second) => setIndex({ ...index, second })}
        />
      )}
      <div className="pm-buttons">
        <button
          type="button"
          className="pm-btn"
          onClick={() => change(withModified(vary, modifiedAt(vary, index.first, index.second)))}
        >
          {t('pattern.modifiedInstanceAdd')}
        </button>
      </div>
      {numbers.length > 0 && (
        <ChoiceField
          label="pattern.modifiedAdd"
          value=""
          options={options}
          change={(key) => {
            const number = chosen(key);
            if (number !== undefined) {
              change(withModifiedValue(vary, index.first, index.second, number, number.value));
            }
          }}
        />
      )}
    </>
  );
}
