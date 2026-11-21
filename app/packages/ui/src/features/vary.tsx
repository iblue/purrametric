// Instances to vary of a pattern of features on its page: numbers of the seed (parameters of seed features, dimensions
// of the sketches they use) that change from instance to instance by an increment per direction, and instances with
// numbers of their own. Which numbers a seed feature has,
// with its values and units, the kernel tells with the preview; the page only lists and edits them.
import type { FeatureParameter, NameId, Revived, SeedParameterView, VariedNumber, Vary } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';
import { useState } from 'react';

import { useAppState, useNameLabel, useTranslate } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { ChoiceField, type CodeOption, MeasureField, WholeNumberField } from './fields';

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
 * A key that tells numbers of the seed apart: the feature or sketch, and the kind of the parameter with its set, or the
 * dimension.
 *
 * # Preconditions
 * None.
 */
export function parameterKey(feature: NameId, number: Number): string {
  if (number.type === 'dimension') {
    return `${feature}:dimension:${number.dimension}`;
  }
  const { parameter } = number;
  return 'set' in parameter ? `${feature}:${parameter.type}:${parameter.set}` : `${feature}:${parameter.type}`;
}

/** The text of a number of a feature's parameters, e.g. "Radius 2" for the radius of the second set of a fillet. */
const PARAMETER_LABELS: Readonly<Record<Revived<FeatureParameter>['type'], MessageKey>> = {
  extent: 'parameter.extent',
  first: 'parameter.first',
  second: 'parameter.second',
  radius: 'parameter.radius',
  chamferFirst: 'parameter.chamferFirst',
  chamferSecond: 'parameter.chamferSecond',
  chamferAngle: 'parameter.chamferAngle',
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
  const own = { feature: number.feature, number: number.number, value };
  const at = vary.modified.findIndex((m) => m.index.first === first && m.index.second === second);
  if (at < 0) {
    return { ...vary, modified: [...vary.modified, { index: { first, second }, values: [own] }] };
  }
  return {
    ...vary,
    modified: vary.modified.map((m, i) =>
      i === at ? { ...m, values: [...m.values.filter((v) => parameterKey(v.feature, v.number) !== key), own] } : m,
    ),
  };
}

/** Properties of the rows of the instances to vary. */
export interface VaryRowsProps {
  readonly vary: VarySpec;
  readonly change: (vary: VarySpec) => void;
  /** Whether the pattern has a second direction or arm, along which an increment applies too. */
  readonly twoDirections: boolean;
}

/**
 * The instances to vary: per varied number its increments and a button that stops varying it, a choice that adds a
 * number to vary; per modified instance its values with a button that removes each, and the rows that give an
 * instance a value of its own.
 */
export function VaryRows({ vary, change, twoDirections }: VaryRowsProps) {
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
    const set = 'set' in parameter ? ` ${parameter.set + 1}` : '';
    return `${nameLabel(feature)}: ${t(PARAMETER_LABELS[parameter.type])}${set}`;
  };
  const options: readonly CodeOption<string>[] = [
    { value: '', code: t('pattern.varyChoose') },
    ...numbers.map((n) => ({ value: parameterKey(n.feature, n.number), code: text(n.feature, n.number) })),
  ];
  const chosen = (key: string) => numbers.find((n) => parameterKey(n.feature, n.number) === key);
  if (numbers.length === 0) {
    return <div className="pm-selhint">{t('pattern.varyHint')}</div>;
  }
  return (
    <>
      {vary.variations.map((variation, i) => {
        const unit = find(variation.feature, variation.number)?.angle === true ? 'angle' : 'length';
        const set = (next: typeof variation) =>
          change({ ...vary, variations: vary.variations.map((v, k) => (k === i ? next : v)) });
        return (
          <div key={parameterKey(variation.feature, variation.number)} className="pm-selwrap">
            <div className="pm-label">
              {text(variation.feature, variation.number)}
              <button
                type="button"
                className="pm-x"
                title={t('pm.removeItem')}
                aria-label={t('pm.removeItem')}
                onClick={() => change({ ...vary, variations: vary.variations.filter((_, k) => k !== i) })}
              >
                {t('pm.removeSymbol')}
              </button>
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
      {vary.modified.flatMap((modified) =>
        modified.values.map((value) => {
          const unit = find(value.feature, value.number)?.angle === true ? 'angle' : 'length';
          const { first, second } = modified.index;
          const number = find(value.feature, value.number);
          return (
            <div key={`${first}-${second}-${parameterKey(value.feature, value.number)}`} className="pm-selwrap">
              <div className="pm-label">
                {t('pattern.instance', { first, second })} · {text(value.feature, value.number)}
                <button
                  type="button"
                  className="pm-x"
                  title={t('pm.removeItem')}
                  aria-label={t('pm.removeItem')}
                  onClick={() =>
                    change({
                      ...vary,
                      modified: vary.modified
                        .map((m) => (m === modified ? { ...m, values: m.values.filter((v) => v !== value) } : m))
                        .filter((m) => m.values.length > 0),
                    })
                  }
                >
                  {t('pm.removeSymbol')}
                </button>
              </div>
              <MeasureField
                label="pattern.modifiedValue"
                unit={unit}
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
        }),
      )}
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
    </>
  );
}
