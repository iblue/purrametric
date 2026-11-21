// What a pattern or a mirror copies, its seed, on their pages: bodies, each picked by one of its faces in the 3D view,
// or features, each picked by its row in the feature tree. Which features can be copied, and how, is the kernel's
// decision when the feature regenerates.
import type { NameId, Revived, Seed } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';

import { CheckField, ChoiceField, type ChoiceOption, SelectionBox } from './fields';
import { nameListField, pickedBody, type SpecField, startingBodies } from './feature-module';

/** The seed in the parameters of a pattern or a mirror. */
export type SeedSpec = Revived<Seed>;

/** The kinds of seeds, as the page offers them. */
type SeedKind = SeedSpec['type'];

/** The options of the kind of the seed. */
const SEED_KINDS: readonly ChoiceOption<SeedKind>[] = [
  { value: 'features', label: 'seed.kind.features' },
  { value: 'bodies', label: 'seed.kind.bodies' },
];

/** The kinds of features that change no body and are no seed: they are inputs of the features that use them. */
const NO_SEED_KINDS: ReadonlySet<string> = new Set(['sketch', 'plane']);

/**
 * The seed a new pattern or mirror starts with: the features selected in the tree, if any that changes bodies is;
 * else the bodies of the selected faces, or the one body of the part (`startingBodies`).
 *
 * # Preconditions
 * None.
 */
export function startingSeed(state: AppState): SeedSpec {
  const features = (state.part?.features ?? [])
    .filter((feature) => state.selection.includes(feature.name) && !NO_SEED_KINDS.has(feature.spec.type))
    .map((feature) => feature.name);
  return features.length > 0 ? { type: 'features', features } : { type: 'bodies', bodies: startingBodies(state) };
}

/**
 * The seed switched to the kind `kind`, empty; the same seed if it is of that kind already.
 *
 * # Preconditions
 * None.
 */
export function withSeedKind(seed: SeedSpec, kind: SeedKind): SeedSpec {
  if (seed.type === kind) {
    return seed;
  }
  return kind === 'bodies' ? { type: 'bodies', bodies: [] } : { type: 'features', features: [] };
}

/** Whether the seed holds something to copy. */
export function seedComplete(seed: SeedSpec): boolean {
  return (seed.type === 'bodies' ? seed.bodies : seed.features).length > 0;
}

/** The bodies of the seed; none for features. */
function bodiesOf(seed: SeedSpec): readonly NameId[] {
  return seed.type === 'bodies' ? seed.bodies : [];
}

/** The features of the seed; none for bodies. */
function featuresOf(seed: SeedSpec): readonly NameId[] {
  return seed.type === 'features' ? seed.features : [];
}

/** The fields of a seed: the bodies and the features, of which the page shows the one of the kind of the seed. */
export interface SeedFields<S> {
  readonly bodies: SpecField<S>;
  readonly features: SpecField<S>;
}

/**
 * The fields of the seed of parameters of type `S` that hold it where `get` and `set` say: the bodies, each picked by
 * one of its faces, and the features, each picked by its row in the tree. A field holds nothing while the seed is of
 * the other kind; a pick into it switches the seed to its kind.
 *
 * # Preconditions
 * `set` stores the seed so that `get` returns it.
 */
export function seedFields<S>(get: (spec: S) => SeedSpec, set: (spec: S, seed: SeedSpec) => S): SeedFields<S> {
  const bodies = nameListField<S>(
    { id: 'bodies', label: 'seed.bodies', hint: 'seed.bodiesHint', kinds: ['face'] },
    (spec) => bodiesOf(get(spec)),
    (spec, names) => set(spec, { type: 'bodies', bodies: names }),
    (hit, _, state) => pickedBody(hit, state),
  );
  const features = nameListField<S>(
    { id: 'features', label: 'seed.features', hint: 'seed.featuresHint', kinds: [] },
    (spec) => featuresOf(get(spec)),
    (spec, names) => set(spec, { type: 'features', features: names }),
    (hit) => (hit.kind === 'feature' ? hit.name : null),
  );
  // Renaming touches the seed only through the field of its kind: the other holds nothing and must not switch it.
  return {
    bodies: {
      ...bodies,
      renamed: (spec, rename) => (get(spec).type === 'bodies' ? bodies.renamed(spec, rename) : spec),
    },
    features: {
      ...features,
      renamed: (spec, rename) => (get(spec).type === 'features' ? features.renamed(spec, rename) : spec),
    },
  };
}

/**
 * The field of `fields` that holds the seed as it is: the features or the bodies.
 *
 * # Preconditions
 * None.
 */
export function activeSeedField<S>(fields: SeedFields<S>, seed: SeedSpec): SpecField<S> {
  return seed.type === 'features' ? fields.features : fields.bodies;
}

/** Properties of the rows of a seed. */
export interface SeedRowsProps<S> {
  readonly fields: SeedFields<S>;
  readonly spec: S;
  readonly seed: SeedSpec;
  readonly change: (spec: S) => void;
  readonly setSeed: (seed: SeedSpec) => void;
  /** Whether the copies take the looks and the cosmetic threads of their originals. */
  readonly propagate: boolean;
  readonly setPropagate: (propagate: boolean) => void;
}

/**
 * The rows of a seed: its kind, the selection box of the features or of the bodies, and whether the copies take the
 * visual properties of their originals.
 */
export function SeedRows<S>({ fields, spec, seed, change, setSeed, propagate, setPropagate }: SeedRowsProps<S>) {
  return (
    <>
      <ChoiceField
        label="seed.kind"
        value={seed.type}
        options={SEED_KINDS}
        change={(kind) => setSeed(withSeedKind(seed, kind))}
      />
      <SelectionBox field={activeSeedField(fields, seed)} spec={spec} change={change} />
      <CheckField label="seed.propagate" checked={propagate} change={setPropagate} />
    </>
  );
}
