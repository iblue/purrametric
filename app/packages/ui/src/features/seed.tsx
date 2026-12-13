// What a pattern or a mirror copies, its seed, on their pages: bodies, each picked by one of its faces in the 3D view,
// with what happens to their copies (as to the tool bodies of an extrusion: new bodies, or added to, removed from or
// intersected with bodies); features, each picked by its row in the feature tree, regenerated again at every copy or,
// as a Geometry pattern, copied as they built; or construction planes. Which features can be copied, and how, is the
// kernel's decision when the feature regenerates.
import type { NameId, Revived, Seed, ToolOperation } from '@purrametric/protocol';
import { type AppState, inputView } from '@purrametric/store';

import { CheckField, ChoiceField, type ChoiceOption, SelectionBox } from './fields';
import { nameListField, type PickedObject, pickedBody, type SpecField, startingBodies } from './feature-module';
import { OperationRows, operationScopeField } from './tool-body';

/** The seed in the parameters of a pattern or a mirror. */
export type SeedSpec = Revived<Seed>;

/** The kinds of seeds, as the page offers them. */
export type SeedKind = SeedSpec['type'];

/** Each copy a body of its own: the operation of the copies of a new seed of bodies. */
const NEW_BODIES: Revived<ToolOperation> = { type: 'newBody' };

/**
 * Bodies as the seed, each copy a body of its own.
 *
 * # Preconditions
 * None.
 */
export function bodiesSeed(bodies: readonly NameId[]): SeedSpec {
  return { type: 'bodies', bodies, operation: NEW_BODIES };
}

/** The options of the kind of the seed. */
const SEED_KINDS: readonly ChoiceOption<SeedKind>[] = [
  { value: 'features', label: 'seed.kind.features' },
  { value: 'bodies', label: 'seed.kind.bodies' },
  { value: 'planes', label: 'seed.kind.planes' },
];

/** The kinds of features that change no body and are no seed feature: inputs of the features that use them. */
const NO_SEED_KINDS: ReadonlySet<string> = new Set(['sketch', 'plane']);

/**
 * The seed a new pattern or mirror starts with: the features selected in the tree that change bodies, if any; else the
 * selected construction planes, if any; else the bodies of the selected faces, or the one body of the part
 * (`startingBodies`).
 *
 * # Preconditions
 * None.
 */
export function startingSeed(state: AppState): SeedSpec {
  const selected = (state.part?.features ?? []).filter((feature) => state.selection.includes(feature.name));
  const features = selected.filter((f) => !NO_SEED_KINDS.has(f.spec.type)).map((f) => f.name);
  const planes = selected.filter((f) => f.spec.type === 'plane').map((f) => f.name);
  if (features.length > 0) {
    return { type: 'features', features, geometry: false };
  }
  return planes.length > 0 ? { type: 'planes', planes } : bodiesSeed(startingBodies(state));
}

/**
 * The seed of the kind `kind` with the names `names`; bodies with the operation of their copies in `seed`, if it has
 * bodies; features with Geometry pattern as in `seed`, if it has features, else without.
 */
function seedOf(kind: SeedKind, names: readonly NameId[], seed?: SeedSpec): SeedSpec {
  switch (kind) {
    case 'bodies':
      return seed?.type === 'bodies' ? { ...seed, bodies: names } : bodiesSeed(names);
    case 'features':
      return { type: 'features', features: names, geometry: seed?.type === 'features' && seed.geometry };
    case 'planes':
      return { type: 'planes', planes: names };
  }
}

/** The names the seed holds: its bodies, features or planes. */
function namesOf(seed: SeedSpec): readonly NameId[] {
  switch (seed.type) {
    case 'bodies':
      return seed.bodies;
    case 'features':
      return seed.features;
    case 'planes':
      return seed.planes;
  }
}

/**
 * The seed switched to the kind `kind`, empty; the same seed if it is of that kind already.
 *
 * # Preconditions
 * None.
 */
export function withSeedKind(seed: SeedSpec, kind: SeedKind): SeedSpec {
  return seed.type === kind ? seed : seedOf(kind, []);
}

/** Whether the seed holds something to copy. */
export function seedComplete(seed: SeedSpec): boolean {
  return namesOf(seed).length > 0;
}

/**
 * The fields of a seed, one per kind, of which the page shows the one of the kind of the seed, and the field of the
 * scope of the operation of the copies of bodies.
 */
export type SeedFields<S> = Readonly<Record<SeedKind | 'scope', SpecField<S>>>;

/** What a field of a kind of seed shows and takes: its texts, what the view picks, and the name a pick stands for. */
const SEED_FIELDS: Readonly<
  Record<
    SeedKind,
    {
      readonly texts: Pick<SpecField<unknown>, 'id' | 'label' | 'hint' | 'kinds'>;
      readonly accept: (hit: PickedObject, state: AppState) => NameId | null;
    }
  >
> = {
  bodies: {
    texts: { id: 'bodies', label: 'seed.bodies', hint: 'seed.bodiesHint', kinds: ['face'] },
    accept: (hit, state) => pickedBody(hit, state),
  },
  features: {
    texts: { id: 'features', label: 'seed.features', hint: 'seed.featuresHint', kinds: ['face'] },
    accept: (hit, state) => {
      if (hit.kind === 'feature') {
        return hit.name;
      }
      return hit.kind === 'face' ? (inputView(state).faces.get(hit.name)?.feature ?? null) : null;
    },
  },
  planes: {
    texts: { id: 'planes', label: 'seed.planes', hint: 'seed.planesHint', kinds: ['plane'] },
    accept: (hit) => (hit.kind === 'plane' ? hit.name : null),
  },
};

/**
 * The fields of the seed of parameters of type `S` that hold it where `get` and `set` say, one per kind: the bodies,
 * each picked by one of its faces; the features, each picked by its row in the tree or by one of its faces (the feature
 * the kernel names for the face); the construction planes, picked
 * in the view or in the tree. A field holds nothing while the seed is of another kind; a pick into it switches the
 * seed to its kind. Renaming touches the seed only through the field of its kind.
 *
 * # Preconditions
 * `set` stores the seed so that `get` returns it.
 */
export function seedFields<S>(get: (spec: S) => SeedSpec, set: (spec: S, seed: SeedSpec) => S): SeedFields<S> {
  const field = (kind: SeedKind): SpecField<S> => {
    const { texts, accept } = SEED_FIELDS[kind];
    const names = nameListField<S>(
      texts,
      (spec) => {
        const seed = get(spec);
        return seed.type === kind ? namesOf(seed) : [];
      },
      (spec, list) => set(spec, seedOf(kind, list, get(spec))),
      (hit, _, state) => accept(hit, state),
    );
    return { ...names, renamed: (spec, rename) => (get(spec).type === kind ? names.renamed(spec, rename) : spec) };
  };
  const scope = operationScopeField<S>(
    (spec) => {
      const seed = get(spec);
      return seed.type === 'bodies' ? seed.operation : null;
    },
    (spec, operation) => {
      const seed = get(spec);
      return seed.type === 'bodies' ? set(spec, { ...seed, operation }) : spec;
    },
  );
  return { bodies: field('bodies'), features: field('features'), planes: field('planes'), scope };
}

/** Every field of `fields`, in the order the page lists them. */
export function allSeedFields<S>(fields: SeedFields<S>): readonly SpecField<S>[] {
  return [fields.features, fields.bodies, fields.scope, fields.planes];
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
 * The rows of a seed: its kind, the selection box of its kind, for bodies the operation of their copies with its
 * scope, for features whether they are a Geometry pattern, and whether the copies take the visual properties of their
 * originals.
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
      <SelectionBox field={fields[seed.type]} spec={spec} change={change} />
      {seed.type === 'bodies' && (
        <OperationRows
          operation={seed.operation}
          setOperation={(operation) => setSeed({ ...seed, operation })}
          scope={fields.scope}
          spec={spec}
          change={change}
        />
      )}
      {seed.type === 'features' && (
        <CheckField
          label="seed.geometry"
          checked={seed.geometry}
          change={(geometry) => setSeed({ ...seed, geometry })}
        />
      )}
      <CheckField label="seed.propagate" checked={propagate} change={setPropagate} />
    </>
  );
}
