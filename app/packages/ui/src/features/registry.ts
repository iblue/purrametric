// The registry of features: one module per kind. Everything that handles a feature of any kind goes through
// `withFeature`, which pairs the parameters with the module of their kind.
import type { NameId } from '@purrametric/protocol';
import type { Spec, SpecNames } from '@purrametric/store';

import { BOOLEAN_FEATURE } from './boolean-feature';
import { EXTRUDE_FEATURE } from './extrude-feature';
import { type FeatureKind, type FeatureModule, itemName, type SpecOf } from './feature-module';
import { FILLET_FEATURE } from './fillet-feature';
import { SKETCH_FEATURE } from './sketch-feature';

/** The module of every kind. */
export const FEATURES: { readonly [K in FeatureKind]: FeatureModule<K> } = {
  sketch: SKETCH_FEATURE,
  extrude: EXTRUDE_FEATURE,
  boolean: BOOLEAN_FEATURE,
  fillet: FILLET_FEATURE,
};

/** Works with parameters of any kind and the module of their kind. */
export type WithFeature<R> = <K extends FeatureKind>(module: FeatureModule<K>, spec: SpecOf<K>) => R;

/**
 * Calls `apply` with the parameters and the module of their kind.
 *
 * # Preconditions
 * None.
 */
export function withFeature<R>(spec: Spec, apply: WithFeature<R>): R {
  switch (spec.type) {
    case 'sketch':
      return apply(FEATURES.sketch, spec);
    case 'extrude':
      return apply(FEATURES.extrude, spec);
    case 'boolean':
      return apply(FEATURES.boolean, spec);
    case 'fillet':
      return apply(FEATURES.fillet, spec);
  }
}

/**
 * The names in the parameters of features, read and replaced through the fields of their kind: every name of a draft
 * is in a selection field of its page.
 */
export const SPEC_NAMES: SpecNames = {
  names: (spec) =>
    withFeature(spec, (module, typed) => [
      ...new Set(
        module
          .fields(typed)
          .flatMap((field) => field.items(typed))
          .map(itemName)
          .filter((name): name is NameId => name !== null),
      ),
    ]),
  renamed: (spec, rename) =>
    withFeature(spec, (module, typed) =>
      module.fields(typed).reduce((renamed, field) => field.renamed(renamed, rename), typed),
    ),
};
