// The registry of features: one module per kind. Everything that handles a feature of any kind goes through
// `withFeature`, which pairs the parameters with the module of their kind.
import type { Spec } from '@purrametric/store';

import { EXTRUDE_FEATURE } from './extrude-feature';
import type { FeatureKind, FeatureModule, SpecOf } from './feature-module';
import { FILLET_FEATURE } from './fillet-feature';
import { SKETCH_FEATURE } from './sketch-feature';

/** The module of every kind. */
export const FEATURES: { readonly [K in FeatureKind]: FeatureModule<K> } = {
  sketch: SKETCH_FEATURE,
  extrude: EXTRUDE_FEATURE,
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
    case 'fillet':
      return apply(FEATURES.fillet, spec);
  }
}
