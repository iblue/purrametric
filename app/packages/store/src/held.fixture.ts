// The names in parameters for tests of the store, which has no features of its own: the profile of an extrusion.
import type { SpecNames } from './held';

/** Reads and replaces the profile of an extrusion; parameters of any other kind name nothing. */
export const REGION_NAMES: SpecNames = {
  names: (spec) => (spec.type === 'extrude' ? spec.profile : []),
  renamed: (spec, rename) => (spec.type === 'extrude' ? { ...spec, profile: spec.profile.map(rename) } : spec),
};
