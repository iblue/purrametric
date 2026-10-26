// The names in parameters for tests of the store, which has no features of its own: the regions of an extrusion.
import type { SpecNames } from './held';

/** Reads and replaces the regions of an extrusion; parameters of any other kind name nothing. */
export const REGION_NAMES: SpecNames = {
  names: (spec) => (spec.type === 'extrude' ? spec.regions : []),
  renamed: (spec, rename) => (spec.type === 'extrude' ? { ...spec, regions: spec.regions.map(rename) } : spec),
};
