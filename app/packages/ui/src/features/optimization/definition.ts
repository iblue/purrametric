// The editable study. All values are choices made on the page. Only the kernel resolves geometry,
// converts the engineering units and decides feasibility.

import type { EngineeringUnit, NameId } from '@purrametric/protocol';
import { type AppState, inputView } from '@purrametric/store';

import { RIGHT_ANGLE, PERCENT_PER_SHARE } from '../expression';
import { selectedBodies, type SpecOf } from '../feature-module';
import { DEFAULT_PLANE_CHOICE } from '../plane-choice';

export type Spec = SpecOf<'optimizeTopology'>;
export type Study = Spec['study'];
export type Region = Study['regions'][number];
export type Shape = Study['shapes'][number];
export type Load = Study['loads'][number];
export type Limit = Study['limits'][number];
export type Magnitude = Load['magnitude'];
export type Triple = readonly [number, number, number];
export type Material = Pick<Study, 'density' | 'strength' | 'elasticity'>;

/** Representative starting values, not material allowables. The complete properties go in the file. */
export const EXAMPLES = {
  aluminium: { density: 2700, strength: 300, elasticity: { type: 'isotropic', young: 70000, poisson: 0.33 } },
  steel: { density: 7850, strength: 450, elasticity: { type: 'isotropic', young: 210000, poisson: 0.3 } },
  polymer: {
    density: 1200,
    strength: 35,
    elasticity: {
      type: 'orthotropic',
      build: [0, 0, 1],
      bead: [1, 0, 0],
      young: [2800, 2200, 1500],
      shear: [900, 600, 700],
      poisson: [0.32, 0.28, 0.2],
    },
  },
} as const satisfies Record<string, Material>;

/** Two minutes for a new study, three percent compliance allowance in the cage fit. */
const INITIAL_SECONDS = 120;
const INITIAL_LOSS = 3;
/** Initial thickness in model millimetres. */
export const INITIAL_OFFSET = 1;
/** The initial six equal sectors form a wheel with six repeats. */
export const INITIAL_SECTORS = 6;
/** A conservative starting inclination of 45 degrees from the layer normal. */
export const INITIAL_OVERHANG = RIGHT_ANGLE / 2;
/** Angular or axial references start perpendicular to the Top plane. */
export const Z_AXIS = { type: 'base', axis: 'Z' } as const;
/** Initial force direction, downward along the World Z axis. */
export const DOWN: Triple = [0, 0, -1];
/** First mass budget as a share of the design space, adjustable or removable. */
const INITIAL_SHARE = 0.6;
/** Suggested positive load and limit magnitudes in their default display units. */
const FORCE_N = 100;
const PRESSURE_BAR = 1;
const TORQUE_NM = 1;
const STRENGTH_SHARE = 0.5;
const DISPLACEMENT_MM = 1;

/** All compatible units, with the default first. */
const FORCE_UNITS = ['newton', 'kilonewton', 'poundForce'] as const;
const PRESSURE_UNITS = ['bar', 'pascal', 'kilopascal', 'megapascal', 'psi', 'ksi'] as const;
const TORQUE_UNITS = ['newtonMetre', 'newtonMillimetre', 'poundFoot', 'poundInch'] as const;
export const LIMIT_UNITS: Record<Limit['type'], readonly EngineeringUnit[]> = {
  mass: ['percent', 'gram', 'kilogram', 'pound', 'ounce'],
  stress: ['percent', ...PRESSURE_UNITS],
  displacement: ['millimetre', 'centimetre', 'metre', 'inch'],
};

/** Units that can be used to enter this loading. */
export function loadUnits(kind: Load['loading']['type']): readonly EngineeringUnit[] {
  switch (kind) {
    case 'normal':
    case 'force':
      return FORCE_UNITS;
    case 'pressure':
      return PRESSURE_UNITS;
    case 'circle':
    case 'torque':
      return TORQUE_UNITS;
  }
}

/** Initial values for one limit. */
export function newLimit(type: Limit['type']): Limit {
  switch (type) {
    case 'mass':
      return { type, maximum: { value: INITIAL_SHARE * PERCENT_PER_SHARE, unit: 'percent' } };
    case 'stress':
      return { type, maximum: { value: STRENGTH_SHARE * PERCENT_PER_SHARE, unit: 'percent' } };
    case 'displacement':
      return { type, maximum: { value: DISPLACEMENT_MM, unit: 'millimetre' } };
  }
}

/** Preserves the magnitude across changes of direction within a physical dimension. */
export function newLoad(type: Load['loading']['type'], previous?: Load): Load {
  const prior = previous?.magnitude;
  const faces = previous?.faces ?? [];
  const keep = prior && loadUnits(type).includes(prior.unit) ? prior : undefined;
  switch (type) {
    case 'force':
    case 'normal':
      return {
        loading: type === 'normal' ? { type } : { type, vector: DOWN },
        faces: type === 'normal' ? [] : faces,
        magnitude: keep ?? { value: FORCE_N, unit: 'newton' },
      };
    case 'pressure':
      return { loading: { type }, faces, magnitude: keep ?? { value: PRESSURE_BAR, unit: 'bar' } };
    case 'torque':
    case 'circle':
      return {
        loading: type === 'circle' ? { type, edge: null } : { type, vector: [0, 0, 1] },
        faces,
        magnitude: keep ?? { value: TORQUE_NM, unit: 'newtonMetre' },
      };
  }
}

/** One new shape constraint, with a plane or axis that can also be picked. */
export function newShape(type: Shape['type']): Shape {
  switch (type) {
    case 'mirror':
      return { type, plane: DEFAULT_PLANE_CHOICE };
    case 'rotation':
      return { type, axis: Z_AXIS, count: INITIAL_SECTORS };
    case 'extrude':
      return { type, direction: { type: 'axis', axis: Z_AXIS, flip: false } };
    case 'print':
      return { type, direction: { type: 'axis', axis: Z_AXIS, flip: false }, overhang: INITIAL_OVERHANG };
  }
}

/** A selected solid, or the only solid, starts as the source. Ambiguous selections wait for a pick. */
export function newOptimization(state: AppState): Spec {
  const solids = inputView(state).bodies.filter((body) => body.solid);
  const selected = selectedBodies(state, true);
  const source = selected.length === 1 ? selected[0] : solids.length === 1 ? solids[0]?.name : null;
  return {
    type: 'optimizeTopology',
    study: {
      deferred: false,
      source: source ?? null,
      resolution: { type: 'adaptive' },
      timeSeconds: INITIAL_SECONDS,
      stiffnessLoss: INITIAL_LOSS,
      minimumFeature: null,
      ...EXAMPLES.aluminium,
      regions: [],
      shapes: [],
      fixtures: [[]],
      loads: [newLoad('force')],
      limits: [newLimit('mass')],
    },
  };
}

/** Sets one or several study fields together. */
export function changed(spec: Spec, patch: Partial<Study>): Spec {
  return { ...spec, study: { ...spec.study, ...patch } };
}

/** Changing the domain clears only domain-specific selections. */
export function withSource(spec: Spec, source: NameId | null): Spec {
  if (source === spec.study.source) return spec;
  return changed(spec, {
    source,
    regions: spec.study.regions.map((r) =>
      r.type === 'faces' ? { ...r, faces: [] } : { ...r, bodies: r.bodies.filter((body) => body !== source) },
    ),
    fixtures: spec.study.fixtures.map(() => []),
    loads: spec.study.loads.map((l) => ({
      ...l,
      faces: [],
      loading: l.loading.type === 'circle' ? { ...l.loading, edge: null } : l.loading,
    })),
  });
}

/** All required selections have been made. Feasibility is decided by the kernel on Run. */
export function complete({ study: s }: Spec): boolean {
  return (
    s.source !== null &&
    s.regions.every((r) => (r.type === 'faces' ? r.faces : r.bodies).length > 0) &&
    s.fixtures.length > 0 &&
    s.fixtures.every((faces) => faces.length > 0) &&
    s.loads.length > 0 &&
    s.loads.every(
      (l) => l.faces.length > 0 && l.magnitude.value !== 0 && (l.loading.type !== 'circle' || l.loading.edge !== null),
    ) &&
    s.limits.every((l) => l.maximum.unit !== 'percent' || l.maximum.value <= PERCENT_PER_SHARE)
  );
}
