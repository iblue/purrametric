// Study selections in display order. Body picks may reach the other solids.
// The viewer isolates the source for boundary conditions and the kernel checks membership again.

import type { NameId } from '@purrametric/protocol';
import { type AppState, type FeatureDraft, inputView, shownAnswer, studyInputs } from '@purrametric/store';

import { type PickedObject, type SpecField, nameListField, optionalNameField, pickedSolid } from '../feature-module';
import { axisChoiceField } from '../pattern';
import { planeChoiceField } from '../plane-choice';
import { type Load, type Region, type Shape, type Spec, Z_AXIS, changed, withSource } from './definition';

type Field = SpecField<Spec>;

/** Orientation and Face selections refer to the current source, even if a tree pick bypasses isolation. */
function sourceFace(hit: PickedObject, spec: Spec, state: AppState): NameId | null {
  return hit.kind === 'face' && pickedSolid(hit, state) === spec.study.source && spec.study.source !== null
    ? hit.name
    : null;
}

const sourceField = optionalNameField<Spec>(
  { id: 'source', label: 'opt.source', hint: 'opt.sourceHint', kinds: ['face'] },
  (s) => s.study.source,
  withSource,
  (hit, _, state) => pickedSolid(hit, state),
);

/** Renumbering references in a new session preserves all other picks. */
export const SOURCE: Field = {
  ...sourceField,
  renamed: (s, rename) => (s.study.source === null ? s : changed(s, { source: rename(s.study.source) })),
};

/** A selection of successive bodies or a set of Faces to offset. */
export function regionField(index: number, region: Region): Field {
  const id = `region:${index}`;
  if (region.type === 'bodies') {
    return nameListField<Spec>(
      { id, label: 'opt.bodies', hint: 'opt.maskHint', kinds: ['face'] },
      () => region.bodies,
      (s, bodies) => changed(s, { regions: s.study.regions.with(index, { ...region, bodies }) }),
      (hit, s, state) => {
        const body = pickedSolid(hit, state);
        return body === s.study.source ? null : body;
      },
    );
  }
  return nameListField<Spec>(
    { id, label: 'opt.faces', hint: 'opt.faceHint', kinds: ['face'] },
    () => region.faces,
    (s, faces) => changed(s, { regions: s.study.regions.with(index, { ...region, faces }) }),
    sourceFace,
  );
}

/** A picked symmetry plane or the object defining an axis or normal. */
export function shapeField(index: number, shape: Shape): Field | null {
  const id = `shape:${index}`;
  const set = (s: Spec, next: Shape) => changed(s, { shapes: s.study.shapes.with(index, next) });
  if (shape.type === 'mirror') {
    return planeChoiceField<Spec>(
      { id, label: 'opt.plane' },
      () => shape.plane,
      (s, plane) => set(s, { ...shape, plane }),
    );
  }
  if (shape.type === 'rotation') {
    const field = axisChoiceField<Spec>(
      { id, label: 'opt.axis', hint: 'opt.axisHint' },
      () => shape.axis,
      (s, axis) => set(s, { ...shape, axis }),
      Z_AXIS,
    );
    return {
      ...field,
      pick: (s, hit, state) => {
        if (hit.kind === 'plane' || (hit.kind === 'face' && inputView(state).faces.get(hit.name)?.planar)) return null;
        return field.pick(s, hit, state);
      },
    };
  }
  const direction = shape.direction;
  if (direction.type === 'vector') return null;
  return axisChoiceField<Spec>(
    { id, label: 'opt.axisPlane', hint: 'opt.directionHint' },
    () => direction.axis,
    (s, axis) => set(s, { ...shape, direction: { ...direction, axis } }),
    Z_AXIS,
  );
}

/** A set of clamped Faces. */
export function fixtureField(index: number): Field {
  return nameListField<Spec>(
    { id: `fixture:${index}`, label: 'opt.fixed', hint: 'opt.faceHint', kinds: ['face'] },
    (s) => s.study.fixtures[index] ?? [],
    (s, faces) => changed(s, { fixtures: s.study.fixtures.with(index, faces) }),
    sourceFace,
  );
}

/** A force normal to a plane takes one flat Face. Other loads act over one or more Faces. */
export function loadField(index: number, load: Load): Field {
  const single = load.loading.type === 'normal';
  const texts = {
    id: `load:${index}`,
    label: 'opt.faces',
    hint: single ? 'opt.flatHint' : 'opt.faceHint',
    kinds: ['face'],
  } as const;
  const set = (s: Spec, faces: readonly NameId[]) =>
    changed(s, { loads: s.study.loads.with(index, { ...load, faces }) });
  if (single) {
    return optionalNameField<Spec>(
      texts,
      () => load.faces[0] ?? null,
      (s, f) => set(s, f === null ? [] : [f]),
      (hit, s, state) => {
        const face = sourceFace(hit, s, state);
        return face !== null && inputView(state).faces.get(face)?.planar ? face : null;
      },
    );
  }
  return nameListField<Spec>(texts, () => load.faces, set, sourceFace);
}

/** The torque axis may be picked only on a circular Edge of the source. */
export function circleField(index: number): Field {
  return optionalNameField<Spec>(
    { id: `circle:${index}`, label: 'opt.circle', hint: 'opt.circleHint', kinds: ['edge'] },
    (s) => {
      const action = s.study.loads[index]?.loading;
      return action?.type === 'circle' ? action.edge : null;
    },
    (s, edge) => {
      const load = s.study.loads[index];
      return load
        ? changed(s, { loads: s.study.loads.with(index, { ...load, loading: { type: 'circle', edge } }) })
        : s;
    },
    (hit, s, state) => {
      if (hit.kind !== 'edge' || s.study.source === null) return null;
      const view = inputView(state);
      const body = view.bodies.find((b) => b.name === s.study.source);
      return body?.faces.some((f) => view.faces.get(f)?.edges.some((e) => e.edge === hit.name && e.curve === 'circle'))
        ? hit.name
        : null;
    },
  );
}

/** All references used for highlighting, picking and renaming after a session change. */
export function fields({ study }: Spec): readonly Field[] {
  return [
    SOURCE,
    ...study.regions.map((r, i) => regionField(i, r)),
    ...study.shapes.map((shape, i) => shapeField(i, shape)).filter((field) => field !== null),
    ...study.fixtures.map((_, i) => fixtureField(i)),
    ...study.loads.flatMap((l, i) => [loadField(i, l), ...(l.loading.type === 'circle' ? [circleField(i)] : [])]),
  ];
}

/** Results take the place of the source in a successful preview. Boundary-condition
 * picks isolate it instead. Neither case affects explicit preferences after the page closes. */
export function hiddenBodies(
  spec: Spec,
  draft: FeatureDraft,
  active: string | null,
  inputs: readonly NameId[],
  hidden: ReadonlySet<NameId>,
): ReadonlySet<NameId> {
  const answer = shownAnswer(draft.preview);
  const evolving = draft.preview.status === 'pending' && !!draft.preview.optimization?.mesh;
  const result = answer?.status === 'shown' && !draft.compared ? answer.feature?.optimization?.body : undefined;
  const next = new Set(hidden);
  const source = spec.study.source;
  for (const body of studyInputs(spec.study)) {
    if (!evolving && result === undefined) next.delete(body);
    else next.add(body);
  }
  if (result !== undefined) next.delete(result);
  else if (
    source !== null &&
    active !== null &&
    (/^(fixture|load|circle):/.test(active) ||
      spec.study.regions.some((r, i) => r.type === 'faces' && active === regionField(i, r).id))
  ) {
    for (const body of inputs) if (body !== source) next.add(body);
  }
  return next;
}
