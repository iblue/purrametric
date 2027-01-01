// The choice of a plane something stands on, as the pages of features hold it: a base plane, a planar face or a
// construction plane. A sketch lies on one, a construction plane is offset from one; both take it from the same
// selection field, the same picks and the same context menu, defined once here.
import { inputView } from '@purrametric/store';
import type { PlaneChoice, PointChoice, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';
import type { PickKind } from '@purrametric/viewer/api';

import type { PickedItem, PickedObject, SpecField } from './feature-module';

/** A choice of a plane in the parameters of a feature. */
export type Choice = Revived<PlaneChoice>;

/** The plane chosen when nothing else is: Top, the ground plane of most parts. */
export const DEFAULT_PLANE_CHOICE: Choice = { type: 'base', plane: 'Top' };

/**
 * The choice a picked object stands for: a base plane, or a face or a construction plane by its name; none for any
 * other object. Whether a face is planar is another question (see `isRoundFace`).
 *
 * # Preconditions
 * None.
 */
export function pickedChoice(on: PickedObject): Choice | null {
  if (on.kind === 'basePlane') {
    return { type: 'base', plane: on.plane };
  }
  if (on.kind === 'origin') {
    return null;
  }
  return on.kind === 'face' || on.kind === 'plane' ? { type: 'on', reference: on.name } : null;
}

/**
 * Whether a picked object is a face the kernel reports as not planar, on which nothing that takes a plane can stand.
 */
export function isRoundFace(hit: PickedObject, state: AppState): boolean {
  return hit.kind === 'face' && inputView(state).faces.get(hit.name)?.planar === false;
}

/**
 * Whether something can stand on an object of the main view: a base plane, a face the kernel reports as planar, or a
 * construction plane the main view shows.
 *
 * # Cost
 * O(1) for a base plane or a face, O(planes) for a construction plane.
 */
export function canStandOn(state: AppState, on: PickedObject): boolean {
  const main = inputView(state);
  switch (on.kind) {
    case 'basePlane':
      return true;
    case 'face':
      return main.faces.get(on.name)?.planar ?? false;
    case 'plane':
      return main.planes.some((plane) => plane.name === on.name);
    case 'edge':
    case 'edgePiece':
    case 'vertex':
    case 'region':
    case 'sketchCurve':
    case 'sketchPiece':
    case 'sketchPoint':
    case 'point':
    case 'curve':
    case 'curvePoint':
    case 'origin':
    case 'body':
    case 'feature':
      return false;
  }
}

/**
 * The choice of the selection: the one selected object if it is a planar face or a construction plane of the main view;
 * none otherwise.
 *
 * # Cost
 * O(planes).
 */
function selectedChoice(state: AppState): Choice | null {
  const [name] = state.selection;
  if (state.selection.length !== 1 || name === undefined) {
    return null;
  }
  const main = inputView(state);
  const known = main.faces.get(name)?.planar === true || main.planes.some((plane) => plane.name === name);
  return known ? { type: 'on', reference: name } : null;
}

/**
 * The plane the user points at: `on` if it is a base plane, a face or a construction plane (e.g. what a context menu
 * was opened on), else the one selected planar face or construction plane; none otherwise.
 *
 * # Preconditions
 * None.
 */
export function chosenPlane(state: AppState, on: PickedObject | null): Choice | null {
  return (on === null ? null : pickedChoice(on)) ?? selectedChoice(state);
}

/**
 * The choice a new feature that stands on a plane starts with: the plane the user points at (see `chosenPlane`), else
 * the default plane.
 *
 * # Preconditions
 * None.
 */
export function startingChoice(state: AppState, on: PickedObject | null): Choice {
  return chosenPlane(state, on) ?? DEFAULT_PLANE_CHOICE;
}

/**
 * The selection field of a choice of a plane, on parameters of type `S` that hold it where `get` and `set` say. It
 * takes no face that is not planar and holds exactly one item: removing it falls back to the default plane. Its hint is
 * that of `texts`, by default the general one of a plane to pick.
 *
 * # Preconditions
 * None.
 */
export function planeChoiceField<S>(
  texts: Pick<SpecField<S>, 'id' | 'label'> & Partial<Pick<SpecField<S>, 'hint'>>,
  get: (spec: S) => Choice,
  set: (spec: S, choice: Choice) => S,
): SpecField<S> {
  return {
    id: texts.id,
    label: texts.label,
    hint: texts.hint ?? 'planeChoice.hint',
    kinds: ['basePlane', 'face', 'plane'],
    items(spec): readonly PickedItem[] {
      const choice = get(spec);
      return choice.type === 'base'
        ? [{ kind: 'basePlane', plane: choice.plane }]
        : [{ kind: 'name', name: choice.reference }];
    },
    pick(spec, hit, state) {
      const choice = isRoundFace(hit, state) ? null : pickedChoice(hit);
      return choice === null ? null : set(spec, choice);
    },
    remove: (spec) => set(spec, DEFAULT_PLANE_CHOICE),
    renamed(spec, rename) {
      const choice = get(spec);
      return choice.type === 'on' ? set(spec, { type: 'on', reference: rename(choice.reference) }) : spec;
    },
  };
}

/** Whether the choice `a`, if any, is the plane `b`: the same base plane, or the same Face or construction plane. */
export function samePlane(a: Choice | null, b: Choice): boolean {
  return (
    a !== null &&
    (a.type === 'base' ? b.type === 'base' && a.plane === b.plane : b.type === 'on' && a.reference === b.reference)
  );
}

/**
 * The selection field of an optional choice of a plane, on parameters of type `S` that hold it where `get` and `set`
 * say: no plane, a base plane, or a planar Face or a construction plane. A pick replaces the plane, or clears it if it
 * is the same (a face that is not planar does not fit); removing the item clears it.
 *
 * # Preconditions
 * None.
 */
export function optionalPlaneChoiceField<S>(
  texts: Pick<SpecField<S>, 'id' | 'label' | 'hint'>,
  get: (spec: S) => Choice | null,
  set: (spec: S, choice: Choice | null) => S,
): SpecField<S> {
  return {
    ...texts,
    kinds: ['basePlane', 'face', 'plane'],
    items(spec): readonly PickedItem[] {
      const choice = get(spec);
      if (choice === null) {
        return [];
      }
      return choice.type === 'base'
        ? [{ kind: 'basePlane', plane: choice.plane }]
        : [{ kind: 'name', name: choice.reference }];
    },
    pick(spec, hit, state) {
      const choice = isRoundFace(hit, state) ? null : pickedChoice(hit);
      if (choice === null) {
        return null;
      }
      return set(spec, samePlane(get(spec), choice) ? null : choice);
    },
    remove: (spec) => set(spec, null),
    renamed(spec, rename) {
      const choice = get(spec);
      return choice?.type === 'on' ? set(spec, { type: 'on', reference: rename(choice.reference) }) : spec;
    },
  };
}

/** A choice of a point in the parameters of a feature. */
export type PointPick = Revived<PointChoice>;

/** The point chosen when nothing else is: the origin of the world. */
export const DEFAULT_POINT_CHOICE: PointPick = { type: 'origin' };

/**
 * The choice a picked object stands for: the origin, or a vertex, a point of a sketch or a construction point by its
 * name; none for any other object.
 *
 * # Preconditions
 * None.
 */
export function pickedPoint(on: PickedObject): PointPick | null {
  if (on.kind === 'origin') {
    return DEFAULT_POINT_CHOICE;
  }
  return on.kind === 'vertex' || on.kind === 'sketchPoint' || on.kind === 'point' || on.kind === 'curvePoint'
    ? { type: 'on', reference: on.name }
    : null;
}

/**
 * What a choice of any point takes: a vertex, a point of a sketch, a construction point, a point of a curve, the
 * origin.
 */
export const POINT_KINDS: readonly PickKind[] = ['vertex', 'sketchPoint', 'point', 'curvePoint', 'origin'];

/**
 * The selection field of a choice of a point, on parameters of type `S` that hold it where `get` and `set` say. It holds
 * exactly one item: removing it falls back to the origin.
 *
 * # Preconditions
 * None.
 */
export function pointChoiceField<S>(
  texts: Pick<SpecField<S>, 'id' | 'label'>,
  get: (spec: S) => PointPick,
  set: (spec: S, choice: PointPick) => S,
): SpecField<S> {
  return {
    ...texts,
    hint: 'pointChoice.hint',
    kinds: POINT_KINDS,
    items(spec): readonly PickedItem[] {
      const choice = get(spec);
      return choice.type === 'origin' ? [{ kind: 'origin' }] : [{ kind: 'name', name: choice.reference }];
    },
    pick(spec, hit) {
      const choice = pickedPoint(hit);
      return choice === null ? null : set(spec, choice);
    },
    remove: (spec) => set(spec, DEFAULT_POINT_CHOICE),
    renamed(spec, rename) {
      const choice = get(spec);
      return choice.type === 'on' ? set(spec, { type: 'on', reference: rename(choice.reference) }) : spec;
    },
  };
}

/** Whether the choice `a`, if any, is the point `b`: both the origin, or both the same vertex or point of a sketch. */
function samePoint(a: PointPick | null, b: PointPick): boolean {
  return a !== null && (a.type === 'origin' ? b.type === 'origin' : b.type === 'on' && a.reference === b.reference);
}

/**
 * The selection field of an optional choice of a point, on parameters of type `S` that hold it where `get` and `set`
 * say: no point, or one of the objects of the kinds `texts.kinds` (a subset of `POINT_KINDS`). A pick replaces the
 * point, or clears it if it is the same; removing the item clears it.
 *
 * # Preconditions
 * `texts.kinds` lists only kinds of `POINT_KINDS`.
 */
export function optionalPointChoiceField<S>(
  texts: Pick<SpecField<S>, 'id' | 'label' | 'hint' | 'kinds'>,
  get: (spec: S) => PointPick | null,
  set: (spec: S, choice: PointPick | null) => S,
): SpecField<S> {
  return {
    ...texts,
    items(spec): readonly PickedItem[] {
      const choice = get(spec);
      if (choice === null) {
        return [];
      }
      return choice.type === 'origin' ? [{ kind: 'origin' }] : [{ kind: 'name', name: choice.reference }];
    },
    pick(spec, hit) {
      const choice = pickedPoint(hit);
      if (choice === null) {
        return null;
      }
      return set(spec, samePoint(get(spec), choice) ? null : choice);
    },
    remove: (spec) => set(spec, null),
    renamed(spec, rename) {
      const choice = get(spec);
      return choice?.type === 'on' ? set(spec, { type: 'on', reference: rename(choice.reference) }) : spec;
    },
  };
}
