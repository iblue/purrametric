// The pages of the assembly as the commands and the 3D view work with them: how a page opens and which of its fields
// takes the picks of the view first, what a new pattern or mirror starts from, what a pick in the view puts into the
// page, and what the page sends to the kernel when it applies. The kernel resolves every reference and places every
// component; a page only names what the user chose.
import type {
  AssemblyRequest,
  AssemblyView,
  AxisChoice,
  BasePlane,
  ComponentPatternLayout,
  ComponentPatternSpec,
  ExplodeMotionView,
  InstanceIndex,
  MateReferenceView,
  NameId,
  Revived,
} from '@purrametric/protocol';
import { type App, type AssemblyPage, type InsertedSource, occurrenceAt, rootComponent } from '@purrametric/store';
import type { PickHit, PickKind } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import { toggledSkip } from '../features/pattern-instances';
import { type ManipulatorFrame, WORLD_FRAME_AXES } from '../modes/manipulator';
import type { UiState } from '../ui-store';
import type { RigidMotion } from './gizmo';
import { CHECKED_FIELD, focusedOccurrences } from './interference';
import { activeRole, firstMateField, mateFieldAfterPick, mateReferences, mateSpec, withPicked } from './mate-draft';
import { mateComponents, placedOccurrence } from './shown';

/** The field of the components a pattern or a mirror copies. */
export const SEEDS_FIELD = 'seeds';

/** The field of the first direction of a linear pattern. */
export const FIRST_FIELD = 'first';

/** The field of the second direction of a linear pattern. */
export const SECOND_FIELD = 'second';

/** The field of the axis of a circular pattern. */
export const AXIS_FIELD = 'axis';

/** The field of the plane of a mirror. */
export const PLANE_FIELD = 'plane';

/** The spacing a new linear pattern starts with, in mm. */
export const NEW_SPACING = 50;

/** The number of instances a new pattern starts with along its first direction, the seeds counted. */
export const NEW_COUNT = 3;

/** The number of instances a new pattern starts with along its second direction, the seeds counted. */
export const NEW_SECOND_COUNT = 2;

/** The full turn, in radians: the total angle of a new circular pattern, its instances spread equally around. */
export const FULL_TURN = 2 * Math.PI;

/** The number of instances a new circular pattern starts with, the seeds counted. */
export const NEW_CIRCULAR_COUNT = 4;

/** The factor a spread of an exploded view starts with: each component goes as far again from the centre. */
export const NEW_SPREAD_FACTOR = 1;

/**
 * The field that takes the next pick after a pick into `field` filled it: on the page of a mate the first required
 * role still empty (see `mateFieldAfterPick`), else the same field.
 *
 * # Preconditions
 * None.
 */
export function fieldAfterPick(page: AssemblyPage, field: string | null): string | null {
  return page.kind === 'mate' ? mateFieldAfterPick(page.draft, field) : field;
}

/**
 * The page with the base plane `plane` taken into the active field, where it takes one: the plane of a mirror, a role
 * of a mate that takes objects; none elsewhere.
 *
 * # Preconditions
 * None.
 */
export function basePlaneInto(page: AssemblyPage, activeField: string | null, plane: BasePlane): AssemblyPage | null {
  if (page.kind === 'mirror' && activeField === PLANE_FIELD) {
    return { ...page, plane: { type: 'base', plane } };
  }
  if (page.kind === 'mate' && !activeRole(page.draft, activeField).whole) {
    const reference: Revived<MateReferenceView> = { type: 'assembly', base: { type: 'plane', plane } };
    return { ...page, draft: withPicked(page.draft, activeField, reference) };
  }
  return null;
}

/** A direction along an axis of the world. */
function worldAxis(axis: 'X' | 'Y' | 'Z'): Revived<AxisChoice> {
  return { type: 'base', axis };
}

/** The first direction of a new linear pattern: along x, at the spacing and count it starts with. */
function newDirection(count: number): Revived<ComponentPatternLayout & { type: 'linear' }>['first'] {
  return {
    direction: worldAxis('X'),
    flip: false,
    spacing: NEW_SPACING,
    count,
    upTo: null,
    varySketch: false,
    increment: 0,
  };
}

/**
 * A new linear pattern of `seeds`: along x, `NEW_COUNT` instances `NEW_SPACING` mm apart, no second direction.
 *
 * # Preconditions
 * None.
 */
export function newLinearPattern(seeds: readonly NameId[]): Revived<ComponentPatternSpec> {
  return {
    seeds,
    layout: { type: 'linear', first: newDirection(NEW_COUNT), second: null, seedOnly: false },
    carriers: [null],
    skip: [],
  };
}

/**
 * A new circular pattern of `seeds`: about z, `NEW_CIRCULAR_COUNT` instances spread equally over a full turn.
 *
 * # Preconditions
 * None.
 */
export function newCircularPattern(seeds: readonly NameId[]): Revived<ComponentPatternSpec> {
  return {
    seeds,
    layout: {
      type: 'circular',
      axis: worldAxis('Z'),
      flip: false,
      first: { spacing: { type: 'equal', total: FULL_TURN }, count: NEW_CIRCULAR_COUNT, increment: 0 },
      second: null,
    },
    carriers: [null],
    skip: [],
  };
}

/**
 * The linear pattern `spec` with or without its second direction: a new one along y, `NEW_SECOND_COUNT` instances
 * `NEW_SPACING` mm apart; the carrier of each direction kept where it stays.
 *
 * # Preconditions
 * `spec` is a linear pattern.
 */
export function withSecondDirection(
  spec: Revived<ComponentPatternSpec>,
  second: boolean,
): Revived<ComponentPatternSpec> {
  const { layout } = spec;
  if (layout.type !== 'linear') {
    throw new Error('only a linear pattern has a second direction');
  }
  const [first = null] = spec.carriers;
  return {
    ...spec,
    layout: { ...layout, second: second ? { ...newDirection(NEW_SECOND_COUNT), direction: worldAxis('Y') } : null },
    carriers: second ? [first, null] : [first],
  };
}

/**
 * The field of a page that takes the picks of the 3D view when it opens: that of the seeds while there are none, else
 * the plane of a mirror that has none; the first empty required role of a mate (see `firstMateField`); none on a page
 * without fields.
 *
 * # Preconditions
 * None.
 */
export function firstField(page: AssemblyPage): string | null {
  switch (page.kind) {
    case 'pattern':
      return SEEDS_FIELD;
    case 'mirror':
      return page.seeds.length > 0 && page.plane === null ? PLANE_FIELD : SEEDS_FIELD;
    case 'mate':
      return firstMateField(page.draft);
    case 'interference':
      return page.scope === 'selected' ? CHECKED_FIELD : null;
    case 'insert':
    case 'replace':
    case 'move':
    case 'explode':
      return null;
  }
}

/**
 * Opens a page of the assembly with its first field active; `steps` counts the steps of the history made for it, which
 * its Cancel takes back with those made on it.
 *
 * # Preconditions
 * As `AppActions.openAssemblyPage`.
 */
export function openAssemblyPage(app: App, ui: StoreApi<UiState>, page: AssemblyPage, steps = 0): void {
  app.actions.openAssemblyPage(page, steps);
  ui.setState({ activeField: firstField(page), placing: null });
}

/**
 * Closes the open page of the assembly, and with it what it showed in the 3D view; what was changed on it stays.
 *
 * # Preconditions
 * None.
 */
export function closeAssemblyPage(app: App, ui: StoreApi<UiState>): void {
  app.actions.closeAssemblyPage();
  ui.setState({ activeField: null, placing: null });
}

/**
 * Closes the open page of the assembly like `closeAssemblyPage`, and takes back what was changed for it and on it.
 *
 * # Preconditions
 * None.
 */
export async function cancelAssemblyPage(app: App, ui: StoreApi<UiState>): Promise<void> {
  await app.actions.cancelAssemblyPage();
  ui.setState({ activeField: null, placing: null });
}

/**
 * What the 3D view lets the user pick on a page: where a component goes once one is chosen to insert; the components
 * on the pages that take components; on the plane of a mirror also the base planes; in a role of a mate that takes
 * objects their faces, edges and vertices and the base planes, in one that takes whole components (a lock's, the
 * reference occurrences of a linear coupler) the components.
 *
 * # Preconditions
 * None.
 */
export function pickableOn(page: AssemblyPage, activeField: string | null): readonly PickKind[] {
  switch (page.kind) {
    case 'insert':
      return page.source === null ? [] : ['placement', 'basePlane', 'origin'];
    case 'replace':
      return [];
    case 'move':
    case 'explode':
    case 'pattern':
      return ['placement'];
    case 'mirror':
      return activeField === PLANE_FIELD ? ['placement', 'basePlane'] : ['placement'];
    case 'mate':
      return activeRole(page.draft, activeField).whole
        ? ['placement']
        : ['placement', 'placementEdge', 'placementVertex', 'basePlane'];
    case 'interference':
      return page.scope === 'selected' ? ['placement'] : [];
  }
}

/** `names` with `name` taken out if it is in them, else put at the end. */
function toggled(names: readonly NameId[], name: NameId): readonly NameId[] {
  return names.includes(name) ? names.filter((other) => other !== name) : [...names, name];
}

/** Whether a click puts components into the seeds of a pattern: while its field is active, or none is. */
function seedsActive(activeField: string | null): boolean {
  return activeField === null || activeField === SEEDS_FIELD;
}

/**
 * The instance index of the member `member` as an instance of the pattern the page edits; none if it is none of its
 * instances (and on the page of a new pattern, which has none yet).
 */
function instanceOfPage(
  page: AssemblyPage & { kind: 'pattern' },
  member: NameId,
  view: Revived<AssemblyView>,
): Revived<InstanceIndex> | null {
  const origin = occurrenceAt(view, [member])?.origin;
  return page.target !== null && origin?.type === 'patternInstance' && origin.pattern === page.target
    ? origin.index
    : null;
}

/**
 * The page with the member `member` of the root taken into the field of components it fills, or dropped from it: the
 * component moved, a seed of a pattern or a mirror, or a component the next step of an exploded view moves. None on a
 * page or with a field active that takes no components, and for a member the field does not take: the component moved
 * and the seeds are components the user placed, not instances of a pattern or mirror images, which follow their seeds;
 * an exploded view moves any member. An instance of the pattern a page edits is what the pattern makes, so whatever
 * field is active it is skipped, or brought back if it was skipped. A role of a mate that takes whole components takes
 * the member into it (see `withPicked`); the other roles take objects, which a member as a whole is not.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences + components of the field).
 */
export function memberInto(
  page: AssemblyPage,
  activeField: string | null,
  member: NameId,
  view: Revived<AssemblyView>,
): AssemblyPage | null {
  const placed = occurrenceAt(view, [member])?.origin.type === 'component';
  switch (page.kind) {
    case 'move':
      return placed ? { ...page, component: member } : null;
    case 'explode':
      return { ...page, moved: toggled(page.moved, member) };
    case 'pattern': {
      const instance = instanceOfPage(page, member, view);
      if (instance !== null) {
        return { ...page, spec: { ...page.spec, skip: toggledSkip(page.spec.skip, instance) } };
      }
      return placed && seedsActive(activeField)
        ? { ...page, spec: { ...page.spec, seeds: toggled(page.spec.seeds, member) } }
        : null;
    }
    case 'mirror':
      return placed && activeField !== PLANE_FIELD ? { ...page, seeds: toggled(page.seeds, member) } : null;
    case 'mate':
      return activeRole(page.draft, activeField).whole
        ? {
            ...page,
            draft: withPicked(page.draft, activeField, { type: 'on', source: { path: [member], reference: null } }),
          }
        : null;
    case 'interference':
      return page.scope === 'selected' ? { ...page, components: toggled(page.components, member) } : null;
    case 'insert':
    case 'replace':
      return null;
  }
}

/** The pattern `spec` with the direction of the field `field` on the face `face` of the occurrence at `path`. */
function onFace(
  spec: Revived<ComponentPatternSpec>,
  field: string,
  face: NameId,
  path: readonly NameId[],
): Revived<ComponentPatternSpec> {
  const choice: Revived<AxisChoice> = { type: 'on', reference: face };
  const { layout } = spec;
  if (layout.type === 'circular') {
    return { ...spec, layout: { ...layout, axis: choice }, carriers: [path] };
  }
  if (field === SECOND_FIELD && layout.second !== null) {
    const [first = null] = spec.carriers;
    return { ...spec, layout: { ...layout, second: { ...layout.second, direction: choice } }, carriers: [first, path] };
  }
  const [, ...rest] = spec.carriers;
  return { ...spec, layout: { ...layout, first: { ...layout.first, direction: choice } }, carriers: [path, ...rest] };
}

/**
 * The page with what a click on `hit` puts into it, or none if the click means nothing there: a direction, an axis or
 * a plane is taken on the face picked, or on the base plane, while its field is active; a role of a mate that takes
 * objects takes the face, edge or vertex of the occurrence picked, or the base plane; otherwise, and on an instance of
 * the pattern the page edits, whose faces cannot carry its own direction, the member of the root picked goes into the
 * page (see `memberInto`). The page Insert Component places on a click instead (see `placeRequest`).
 *
 * # Preconditions
 * The 3D view shows the assembly as `shownAssembly` lays it out (the placements are its occurrences).
 */
export function pickedInto(
  page: AssemblyPage,
  activeField: string | null,
  hit: PickHit,
  app: App,
): AssemblyPage | null {
  const assembly = app.store.getState().assembly;
  if (assembly === null) {
    return null;
  }
  const occurrence = hit.kind === 'placement' ? placedOccurrence(assembly, hit.placement) : null;
  if (
    page.kind === 'pattern' &&
    !seedsActive(activeField) &&
    occurrence !== null &&
    hit.kind === 'placement' &&
    instanceOfPage(page, rootComponent(occurrence), assembly.view) === null
  ) {
    return { ...page, spec: onFace(page.spec, activeField ?? FIRST_FIELD, hit.name, occurrence.path) };
  }
  if (hit.kind === 'basePlane') {
    return basePlaneInto(page, activeField, hit.plane);
  }
  if (page.kind === 'mirror' && activeField === PLANE_FIELD) {
    return occurrence !== null && hit.kind === 'placement'
      ? { ...page, plane: { type: 'on', source: { path: occurrence.path, reference: hit.name } } }
      : null;
  }
  if (page.kind === 'mate' && !activeRole(page.draft, activeField).whole) {
    return occurrence !== null && hit.kind === 'placement'
      ? {
          ...page,
          draft: withPicked(page.draft, activeField, {
            type: 'on',
            source: { path: occurrence.path, reference: hit.name },
          }),
        }
      : null;
  }
  return occurrence === null ? null : memberInto(page, activeField, rootComponent(occurrence), assembly.view);
}

/**
 * The request that inserts the component of the page Insert Component with its origin at the point `at` of the hit,
 * or none if no definition is chosen yet or nothing a component can be placed on was hit.
 *
 * # Preconditions
 * None.
 */
export function placeRequest(page: AssemblyPage, hit: PickHit | null): Revived<AssemblyRequest> | null {
  if (page.kind !== 'insert' || page.source === null || hit === null || !('point' in hit)) {
    return null;
  }
  return { type: 'insertComponent', source: page.source.source, at: hit.point, quality: null };
}

/** The origin of the assembly: where OK on the page Insert Component places the component. */
const ORIGIN: readonly [number, number, number] = [0, 0, 0];

/**
 * What OK on a page sends to the kernel before the page closes: the insert at the origin, the replacement, the pattern,
 * the mirror or the mate; none on the pages whose changes were sent as they were made (Move Component, Exploded View)
 * and on a page not complete yet (see `pageComplete`).
 *
 * # Preconditions
 * None.
 */
export function pageRequest(page: AssemblyPage): Revived<AssemblyRequest> | null {
  switch (page.kind) {
    case 'insert':
      return page.source === null
        ? null
        : { type: 'insertComponent', source: page.source.source, at: ORIGIN, quality: null };
    case 'replace':
      return page.source === null
        ? null
        : { type: 'replaceDefinition', component: page.component, source: page.source.source, quality: null };
    case 'pattern':
      if (page.spec.seeds.length === 0) {
        return null;
      }
      return page.target === null
        ? { type: 'addComponentPattern', spec: page.spec, quality: null }
        : { type: 'editComponentPattern', pattern: page.target, spec: page.spec, quality: null };
    case 'mirror': {
      if (page.seeds.length === 0 || page.plane === null) {
        return null;
      }
      const spec = { seeds: page.seeds, plane: page.plane };
      return page.target === null
        ? { type: 'addComponentMirror', spec, quality: null }
        : { type: 'editComponentMirror', mirror: page.target, spec, quality: null };
    }
    case 'mate': {
      const spec = mateSpec(page.draft);
      if (spec === null) {
        return null;
      }
      return page.target === null
        ? { type: 'addMate', spec, quality: null }
        : { type: 'editMate', mate: page.target, spec, quality: null };
    }
    case 'move':
    case 'explode':
    case 'interference':
      return null;
  }
}

/**
 * Whether OK can close the page: whether it has what its request needs; the pages that sent their changes as they were
 * made, and that of a check, which changes nothing, always can.
 *
 * # Preconditions
 * None.
 */
export function pageComplete(page: AssemblyPage): boolean {
  return page.kind === 'move' || page.kind === 'explode' || page.kind === 'interference' || pageRequest(page) !== null;
}

/**
 * The request that moves the component of the page Move Component by `motion`, or none before one is chosen.
 *
 * # Preconditions
 * None.
 */
export function moveRequest(page: AssemblyPage, motion: RigidMotion): Revived<AssemblyRequest> | null {
  if (page.kind !== 'move' || page.component === null) {
    return null;
  }
  return {
    type: 'moveComponent',
    component: page.component,
    motion:
      motion.kind === 'shift'
        ? { type: 'translate', shift: motion.shift }
        : { type: 'rotate', origin: motion.origin, axis: motion.axis, angle: motion.angle },
    quality: null,
  };
}

/**
 * The motion of a step of an exploded view a drag stands for: a shift as its direction and distance, a turn as it is;
 * none for a shift of no length, which has no direction.
 *
 * # Preconditions
 * None.
 */
export function explodeMotion(motion: RigidMotion): Revived<ExplodeMotionView> | null {
  if (motion.kind === 'turn') {
    return { type: 'rotate', origin: motion.origin, axis: motion.axis, angle: motion.angle };
  }
  const [x, y, z] = motion.shift;
  const distance = Math.hypot(x, y, z);
  return distance === 0 ? null : { type: 'translate', direction: [x / distance, y / distance, z / distance], distance };
}

/**
 * The request that adds a step of the motion `motion` to the exploded view of the page, moving its components; none
 * while no component is chosen.
 *
 * # Preconditions
 * None.
 */
export function explodeRequest(
  page: AssemblyPage,
  motion: Revived<ExplodeMotionView>,
): Revived<AssemblyRequest> | null {
  if (page.kind !== 'explode' || page.moved.length === 0) {
    return null;
  }
  return {
    type: 'editExplodeStep',
    view: page.view,
    step: null,
    moved: page.moved.map((component) => ({ path: [component], body: null })),
    motion,
    quality: null,
  };
}

/**
 * The definition a component on the page Insert Component will be of, if the assembly holds it already: the one chosen
 * among its definitions, or the one inserted before from the same version of the same library entry, which the kernel
 * takes again; none for a definition new to the assembly, of which the 3D view has no meshes before it is inserted.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(definitions).
 */
export function placingDefinition(view: Revived<AssemblyView>, source: InsertedSource): number | null {
  const chosen = source.source;
  if (chosen.type === 'existing') {
    return chosen.definition;
  }
  const library = chosen.library;
  const same =
    library === null
      ? undefined
      : view.definitions.find(
          (definition) => definition.source?.library === library.library && definition.source.hash === library.hash,
        );
  return same?.id ?? null;
}

/**
 * The components a page holds, which the 3D view shows as selected: the one moved, the seeds of a pattern or a mirror,
 * the components the next step of an exploded view moves, the components a mate relates, the components a check of
 * interference takes where it takes those it holds.
 *
 * # Preconditions
 * None.
 */
export function pageComponents(page: AssemblyPage): readonly NameId[] {
  switch (page.kind) {
    case 'move':
      return page.component === null ? [] : [page.component];
    case 'pattern':
      return page.spec.seeds;
    case 'mirror':
      return page.seeds;
    case 'explode':
      return page.moved;
    case 'mate':
      return mateComponents(mateReferences(page.draft));
    case 'interference':
      return page.scope === 'selected' ? page.components : [];
    case 'insert':
    case 'replace':
      return [];
  }
}

/**
 * The occurrences a page shows as they are, every other faded, while it shows something of them alone: the two of the
 * pair whose region the page of a check of interference shows (see `focusedOccurrences`); none on the other pages.
 *
 * # Preconditions
 * None.
 */
export function pageFocus(
  page: AssemblyPage,
  view: Revived<AssemblyView> | null,
): readonly (readonly NameId[])[] | null {
  return page.kind === 'interference' ? focusedOccurrences(page, view) : null;
}

/**
 * Where the handles of a motion stand on a page that moves components: at the origin of the component moved, or of the
 * first component the next step of an exploded view moves, as the kernel placed it, along the axes of the world; none
 * on another page or before a component is chosen.
 *
 * # Preconditions
 * None.
 */
export function gizmoFrame(page: AssemblyPage, view: Revived<AssemblyView>): ManipulatorFrame | null {
  const [first = null] = page.kind === 'move' || page.kind === 'explode' ? pageComponents(page) : [];
  const occurrence = first === null ? null : occurrenceAt(view, [first]);
  return occurrence === null ? null : { origin: occurrence.pose.origin, axes: WORLD_FRAME_AXES };
}
