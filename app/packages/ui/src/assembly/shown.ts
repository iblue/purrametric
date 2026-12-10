// What the 3D view shows of the assembly the session holds: the occurrences it draws, each the meshes of its definition
// at the pose the kernel gave it, with the emphasis of its component (selected also where a selected mate relates it),
// and which component a placement of the view stands for. The UI composes no pose: every pose drawn is one the kernel
// sent, but for the component that follows the pointer on its way into the assembly, which is drawn where the kernel
// will place it.
import type { MateReferenceView, NameId, OccurrenceView, Revived } from '@purrametric/protocol';
import { type AssemblyDocument, rootComponent, samePath, shownOccurrences } from '@purrametric/store';
import type { Emphasis, Placement, Pose, ShownAssembly, Vec3 } from '@purrametric/viewer/api';

/**
 * The occurrences the 3D view draws, in the order of its placements: those whose definition has meshes (a part or the
 * mirror image of one; an assembly is drawn by the occurrences inside it), neither suppressed nor hidden, other than the
 * one edited in context, which is the part's own view; at the poses of a drag or a preview while one lasts.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences · path length).
 */
export function drawnOccurrences(assembly: AssemblyDocument): readonly Revived<OccurrenceView>[] {
  const edited = assembly.view.editing?.path ?? null;
  return shownOccurrences(assembly).filter(
    (occurrence) =>
      assembly.meshes.has(occurrence.definition) &&
      !occurrence.suppressed &&
      !occurrence.hidden &&
      (edited === null || !samePath(occurrence.path, edited)),
  );
}

/** The component of the root a reference of a mate lies in; none for a base object of the root. */
function referenceComponent(reference: Revived<MateReferenceView> | null): NameId | null {
  if (reference === null) {
    return null;
  }
  switch (reference.type) {
    case 'assembly':
      return null;
    case 'base':
      return reference.path[0] ?? null;
    case 'on':
      return reference.source.path[0] ?? null;
  }
}

/**
 * The components of the root a mate relates: those its references lie in, each once; a reference not chosen yet
 * relates none.
 *
 * # Preconditions
 * None.
 */
export function mateComponents(references: {
  readonly a: Revived<MateReferenceView> | null;
  readonly b: Revived<MateReferenceView> | null;
}): readonly NameId[] {
  const components: NameId[] = [];
  for (const component of [referenceComponent(references.a), referenceComponent(references.b)]) {
    if (component !== null && !components.includes(component)) {
      components.push(component);
    }
  }
  return components;
}

/**
 * The members of the root the 3D view shows as selected: those selected, and those a selected mate relates.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(mates · selection).
 */
export function emphasizedMembers(assembly: AssemblyDocument, selection: readonly NameId[]): readonly NameId[] {
  const related = assembly.view.mates
    .filter((mate) => selection.includes(mate.name))
    .flatMap((mate) => mateComponents(mate.spec));
  return [...selection, ...related];
}

/** What the user points at and has chosen among the components of the assembly, by their names in the root. */
export interface ComponentEmphasis {
  readonly selected: readonly NameId[];
  readonly hover: NameId | null;
}

/**
 * A component on its way into the assembly: the definition it will be of, if the document holds it already (else the
 * kernel has no meshes of it before it is inserted), and the point its origin goes to.
 */
export interface Placing {
  readonly definition: number | null;
  readonly at: Vec3;
}

/**
 * The pose of a component the kernel inserts with its origin at `at`: moved there, not turned.
 *
 * # Preconditions
 * None.
 */
export function insertedPose(at: Vec3): Pose {
  return { origin: at, x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
}

/** The emphasis of an occurrence of the component `component`: hovered before selected. */
function emphasisOf(component: NameId, emphasis: ComponentEmphasis): Emphasis | null {
  if (emphasis.hover === component) {
    return 'hover';
  }
  return emphasis.selected.includes(component) ? 'selected' : null;
}

/**
 * The assembly as the 3D view draws it. While the assembly is the model, each occurrence carries the emphasis of the
 * component of the root it belongs to and a component being placed is drawn where it will be; while a part of it is
 * edited in context, it is the context around that part, in the part's frame, without emphasis.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences · path length); the meshes are shared, not copied.
 */
export function shownAssembly(
  assembly: AssemblyDocument,
  emphasis: ComponentEmphasis,
  placing: Placing | null,
): ShownAssembly {
  const model = assembly.view.editing === null;
  const placements: Placement[] = drawnOccurrences(assembly).map((occurrence) => ({
    definition: occurrence.definition,
    pose: occurrence.pose,
    bodies: occurrence.bodies,
    emphasis: model ? emphasisOf(rootComponent(occurrence), emphasis) : null,
    look: occurrence.look,
  }));
  if (model && placing !== null && placing.definition !== null && assembly.meshes.has(placing.definition)) {
    placements.push({
      definition: placing.definition,
      pose: insertedPose(placing.at),
      bodies: [],
      emphasis: 'offered',
      look: null,
    });
  }
  return { definitions: assembly.meshes, placements, role: model ? 'model' : 'context' };
}

/**
 * The occurrence a placement of the 3D view draws, as `shownAssembly` laid them out; none for the component being
 * placed or an index beyond them.
 *
 * # Preconditions
 * The viewer shows `shownAssembly` of `assembly`.
 */
export function placedOccurrence(assembly: AssemblyDocument, placement: number): Revived<OccurrenceView> | null {
  return drawnOccurrences(assembly)[placement] ?? null;
}

/**
 * The component of the root that a placement of the 3D view belongs to, while the assembly is the model; none while a
 * part of it is edited in context, as its placements are then the context and no object the user selects.
 *
 * # Preconditions
 * The viewer shows `shownAssembly` of `assembly`.
 */
export function placedComponent(assembly: AssemblyDocument | null, placement: number): NameId | null {
  if (assembly === null || assembly.view.editing !== null) {
    return null;
  }
  const occurrence = placedOccurrence(assembly, placement);
  return occurrence === null ? null : rootComponent(occurrence);
}
