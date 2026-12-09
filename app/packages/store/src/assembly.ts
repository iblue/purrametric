// The assembly the session holds, as the store keeps it beside the part's document (`PartDocument`, its name in the
// library, which both kinds of documents share): the kernel's view of the assembly and the meshes of its definitions,
// composed from the changes the kernel sends, and the questions the frame asks about them. The kernel places every
// occurrence; the store composes no pose and no geometry.
import {
  type AssemblyView,
  type ComposedView,
  composeView,
  type DefinitionMeshes,
  EMPTY_VIEW,
  type NameId,
  type OccurrenceView,
  type ReplyBody,
  type Revived,
} from '@purrametric/protocol';

/**
 * The assembly the session holds.
 *
 * Invariant: `meshes` holds a view of every definition of `view` the kernel sent meshes of, and no other; each is the
 * composition of every change the kernel sent of it since the session sent it first. Established by
 * `composeAssembly`.
 */
export interface AssemblyDocument {
  /** The kernel's view: definitions, occurrences, patterns, mirrors, exploded views, problems, the edit in context. */
  readonly view: Revived<AssemblyView>;
  /** The meshes of the bodies of each definition in its own coordinates, by the definition's id. */
  readonly meshes: ReadonlyMap<number, ComposedView>;
}

/** The assembly a reply carries: its view and the changes of the meshes of its definitions. */
export interface AssemblyChange {
  readonly view: Revived<AssemblyView>;
  readonly meshes: readonly Revived<DefinitionMeshes>[];
}

/**
 * The assembly a reply carries, if it carries one: an assembly reply, or a reply of the part edited in context with
 * the assembly around it.
 *
 * # Preconditions
 * None.
 */
export function assemblyChange(reply: Revived<ReplyBody>): AssemblyChange | null {
  if (reply.type === 'assembly') {
    return { view: reply.assembly, meshes: reply.meshes };
  }
  if (reply.type === 'part' || reply.type === 'sketchClosed' || reply.type === 'subdClosed') {
    return reply.around === null ? null : { view: reply.around.assembly, meshes: reply.around.meshes };
  }
  return null;
}

/**
 * The assembly `held` with a change applied: the view of the change, and the meshes of each definition composed with
 * the change of its view; the meshes of definitions the view no longer has are dropped.
 *
 * # Preconditions
 * The change follows `held` in the same session (none for the first change of a session).
 *
 * # Cost
 * O(definitions) besides the composition of the changed views (`composeView`).
 */
export function composeAssembly(held: AssemblyDocument | null, change: AssemblyChange): AssemblyDocument {
  const kept = new Set(change.view.definitions.map((definition) => definition.id));
  const meshes = new Map<number, ComposedView>();
  for (const [definition, view] of held?.meshes ?? []) {
    if (kept.has(definition)) {
      meshes.set(definition, view);
    }
  }
  for (const { definition, view } of change.meshes) {
    meshes.set(definition, composeView(meshes.get(definition) ?? EMPTY_VIEW, view));
  }
  return { view: change.view, meshes };
}

/**
 * Whether two paths of occurrences are the same: the same component names from the root down.
 *
 * # Preconditions
 * None.
 */
export function samePath(a: readonly NameId[], b: readonly NameId[]): boolean {
  return a.length === b.length && a.every((name, i) => name === b[i]);
}

/**
 * The occurrences of the root's components, the first of each path: those the user selects and edits; the occurrences
 * inside them follow them.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences).
 */
export function topOccurrences(view: Revived<AssemblyView>): readonly Revived<OccurrenceView>[] {
  return view.occurrences.filter((occurrence) => occurrence.path.length === 1);
}

/**
 * The component of the root an occurrence belongs to: the first name of its path.
 *
 * # Preconditions
 * `occurrence` is an occurrence of an assembly view, whose path has at least one name.
 */
export function rootComponent(occurrence: Revived<OccurrenceView>): NameId {
  const first = occurrence.path[0];
  if (first === undefined) {
    throw new Error('an occurrence has a path of at least one component');
  }
  return first;
}

/** The value of the FNV-1a hash of 64 bits before the first byte. */
const FNV_OFFSET = 0xcbf29ce484222325n;

/** The prime the FNV-1a hash of 64 bits multiplies by per byte. */
const FNV_PRIME = 0x100000001b3n;

/** The mask of 64 bits. */
const BITS_64 = (1n << 64n) - 1n;

/** The number of hexadecimal digits of a hash of 64 bits. */
const HASH_DIGITS = 16;

/**
 * The hash a library source records of the content a definition was inserted from: FNV-1a of 64 bits over the UTF-8
 * bytes of the content, as 16 hexadecimal digits. A definition whose library entry now has another hash is outdated.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(length of the content), with a big integer operation per byte.
 */
export function contentHash(content: string): string {
  let hash = FNV_OFFSET;
  for (const byte of new TextEncoder().encode(content)) {
    hash = ((hash ^ BigInt(byte)) * FNV_PRIME) & BITS_64;
  }
  return hash.toString(16).padStart(HASH_DIGITS, '0');
}
