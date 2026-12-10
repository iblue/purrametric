// The assembly the session holds, as the store keeps it beside the part's document (`PartDocument`, its name in the
// library, which both kinds of documents share): the kernel's view of the assembly and the meshes of its definitions,
// composed from the changes the kernel sends, the poses a drag or the preview of a mate shows meanwhile, and the
// questions the frame asks about them. The kernel places every occurrence; the store composes no pose and no geometry.
import {
  type AlignmentView,
  type AlongView,
  type AssemblyInterferenceView,
  type AssemblyView,
  type BaseGeometryView,
  type ComponentPatternSpec,
  type ComponentSource,
  type ComposedView,
  composeView,
  type DefinitionMeshes,
  type DefinitionView,
  EMPTY_VIEW,
  type InterferenceOptionsView,
  type MateKindCode,
  type MateKindView,
  type MateReferenceView,
  type MateView,
  type MirrorPlaneSpec,
  type NameId,
  type OccurrencePairView,
  type OccurrenceView,
  type ReplyBody,
  type Revived,
  type SideView,
} from '@purrametric/protocol';

/**
 * The assembly the session holds.
 *
 * Invariant: `meshes` holds a view of every definition of `view` the kernel sent meshes of, and no other; each is the
 * composition of every change the kernel sent of it since the session sent it first. `placed`, if any, holds the
 * occurrences of `view` in its order at the poses of a drag or a preview. Established by `composeAssembly` and
 * `withPlaced`.
 */
export interface AssemblyDocument {
  /** The kernel's view: definitions, occurrences, patterns, mirrors, exploded views, problems, the edit in context. */
  readonly view: Revived<AssemblyView>;
  /** The meshes of the bodies of each definition in its own coordinates, by the definition's id. */
  readonly meshes: ReadonlyMap<number, ComposedView>;
  /**
   * The occurrences and mates as a drag or the preview of a mate placed them, shown in place of the view's until the
   * next change of the assembly; none outside of a drag or a preview.
   */
  readonly placed: Placed | null;
}

/** The occurrences and the mates of the assembly as a drag or the preview of a mate placed them, without a step. */
export interface Placed {
  readonly occurrences: readonly Revived<OccurrenceView>[];
  readonly mates: readonly Revived<MateView>[];
}

/**
 * The kind of a mate as its page holds it: a kind of the kernel's whose further references may still be missing, none
 * before one is picked (the plane of a symmetric mate, the second face of a groove, the planes and the stops of a
 * hinge, the second end of a slot); every other kind as the kernel takes it.
 */
export type MateKindDraft =
  | Exclude<Revived<MateKindView>, { readonly type: 'symmetric' | 'width' | 'hinge' | 'slot' }>
  | { readonly type: 'symmetric'; readonly plane: Revived<MateReferenceView> | null }
  | {
      readonly type: 'width';
      readonly a2: Revived<MateReferenceView> | null;
      readonly b2: Revived<MateReferenceView> | null;
    }
  | {
      readonly type: 'hinge';
      readonly a2: Revived<MateReferenceView> | null;
      readonly b2: Revived<MateReferenceView> | null;
      /** The stops of A and of B, whose angle the limits hold: the hinge takes both or neither. */
      readonly a3: Revived<MateReferenceView> | null;
      readonly b3: Revived<MateReferenceView> | null;
      readonly planes: AlignmentView | null;
    }
  | {
      readonly type: 'slot';
      readonly b2: Revived<MateReferenceView> | null;
      readonly along: Revived<AlongView>;
    };

/**
 * What a mate page holds before the kernel is asked: the kind with its value and further references, the two
 * references, none before one is picked, and the alignment, side and limits the user set, none to have the kernel
 * choose them as the references lie.
 */
export interface MateDraft {
  readonly kind: MateKindDraft;
  readonly a: Revived<MateReferenceView> | null;
  readonly b: Revived<MateReferenceView> | null;
  readonly alignment: AlignmentView | null;
  readonly side: SideView | null;
  readonly limits: readonly [number, number] | null;
}

/**
 * The kinds of mates the kernel answered a pair of references supports, for the page of a mate: the references asked,
 * the very objects of the draft then, and the kinds. It is the answer for the draft while the draft holds those
 * objects; a reference picked again is a new object, and the pair is asked again.
 */
export interface OfferedMateKinds {
  readonly a: Revived<MateReferenceView>;
  readonly b: Revived<MateReferenceView>;
  readonly kinds: readonly MateKindCode[];
}

/** Which occurrences a check of interference takes: every one, or the components the page holds. */
export type InterferenceScope = 'all' | 'selected';

/**
 * A check of interference the page Interference Detection asked: of which assembly and with which options, and the
 * kernel's answer, none while it is awaited and where none came (the user is told why).
 */
export interface InterferenceCheck {
  /** The assembly asked of: the answer is of it, and stale once the assembly is another. */
  readonly of: Revived<AssemblyView>;
  readonly options: InterferenceOptionsView;
  readonly pending: boolean;
  readonly answer: Revived<AssemblyInterferenceView> | null;
}

/**
 * A page of the assembly in the feature settings, with what the user has set on it so far. The kernel is asked when
 * the page applies (or, on the pages that move, when a drag ends; on the page of a check, when it calculates); until
 * then nothing of the assembly changes, and a check changes nothing of it.
 */
export type AssemblyPage =
  /**
   * Insert Component: the definition chosen to insert and its text for the page, none before one is chosen; a click in
   * the 3D view then places it.
   */
  | { readonly kind: 'insert'; readonly source: InsertedSource | null }
  /** Replace Part: the component whose definition is replaced, and the definition chosen to replace it, if any. */
  | { readonly kind: 'replace'; readonly component: NameId; readonly source: InsertedSource | null }
  /** Move Component: the component moved, none before one is chosen. */
  | { readonly kind: 'move'; readonly component: NameId | null }
  /** A component pattern: the pattern edited, none for a new one, and what it is to be made of. */
  | { readonly kind: 'pattern'; readonly target: NameId | null; readonly spec: Revived<ComponentPatternSpec> }
  /** A component mirror: the mirror edited, none for a new one, its seeds and its plane, none before one is chosen. */
  | {
      readonly kind: 'mirror';
      readonly target: NameId | null;
      readonly seeds: readonly NameId[];
      readonly plane: Revived<MirrorPlaneSpec> | null;
    }
  /** Exploded View: the exploded view whose steps the page adds, and the components a step is to move. */
  | { readonly kind: 'explode'; readonly view: NameId; readonly moved: readonly NameId[] }
  /**
   * Mate: the mate edited, none for a new one, what it is to be, and the kinds the kernel answered a pair of its
   * references supports, none before it answered.
   */
  | {
      readonly kind: 'mate';
      readonly target: NameId | null;
      readonly draft: MateDraft;
      readonly offered: OfferedMateKinds | null;
    }
  /**
   * Interference Detection: which occurrences are checked (every one, or the components of the root picked, each with
   * the occurrences under it), what is listed and which solids are taken, the last check asked, and the pair of its
   * answer whose region is shown, none for none.
   */
  | {
      readonly kind: 'interference';
      readonly scope: InterferenceScope;
      readonly components: readonly NameId[];
      readonly options: InterferenceOptionsView;
      readonly check: InterferenceCheck | null;
      readonly chosen: Revived<OccurrencePairView> | null;
    };

/** A definition chosen for a component, with the text the page shows for it. */
export interface InsertedSource {
  readonly source: Revived<ComponentSource>;
  readonly label: string;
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
  return { view: change.view, meshes, placed: null };
}

/**
 * The occurrences and mates a reply places without a step: the answer to a drag or to the preview of a mate; none for
 * another reply.
 *
 * # Preconditions
 * None.
 */
export function placedOf(reply: Revived<ReplyBody>): Placed | null {
  return reply.type === 'placed' ? { occurrences: reply.occurrences, mates: reply.mates } : null;
}

/**
 * The assembly `held` showing the occurrences and mates of a drag or a preview, or, for none, those of its view again.
 *
 * # Preconditions
 * `placed` answers a drag or a preview on `held`, whose occurrences it places in the same order.
 */
export function withPlaced(held: AssemblyDocument, placed: Placed | null): AssemblyDocument {
  return { ...held, placed };
}

/**
 * The occurrences the assembly shows: those a drag or a preview placed while it lasts, else those of the view.
 *
 * # Preconditions
 * None.
 */
export function shownOccurrences(assembly: AssemblyDocument): readonly Revived<OccurrenceView>[] {
  return assembly.placed?.occurrences ?? assembly.view.occurrences;
}

/**
 * The assembly the user works on as the model: the one held while no part of it is edited in context; none while a
 * part is open, alone or in context.
 *
 * # Preconditions
 * None.
 */
export function modelAssembly(assembly: AssemblyDocument | null): AssemblyDocument | null {
  return assembly !== null && assembly.view.editing === null ? assembly : null;
}

/**
 * The definition `id` of an assembly view, or none if the view has none of that id.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(definitions).
 */
export function definitionOf(view: Revived<AssemblyView>, id: number): Revived<DefinitionView> | null {
  return view.definitions.find((definition) => definition.id === id) ?? null;
}

/**
 * The occurrence at `path` of an assembly view, or none if the view has none there.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences · path length).
 */
export function occurrenceAt(view: Revived<AssemblyView>, path: readonly NameId[]): Revived<OccurrenceView> | null {
  return view.occurrences.find((occurrence) => samePath(occurrence.path, path)) ?? null;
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

/** Whether two base objects are the same: the same plane, the same axis, or both the origin. */
function sameBase(a: BaseGeometryView, b: BaseGeometryView): boolean {
  switch (a.type) {
    case 'plane':
      return b.type === 'plane' && a.plane === b.plane;
    case 'axis':
      return b.type === 'axis' && a.axis === b.axis;
    case 'origin':
      return b.type === 'origin';
  }
}

/**
 * Whether two references of mates name the same: the same object or the same whole occurrence by the same path, or the
 * same base object of the same occurrence or of the assembly.
 *
 * # Preconditions
 * None.
 */
export function sameMateReference(a: Revived<MateReferenceView>, b: Revived<MateReferenceView>): boolean {
  switch (a.type) {
    case 'assembly':
      return b.type === 'assembly' && sameBase(a.base, b.base);
    case 'base':
      return b.type === 'base' && samePath(a.path, b.path) && sameBase(a.base, b.base);
    case 'on':
      return b.type === 'on' && samePath(a.source.path, b.source.path) && a.source.reference === b.source.reference;
  }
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
