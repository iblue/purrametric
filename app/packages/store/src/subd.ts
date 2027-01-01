// The open cage of a SubD feature as the store holds it: the elements of the cage and the meshes of its surface, replaced
// by the differences of the views the kernel sends, the selection of elements, and the state of the mode (tool,
// display, history flags, findings). Nothing here knows the 3D view; the UI maps what is held onto the viewer.
import type {
  NameId,
  RequestError,
  Revived,
  SubdCounts,
  SubdElement,
  SubdErrorView,
  SubdFaces,
  SubdFindingsView,
  SubdKind,
  SubdKinds,
  SubdMatchView,
  SubdSurfaceMesh,
  SubdView,
} from '@purrametric/protocol';

/** The kinds of elements of a cage, in the order of `elementKey`. */
const KINDS: readonly SubdKind[] = ['vertex', 'edge', 'face'];

/** The number of images an element can have: its image is a `u16`. */
const IMAGE_COUNT = 65_536;

/**
 * The key of an element: its kind, number and image as one number, different for different elements. The number is a
 * `u32` and the image a `u16`, so the key stays below 2^50 and is exact in a double.
 *
 * # Preconditions
 * `element.number` is a `u32` and `element.image` a `u16`.
 */
export function elementKey(element: Pick<SubdElement, 'kind' | 'number' | 'image'>): number {
  return (element.number * IMAGE_COUNT + element.image) * KINDS.length + KINDS.indexOf(element.kind);
}

/** The bits of the flags of a vertex of a view, as the kernel defines them (`vertex_flags` of its protocol). */
export const VERTEX_FLAGS = {
  /** The vertex is tagged as a corner. */
  corner: 1,
  /** No operation moves or removes the vertex. */
  frozen: 2,
  /** The vertex lies on a bounding plane or on the axis of the symmetry of its component. */
  onSymmetry: 4,
} as const;

/** The bits of the flags of an edge of a view, as the kernel defines them (`edge_flags` of its protocol). */
export const EDGE_FLAGS = {
  /** The edge is tagged as a crease. */
  crease: 1,
  /** The edge has one face. */
  boundary: 2,
} as const;

/**
 * The sharpness of a fully sharp edge in refinement steps: the largest a semi-sharp edge has (`SHARPNESS_MAX` of the
 * kernel's cage). The sharpness of an edge in a view lies above 0 and at most this.
 */
export const SHARPNESS_MAX = 4;

/** A vertex of the cage as held: its place, and the flags the kernel sent (see `vertex_flags` of the protocol). */
export interface HeldVertex {
  readonly number: number;
  readonly image: number;
  readonly position: readonly [number, number, number];
  readonly flags: number;
}

/** An edge of the cage as held: the keys of its two vertices, its sharpness and the flags the kernel sent. */
export interface HeldEdge {
  readonly number: number;
  readonly image: number;
  readonly vertices: readonly [number, number];
  readonly sharpness: number;
  readonly flags: number;
}

/** A face of the cage as held: the keys of its corners in the order of its boundary. */
export interface HeldFace {
  readonly number: number;
  readonly image: number;
  readonly corners: readonly number[];
}

/**
 * The elements of a cage by their keys. Invariant: an entry that did not change is the same object in the cage after a
 * difference, so that a holder of an earlier cage finds what changed by comparing entries.
 */
export interface HeldCage {
  readonly vertices: ReadonlyMap<number, HeldVertex>;
  readonly edges: ReadonlyMap<number, HeldEdge>;
  readonly faces: ReadonlyMap<number, HeldFace>;
}

/** A cage without elements. */
export const EMPTY_CAGE: HeldCage = { vertices: new Map(), edges: new Map(), faces: new Map() };

/** The mesh of a face of the surface as held: a copy that holds nothing of the envelope it came in. */
export type HeldMesh = Revived<SubdSurfaceMesh>;

/** The cage and the surface the UI holds. */
export interface HeldSubd {
  readonly cage: HeldCage;
  /** The meshes of the faces of the surface by their ids. */
  readonly surface: ReadonlyMap<number, HeldMesh>;
}

/** Nothing held. */
export const EMPTY_SUBD: HeldSubd = { cage: EMPTY_CAGE, surface: new Map() };

/** The elements in a list of the kernel's buffers, which every difference holds: its numbers and images are as long. */
function checkLength(what: string, expected: number, actual: number): void {
  if (expected !== actual) {
    throw new Error(`the view's ${what} has ${actual} entries where ${expected} were expected`);
  }
}

/** A copy of a mesh whose arrays are copies, so that it holds nothing of the envelope of its reply. */
function copiedMesh(mesh: HeldMesh): HeldMesh {
  return {
    ...mesh,
    positions: mesh.positions.slice(),
    normals: mesh.normals.slice(),
    triangles: mesh.triangles.slice(),
    cageFaces: mesh.cageFaces.slice(),
    cageFaceImages: mesh.cageFaceImages.slice(),
  };
}

/**
 * The cage and the surface after a difference of the kernel's view: if `reset`, every element of the cage is dropped;
 * the removed elements go; the vertices, edges and faces the view lists replace the elements of their kind, number and
 * image, or are added; the faces of the surface the view removes go, and its meshes replace those of their ids. The
 * surface is never reset.
 *
 * # Preconditions
 * The view is one the kernel sent: its buffers of a kind are as long as that kind's numbers (a bug otherwise: this
 * throws).
 *
 * # Cost
 * O(elements held + elements the view lists): the maps are copied, the entries that stay are shared.
 */
export function applySubdView(held: HeldSubd, view: Revived<SubdView>): HeldSubd {
  const vertices = new Map(view.reset ? [] : held.cage.vertices);
  const edges = new Map(view.reset ? [] : held.cage.edges);
  const faces = new Map(view.reset ? [] : held.cage.faces);
  for (const element of view.removed) {
    const key = elementKey(element);
    switch (element.kind) {
      case 'vertex':
        vertices.delete(key);
        break;
      case 'edge':
        edges.delete(key);
        break;
      case 'face':
        faces.delete(key);
        break;
    }
  }
  const sent = view.vertices;
  checkLength('vertex images', sent.numbers.length, sent.images.length);
  checkLength('vertex flags', sent.numbers.length, sent.flags.length);
  checkLength('vertex positions', sent.numbers.length * 3, sent.positions.length);
  for (let i = 0; i < sent.numbers.length; i++) {
    const number = sent.numbers[i] ?? 0;
    const image = sent.images[i] ?? 0;
    vertices.set(elementKey({ kind: 'vertex', number, image }), {
      number,
      image,
      position: [sent.positions[3 * i] ?? 0, sent.positions[3 * i + 1] ?? 0, sent.positions[3 * i + 2] ?? 0],
      flags: sent.flags[i] ?? 0,
    });
  }
  const sentEdges = view.edges;
  checkLength('edge images', sentEdges.numbers.length, sentEdges.images.length);
  checkLength('edge vertices', sentEdges.numbers.length * 2, sentEdges.vertices.length);
  checkLength('edge vertex images', sentEdges.numbers.length * 2, sentEdges.vertexImages.length);
  checkLength('edge sharpness', sentEdges.numbers.length, sentEdges.sharpness.length);
  checkLength('edge flags', sentEdges.numbers.length, sentEdges.flags.length);
  for (let i = 0; i < sentEdges.numbers.length; i++) {
    const number = sentEdges.numbers[i] ?? 0;
    const image = sentEdges.images[i] ?? 0;
    const end = (k: number) =>
      elementKey({
        kind: 'vertex',
        number: sentEdges.vertices[2 * i + k] ?? 0,
        image: sentEdges.vertexImages[2 * i + k] ?? 0,
      });
    edges.set(elementKey({ kind: 'edge', number, image }), {
      number,
      image,
      vertices: [end(0), end(1)],
      sharpness: sentEdges.sharpness[i] ?? 0,
      flags: sentEdges.flags[i] ?? 0,
    });
  }
  const sentFaces = view.faces;
  checkLength('face images', sentFaces.numbers.length, sentFaces.images.length);
  if (sentFaces.numbers.length > 0) {
    checkLength('face offsets', sentFaces.numbers.length + 1, sentFaces.offsets.length);
  }
  checkLength('face corner images', sentFaces.corners.length, sentFaces.cornerImages.length);
  for (let i = 0; i < sentFaces.numbers.length; i++) {
    const number = sentFaces.numbers[i] ?? 0;
    const image = sentFaces.images[i] ?? 0;
    const from = sentFaces.offsets[i] ?? 0;
    const to = sentFaces.offsets[i + 1] ?? from;
    const corners: number[] = [];
    for (let k = from; k < to; k++) {
      corners.push(
        elementKey({ kind: 'vertex', number: sentFaces.corners[k] ?? 0, image: sentFaces.cornerImages[k] ?? 0 }),
      );
    }
    faces.set(elementKey({ kind: 'face', number, image }), { number, image, corners });
  }
  const surface = new Map(held.surface);
  for (const id of view.removedSurface) {
    surface.delete(id);
  }
  for (const mesh of view.surface) {
    surface.set(mesh.id, copiedMesh(mesh));
  }
  return { cage: { vertices, edges, faces }, surface };
}

/** The vertices of the cage that an element stands for: the vertex itself, the ends of an edge, the corners of a face. */
export function vertexKeysOf(
  cage: HeldCage,
  element: Pick<SubdElement, 'kind' | 'number' | 'image'>,
): readonly number[] {
  const key = elementKey(element);
  switch (element.kind) {
    case 'vertex':
      return cage.vertices.has(key) ? [key] : [];
    case 'edge':
      return cage.edges.get(key)?.vertices ?? [];
    case 'face':
      return cage.faces.get(key)?.corners ?? [];
  }
}

/** Whether the cage holds an element. */
export function holdsElement(cage: HeldCage, element: Pick<SubdElement, 'kind' | 'number' | 'image'>): boolean {
  const key = elementKey(element);
  switch (element.kind) {
    case 'vertex':
      return cage.vertices.has(key);
    case 'edge':
      return cage.edges.has(key);
    case 'face':
      return cage.faces.has(key);
  }
}

/**
 * Why a request on the open cage was refused, for the page of the cage to show: `subd` where the cage or an operation on
 * it refuses, `refused` where the geometry of the model that a tool takes does not suit it.
 */
export type SubdRefusal = Extract<Revived<RequestError>, { readonly type: 'subd' | 'refused' }>;

/** The selection: elements by their keys, in the order they were selected. */
export type SubdSelection = ReadonlyMap<number, Revived<SubdElement>>;

/** The elements of a list as a selection, in the order of the list; an element listed twice stays once. */
export function selectionOf(elements: readonly Revived<SubdElement>[]): SubdSelection {
  return new Map(elements.map((element) => [elementKey(element), element]));
}

/** The selection with an element added, or removed if it was selected. */
export function toggledElement(selection: SubdSelection, element: Revived<SubdElement>): SubdSelection {
  const next = new Map(selection);
  const key = elementKey(element);
  if (!next.delete(key)) {
    next.set(key, element);
  }
  return next;
}

/** The selection with the elements added (those selected already keep their place). */
export function withElements(selection: SubdSelection, elements: readonly Revived<SubdElement>[]): SubdSelection {
  const next = new Map(selection);
  for (const element of elements) {
    next.set(elementKey(element), next.get(elementKey(element)) ?? element);
  }
  return next;
}

/** The selection without the elements the cage does not hold (any more). */
export function heldSelection(selection: SubdSelection, cage: HeldCage): SubdSelection {
  let dropped = false;
  const next = new Map<number, Revived<SubdElement>>();
  for (const [key, element] of selection) {
    if (holdsElement(cage, element)) {
      next.set(key, element);
    } else {
      dropped = true;
    }
  }
  return dropped ? next : selection;
}

/** The selected elements of one kind, in the order they were selected. */
export function selectedOfKind(selection: SubdSelection, kind: SubdKind): readonly Revived<SubdElement>[] {
  return [...selection.values()].filter((element) => element.kind === kind);
}

/**
 * The values a parameter of a tool takes: a number, a text, a choice, a switch, elements taken from the selection, objects
 * of the model picked in the 3D view (a list of names), or an ordered list of such lists (the sections of a loft).
 */
export type SubdValue =
  number | string | boolean | readonly Revived<SubdElement>[] | readonly NameId[] | readonly (readonly NameId[])[];

/** A tool chosen with the values of its parameters by their ids. */
export interface SubdToolChoice {
  readonly id: string;
  readonly values: Readonly<Record<string, SubdValue>>;
  /** Whether the tool works on the selection, so that a change of the selection shows it again (arms it). */
  readonly selective: boolean;
}

/**
 * The active tool. `armed` says whether the tool is to be shown (previewed) on the selection with these values: it is
 * set when the tool is chosen and whenever its values or the selection change by the user, and cleared when an edit took
 * the tool's result, so that the next preview waits for the next change.
 */
export interface SubdToolState extends SubdToolChoice {
  readonly armed: boolean;
}

/** What of the cage and its surface is shown (see `CageDisplay` of the viewer). */
export type SubdDisplay = 'box' | 'both' | 'smooth';

/**
 * The open cage in the store.
 *
 * Invariant: `selection` holds only elements of `held.cage`, except while `previewing`: a preview that removes elements
 * (the faces of a Delete) leaves them selected, and the end of the preview drops those the cage lacks.
 */
export interface SubdState {
  /** The feature whose cage this is. */
  readonly feature: NameId;
  /** Hide enclosing study inputs while repairing a result even when a failed edit has removed its solid. */
  readonly baseHidden?: ReadonlySet<NameId>;
  readonly held: HeldSubd;
  /** The cage as its history has it: `held`, or while `previewing` what was held before the preview. */
  readonly kept: HeldSubd;
  /**
   * The cage as it was before the last change of its history (an edit, an undo, a redo, a removed match), or none before
   * the first one since the cage was opened.
   */
  readonly before: HeldSubd | null;
  /** Whether the user looks at the shape before the last change now (see `shownSubd`). */
  readonly lookingBack: boolean;
  /** The density of the meshes of the surface, as the kernel last chose it. */
  readonly density: number;
  readonly selection: SubdSelection;
  /** The kinds of elements a click or a rectangle selects. */
  readonly kinds: SubdKinds;
  readonly display: SubdDisplay;
  /** The tool the user chose, or none. */
  readonly tool: SubdToolState | null;
  readonly canUndo: boolean;
  readonly canRedo: boolean;
  /** Whether the view shows a preview (see `SubdView.previewing`). */
  readonly previewing: boolean;
  /** What Check found, as the last view counted it. */
  readonly findings: Revived<SubdCounts>;
  /** Why the cage cannot be converted into a surface, or none; the last surface stays while it is set. */
  readonly error: Revived<SubdErrorView> | null;
  /** Why the last request on the cage failed, or none after one that did not. */
  readonly refusal: SubdRefusal | null;
  /** What the last Check found with its elements, or none if it was not asked since the cage changed. */
  readonly checked: Revived<SubdFindingsView> | null;
  /** The elements under the pointer or named by the error under it, drawn as hovered. */
  readonly hovered: readonly Revived<SubdElement>[];
  /** The option of the feature the page edits and Finish writes into the feature (see `SubdFaces`). */
  readonly facesOption: SubdFaces;
  /** The matches the feature keeps with the cage, as the last view listed them. */
  readonly matches: readonly Revived<SubdMatchView>[];
  /**
   * The largest distance, in mm, between the surface of the cage as shown and what the operations that made it put it on
   * (measured by Match); none if they measured none: that of the preview while one is shown, else `keptDeviation`.
   */
  readonly deviation: number | null;
  /** The deviation of the last edit, which the cage of the history has; none after an undo, a redo or a removed match. */
  readonly keptDeviation: number | null;
}

/**
 * The deviations of the cage after the kernel answered a request on it with the largest distance its operations measured.
 * An edit makes the cage and its deviation the ones of the history; a preview shows its own while the kept one stays; the
 * end of a preview shows the kept one again; every other request (opening, undo, redo, removing a match) shows another
 * cage than any edit measured, so none.
 *
 * # Preconditions
 * `request` is the type of the request the kernel answered with a view of the cage.
 */
export function deviationsAfter(
  request: string,
  reported: number | null,
  open: Pick<SubdState, 'keptDeviation'>,
): Pick<SubdState, 'deviation' | 'keptDeviation'> {
  switch (request) {
    case 'editSubd':
    case 'replaceSubdEdit':
      return { deviation: reported, keptDeviation: reported };
    case 'previewSubd':
      return { deviation: reported, keptDeviation: open.keptDeviation };
    case 'endSubdPreview':
      return { deviation: open.keptDeviation, keptDeviation: open.keptDeviation };
    default:
      return { deviation: null, keptDeviation: null };
  }
}

/**
 * The cage of the history and the one before its last change, after the kernel answered a request on the cage with a view
 * that makes `held` of what was held. A preview and its end change neither; an edit put in the place of the last one is the
 * same change, so what was before it stays; every other request makes a change.
 *
 * # Preconditions
 * `request` is the type of the request the kernel answered with a view of the open cage.
 */
export function keptAfter(
  request: string,
  held: HeldSubd,
  open: Pick<SubdState, 'kept' | 'before'>,
): Pick<SubdState, 'kept' | 'before'> {
  switch (request) {
    case 'previewSubd':
    case 'endSubdPreview':
      return { kept: open.kept, before: open.before };
    case 'replaceSubdEdit':
      return { kept: held, before: open.before };
    default:
      return { kept: held, before: open.kept };
  }
}

/**
 * The cage and the surface the view shows: what is held, or, while the user looks back, the shape before the last change:
 * under a preview that is the cage of the history, else the cage before its last change (what is held where there was
 * none).
 *
 * # Preconditions
 * None.
 */
export function shownSubd(open: Pick<SubdState, 'held' | 'kept' | 'before' | 'lookingBack' | 'previewing'>): HeldSubd {
  if (!open.lookingBack) {
    return open.held;
  }
  return open.previewing ? open.kept : (open.before ?? open.held);
}

/** The kinds a click selects when the mode opens: all three. */
export const ALL_KINDS: SubdKinds = { vertices: true, edges: true, faces: true };

/** The findings of a cage nothing was counted in. */
export const NO_FINDINGS: Revived<SubdCounts> = {
  irregularVertices: 0,
  highestValence: 0,
  nonQuadFaces: 0,
  boundaryLoops: 0,
  automaticCorners: 0,
  cornerFrames: 0,
  refused: false,
};
