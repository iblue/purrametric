// The one place that maps what the store holds of the open cage onto the viewer's cage layer: the cage as its arrays and
// ids, the changes of positions and tags without new arrays, the meshes of the surface with the cage faces they lie on,
// the display, the emphasis of the selected and the hovered elements, how much of the cage follows the selection. While the
// user looks back it gives the viewer the shape before the last change. The viewer's ids are the places of the elements in
// the arrays last given to it; the feed turns a hit back into the element it is.
import type { Revived, SubdElement, SubdKind } from '@purrametric/protocol';
import {
  EDGE_FLAGS,
  elementKey,
  type HeldCage,
  type HeldEdge,
  type HeldFace,
  type HeldMesh,
  type HeldVertex,
  SHARPNESS_MAX,
  shownSubd,
  type SubdState,
  VERTEX_FLAGS,
} from '@purrametric/store';
import {
  CAGE_EDGE_BOUNDARY,
  CAGE_EDGE_CREASE,
  CAGE_EDGE_SEMI_SHARP,
  CAGE_EDGE_SMOOTH,
  CAGE_IMAGE,
  CAGE_VERTEX_CORNER,
  CAGE_VERTEX_FROZEN,
  CAGE_VERTEX_ON_PLANE,
  type CageChanges,
  type CageData,
  type CageElementSet,
  type CagePickKind,
  type SubdSurfaceMesh,
  type Viewer,
} from '@purrametric/viewer/api';

/** What the feed needs of the viewer. */
export type CageViewer = Pick<
  Viewer,
  | 'setCage'
  | 'updateCage'
  | 'setSubdSurface'
  | 'updateSubdSurface'
  | 'setSubdSurfaceDimmed'
  | 'setCageDisplay'
  | 'setCageEmphasis'
>;

/** The kind of element each kind of hit of the viewer is. */
const HIT_KINDS: Readonly<Record<CagePickKind, SubdKind>> = {
  cageVertex: 'vertex',
  cageEdge: 'edge',
  cageFace: 'face',
};

/** The kind of hit of the viewer each kind of element is. */
export const PICK_KINDS: Readonly<Record<SubdKind, CagePickKind>> = {
  vertex: 'cageVertex',
  edge: 'cageEdge',
  face: 'cageFace',
};

/** The tags of a vertex as the viewer takes them. */
export function vertexTags(vertex: HeldVertex): number {
  return (
    (vertex.flags & VERTEX_FLAGS.corner ? CAGE_VERTEX_CORNER : 0) |
    (vertex.flags & VERTEX_FLAGS.frozen ? CAGE_VERTEX_FROZEN : 0) |
    (vertex.flags & VERTEX_FLAGS.onSymmetry ? CAGE_VERTEX_ON_PLANE : 0) |
    (vertex.image === 0 ? 0 : CAGE_IMAGE)
  );
}

/** The kind of an edge as the viewer takes it: a boundary beats a crease, a crease a semi-sharp edge. */
export function edgeKind(edge: HeldEdge): number {
  if (edge.flags & EDGE_FLAGS.boundary) {
    return CAGE_EDGE_BOUNDARY;
  }
  if (edge.flags & EDGE_FLAGS.crease) {
    return CAGE_EDGE_CREASE;
  }
  return edge.sharpness > 0 ? CAGE_EDGE_SEMI_SHARP : CAGE_EDGE_SMOOTH;
}

/** The sharpness of an edge as the viewer takes it: the share of the largest sharpness, from 0 to 1. */
export function edgeSharpness(edge: HeldEdge): number {
  return Math.min(1, Math.max(0, edge.sharpness / SHARPNESS_MAX));
}

/** The tags of an edge as the viewer takes them: those of an image of a symmetry. */
function edgeTags(edge: HeldEdge): number {
  return edge.image === 0 ? 0 : CAGE_IMAGE;
}

/** The elements of the cage in the order of the arrays the viewer was given, by kind. */
interface Layout {
  readonly vertices: readonly number[];
  readonly edges: readonly number[];
  readonly faces: readonly number[];
  readonly vertexIndex: ReadonlyMap<number, number>;
  readonly edgeIndex: ReadonlyMap<number, number>;
  readonly faceIndex: ReadonlyMap<number, number>;
  /** The elements by kind in the order of the arrays: what a hit's id (the place in the array) stands for. */
  readonly elements: Readonly<Record<SubdKind, readonly Revived<SubdElement>[]>>;
}

/** The place of each key in a list of keys. */
function indexOf(keys: readonly number[]): ReadonlyMap<number, number> {
  return new Map(keys.map((key, index) => [key, index]));
}

/** The layout of a cage: its elements in the order of their maps. */
function layoutOf(cage: HeldCage): Layout {
  const vertices = [...cage.vertices.keys()];
  const edges = [...cage.edges.keys()];
  const faces = [...cage.faces.keys()];
  return {
    vertices,
    edges,
    faces,
    vertexIndex: indexOf(vertices),
    edgeIndex: indexOf(edges),
    faceIndex: indexOf(faces),
    elements: {
      vertex: [...cage.vertices.values()].map(({ number, image }): Revived<SubdElement> => ({
        kind: 'vertex',
        number,
        image,
      })),
      edge: [...cage.edges.values()].map(({ number, image }): Revived<SubdElement> => ({
        kind: 'edge',
        number,
        image,
      })),
      face: [...cage.faces.values()].map(({ number, image }): Revived<SubdElement> => ({
        kind: 'face',
        number,
        image,
      })),
    },
  };
}

/**
 * The cage as the viewer takes it, its arrays in the order of `layout`.
 *
 * # Preconditions
 * Every corner and end of the cage is a vertex of it (the kernel's invariant): a missing one throws.
 */
function cageData(cage: HeldCage, layout: Layout): CageData {
  const index = (key: number): number => {
    const found = layout.vertexIndex.get(key);
    if (found === undefined) {
      throw new Error('an edge or a face of the cage has a vertex the cage does not have');
    }
    return found;
  };
  const vertexCount = layout.vertices.length;
  const positions = new Float32Array(vertexCount * 3);
  const vertexFlags = new Uint8Array(vertexCount);
  layout.vertices.forEach((key, i) => {
    const vertex = cage.vertices.get(key);
    if (vertex === undefined) {
      return;
    }
    positions.set(vertex.position, 3 * i);
    vertexFlags[i] = vertexTags(vertex);
  });
  const edgeCount = layout.edges.length;
  const edges = {
    ids: Uint32Array.from(layout.edges, (_, i) => i),
    vertices: new Uint32Array(edgeCount * 2),
    kinds: new Uint8Array(edgeCount),
    sharpness: new Float32Array(edgeCount),
    flags: new Uint8Array(edgeCount),
  };
  layout.edges.forEach((key, i) => {
    const edge = cage.edges.get(key);
    if (edge === undefined) {
      return;
    }
    edges.vertices[2 * i] = index(edge.vertices[0]);
    edges.vertices[2 * i + 1] = index(edge.vertices[1]);
    edges.kinds[i] = edgeKind(edge);
    edges.sharpness[i] = edgeSharpness(edge);
    edges.flags[i] = edgeTags(edge);
  });
  const offsets = new Uint32Array(layout.faces.length + 1);
  const corners: number[] = [];
  const faceFlags = new Uint8Array(layout.faces.length);
  layout.faces.forEach((key, i) => {
    const face = cage.faces.get(key);
    if (face !== undefined) {
      corners.push(...face.corners.map(index));
      faceFlags[i] = face.image === 0 ? 0 : CAGE_IMAGE;
    }
    offsets[i + 1] = corners.length;
  });
  return {
    vertices: { ids: Uint32Array.from(layout.vertices, (_, i) => i), positions, flags: vertexFlags },
    edges,
    faces: {
      ids: Uint32Array.from(layout.faces, (_, i) => i),
      offsets,
      corners: Uint32Array.from(corners),
      flags: faceFlags,
    },
  };
}

/** Whether two lists of numbers are equal. */
function sameNumbers(a: readonly number[], b: readonly number[]): boolean {
  return a.length === b.length && a.every((value, i) => value === b[i]);
}

/**
 * What changed between two cages of the same elements and the same topology, as the viewer takes it by index; none if
 * the elements differ or an edge or face joins other vertices (a change of topology, which sets the cage anew).
 *
 * # Cost
 * O(elements): the entries of an unchanged element are the same objects, which are skipped by identity.
 */
export function changesBetween(before: HeldCage, after: HeldCage, layout: Layout): CageChanges | null {
  if (
    before.vertices.size !== after.vertices.size ||
    before.edges.size !== after.edges.size ||
    before.faces.size !== after.faces.size
  ) {
    return null;
  }
  const moved: number[] = [];
  const movedAt: number[] = [];
  const flagged: number[] = [];
  const flags: number[] = [];
  for (const [key, vertex] of after.vertices) {
    const old = before.vertices.get(key);
    if (old === undefined) {
      return null;
    }
    const at = layout.vertexIndex.get(key);
    if (old === vertex || at === undefined) {
      continue;
    }
    if (!sameNumbers(old.position, vertex.position)) {
      moved.push(at);
      movedAt.push(...vertex.position);
    }
    if (vertexTags(old) !== vertexTags(vertex)) {
      flagged.push(at);
      flags.push(vertexTags(vertex));
    }
  }
  const tagged: number[] = [];
  const kinds: number[] = [];
  const sharpness: number[] = [];
  const edgeFlags: number[] = [];
  for (const [key, edge] of after.edges) {
    const old = before.edges.get(key);
    if (old === undefined || !sameNumbers(old.vertices, edge.vertices)) {
      return null;
    }
    const at = layout.edgeIndex.get(key);
    if (old === edge || at === undefined) {
      continue;
    }
    if (edgeKind(old) !== edgeKind(edge) || edgeSharpness(old) !== edgeSharpness(edge)) {
      tagged.push(at);
      kinds.push(edgeKind(edge));
      sharpness.push(edgeSharpness(edge));
      edgeFlags.push(edgeTags(edge));
    }
  }
  for (const [key, face] of after.faces) {
    const old: HeldFace | undefined = before.faces.get(key);
    if (old === undefined || !sameNumbers(old.corners, face.corners)) {
      return null;
    }
  }
  return {
    ...(moved.length === 0
      ? {}
      : { moved: { indices: Uint32Array.from(moved), positions: Float32Array.from(movedAt) } }),
    ...(flagged.length === 0
      ? {}
      : { vertexFlags: { indices: Uint32Array.from(flagged), flags: Uint8Array.from(flags) } }),
    ...(tagged.length === 0
      ? {}
      : {
          edgeTags: {
            indices: Uint32Array.from(tagged),
            kinds: Uint8Array.from(kinds),
            sharpness: Float32Array.from(sharpness),
            flags: Uint8Array.from(edgeFlags),
          },
        }),
  };
}

/**
 * The mesh of a face of the surface as the viewer takes it: the cage face of each triangle by its place in the cage's
 * faces, as the cage was given to the viewer.
 */
function surfaceMesh(mesh: HeldMesh, layout: Layout): SubdSurfaceMesh {
  const cageFaces = new Uint32Array(mesh.cageFaces.length);
  mesh.cageFaces.forEach((number, i) => {
    const key = elementKey({ kind: 'face', number, image: mesh.cageFaceImages[i] ?? 0 });
    // A face the cage has no more belongs to a surface that was made before: any face of the cage stands for it.
    cageFaces[i] = layout.faceIndex.get(key) ?? 0;
  });
  return { id: mesh.id, positions: mesh.positions, normals: mesh.normals, triangles: mesh.triangles, cageFaces };
}

/** Adds an id to a set of ids if there is one. */
function add(set: Set<number>, id: number | undefined): void {
  if (id !== undefined) {
    set.add(id);
  }
}

/** The elements of a selection as the viewer's sets of ids, by kind; elements the cage lacks are left out. */
function elementSet(elements: Iterable<Revived<SubdElement>>, layout: Layout): CageElementSet {
  const sets = { vertices: new Set<number>(), edges: new Set<number>(), faces: new Set<number>() };
  for (const element of elements) {
    const key = elementKey(element);
    switch (element.kind) {
      case 'vertex':
        add(sets.vertices, layout.vertexIndex.get(key));
        break;
      case 'edge':
        add(sets.edges, layout.edgeIndex.get(key));
        break;
      case 'face':
        add(sets.faces, layout.faceIndex.get(key));
        break;
    }
  }
  return sets;
}

/**
 * Keeps the cage layer of a viewer in step with the open cage of the store.
 *
 * Invariant: what the viewer shows is what `sync` last got; the ids the viewer knows are the keys of the elements (see
 * `elementKey`), its arrays in the order of the maps of the cage given.
 */
export class CageFeed {
  private cage: HeldCage | null = null;
  private layout: Layout | null = null;
  private surface: ReadonlyMap<number, HeldMesh> | null = null;
  private state: Pick<SubdState, 'display' | 'selection' | 'hovered'> | null = null;
  private dimmed = false;
  private influence: ReadonlyMap<number, number> | null = null;
  /** The influence the viewer shows for each vertex, in the order of the layout. */
  private shownInfluence = new Float32Array(0);

  constructor(private readonly viewer: CageViewer) {}

  /**
   * Shows the open cage: its elements, its surface (dimmed while the cage cannot be converted), the display, and the
   * emphasis of the selected and the hovered elements. None removes everything from the view.
   */
  sync(open: SubdState | null): void {
    if (open === null) {
      this.clear();
      return;
    }
    const { cage, surface } = shownSubd(open);
    let rebuilt = false;
    if (cage !== this.cage) {
      rebuilt = this.syncCage(cage);
    }
    if (rebuilt) {
      // A cage the viewer was just given has no influence.
      this.shownInfluence = new Float32Array(cage.vertices.size);
      this.syncInfluence();
    }
    if (rebuilt || surface !== this.surface) {
      this.syncSurface(surface, rebuilt);
    }
    if (this.state === null || open.display !== this.state.display) {
      this.viewer.setCageDisplay(open.display);
    }
    const dimmed = open.error !== null;
    if (dimmed !== this.dimmed) {
      this.dimmed = dimmed;
      this.viewer.setSubdSurfaceDimmed(dimmed);
    }
    const emphasisChanged =
      rebuilt || this.state === null || open.selection !== this.state.selection || open.hovered !== this.state.hovered;
    this.state = { display: open.display, selection: open.selection, hovered: open.hovered };
    if (emphasisChanged && this.layout !== null) {
      this.viewer.setCageEmphasis({
        selected: elementSet(open.selection.values(), this.layout),
        hovered: elementSet(open.hovered, this.layout),
      });
    }
  }

  /**
   * Shows how much each vertex follows the selection, by its number (every image of a vertex as much as it); a vertex that
   * is not in it does not follow, and with none nothing does.
   *
   * # Cost
   * O(vertices), and the records of those whose share changed.
   */
  setInfluence(influence: ReadonlyMap<number, number> | null): void {
    this.influence = influence;
    this.syncInfluence();
  }

  /** The element a hit of the viewer is, or none for an id the cage lacks. */
  elementOf(kind: CagePickKind, id: number): Revived<SubdElement> | null {
    return this.layout?.elements[HIT_KINDS[kind]][id] ?? null;
  }

  /** Gives the viewer the influences that differ from those it shows. */
  private syncInfluence(): void {
    const indices: number[] = [];
    this.layout?.elements.vertex.forEach(({ number }, i) => {
      // As the array of the influences shown keeps it, in single precision.
      const weight = Math.fround(this.influence?.get(number) ?? 0);
      if (weight !== this.shownInfluence[i]) {
        this.shownInfluence[i] = weight;
        indices.push(i);
      }
    });
    if (indices.length > 0) {
      const weights = Float32Array.from(indices, (i) => this.shownInfluence[i] ?? 0);
      this.viewer.updateCage({ influence: { indices: Uint32Array.from(indices), weights } });
    }
  }

  /** Removes the cage and its surface from the view. */
  private clear(): void {
    if (this.cage === null && this.state === null) {
      return;
    }
    this.viewer.setCage(null);
    this.viewer.setSubdSurface(null);
    this.viewer.setSubdSurfaceDimmed(false);
    this.cage = null;
    this.layout = null;
    this.surface = null;
    this.state = null;
    this.dimmed = false;
  }

  /**
   * Gives the viewer the cage as changes if only positions and tags changed, else whole; whether it was whole. An
   * empty cage is none for the viewer, which takes no changes of it.
   */
  private syncCage(next: HeldCage): boolean {
    const layout = this.layout;
    const changes =
      this.cage === null || layout === null || next.vertices.size === 0
        ? null
        : changesBetween(this.cage, next, layout);
    if (changes !== null) {
      this.viewer.updateCage(changes);
      this.cage = next;
      return false;
    }
    const fresh = layoutOf(next);
    this.viewer.setCage(next.vertices.size === 0 ? null : cageData(next, fresh));
    this.cage = next;
    this.layout = fresh;
    return true;
  }

  /**
   * Gives the viewer the surface: all of it where the cage was set anew (the cage faces of its triangles are places in
   * the cage's faces), else the meshes that changed and the ids that went.
   */
  private syncSurface(next: ReadonlyMap<number, HeldMesh>, whole: boolean): void {
    const layout = this.layout;
    const before = this.surface;
    this.surface = next;
    if (layout === null || layout.faces.length === 0) {
      if (before !== null) {
        this.viewer.setSubdSurface(null);
      }
      this.surface = null;
      return;
    }
    if (whole || before === null) {
      this.viewer.setSubdSurface([...next.values()].map((mesh) => surfaceMesh(mesh, layout)));
      return;
    }
    const changed = [...next.values()].filter((mesh) => before.get(mesh.id) !== mesh);
    const removed = [...before.keys()].filter((id) => !next.has(id));
    if (changed.length > 0 || removed.length > 0) {
      this.viewer.updateSubdSurface(
        changed.map((mesh) => surfaceMesh(mesh, layout)),
        removed,
      );
    }
  }
}
