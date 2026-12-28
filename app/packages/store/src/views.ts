// Questions about the model views as the store holds them (composed by `composeView` of the protocol): the body of a
// face, the faces with their edges, the sketch of a region, the profile and the curves of a sketch, the objects of a
// view by name, and where they lie.
import type { ComposedView, CurveKind, ModelViews, NameId } from '@purrametric/protocol';

/**
 * Views for display and picking with the hidden Bodies and their meshes, Edge pieces and thread marks removed.
 * The store keeps the complete views for composing kernel changes and for the feature tree. A nonempty
 * subset retains the conservative bounds of the whole model. Views unaffected by the filter are shared.
 *
 * # Preconditions
 * The names belong to this session.
 *
 * # Cost
 * Without hidden Bodies O(1). Per affected view O(Bodies + Faces + Edges + thread marks) time and space.
 * Mesh data is shared.
 */
export function visibleViews(views: ModelViews, hidden: ReadonlySet<NameId>): ModelViews {
  if (hidden.size === 0) return views;
  const visible = (view: ComposedView): ComposedView => {
    if (!view.bodies.some((body) => hidden.has(body.name))) return view;
    const bodies = view.bodies.filter((body) => !hidden.has(body.name));
    const faces = new Map([...view.faces].filter(([, mesh]) => !hidden.has(mesh.body)));
    const edges = new Set<NameId>();
    for (const mesh of faces.values()) {
      for (const { edge } of mesh.edges) edges.add(edge);
    }
    const kept = (name: NameId) => faces.has(name);
    const threads = view.threads.flatMap((thread) => {
      const on = thread.faces.filter(kept);
      if (on.length === 0) return [];
      if (on.length === thread.faces.length) return [thread];
      const holes = thread.holes.flatMap((hole) => {
        const part = hole.faces.filter(kept);
        return part.length === 0 ? [] : [{ ...hole, faces: part }];
      });
      return [{ ...thread, faces: on, holes }];
    });
    return {
      ...view,
      bodies,
      faces,
      threads,
      edgePieces: view.edgePieces.filter((piece) => edges.has(piece.edge)),
      looks: new Map([...view.looks].filter(([face]) => kept(face))),
      bounds: bodies.length === 0 ? null : view.bounds,
    };
  };
  return {
    Main: visible(views.Main),
    Base: visible(views.Base),
    Preview: visible(views.Preview),
    Reference: visible(views.Reference),
  };
}

/** A point in world coordinates, as the kernel sends it. */
type Vec3 = readonly [number, number, number];

/**
 * The body a face belongs to, or none if the view has no such face.
 *
 * # Cost
 * O(1): the face's mesh names its body.
 */
export function bodyOfFace(view: ComposedView, face: NameId): NameId | null {
  return view.faces.get(face)?.body ?? null;
}

/**
 * The faces `faces` of a view with the edges that bound them, each once, e.g. to outline the faces: the faces in their
 * order, then the edges. A face the view does not have counts with none of its edges.
 *
 * # Cost
 * O(faces + edges of the faces).
 */
export function facesWithEdges(view: ComposedView, faces: readonly NameId[]): readonly NameId[] {
  const edges = new Set<NameId>();
  for (const face of faces) {
    for (const edge of view.faces.get(face)?.edges ?? []) {
      edges.add(edge.edge);
    }
  }
  return [...faces, ...edges];
}

/**
 * The faces of a view other than `kept`, with the edges that bound none of `kept`, each once: what fades behind the
 * faces the user works on, whose edges stay as they are.
 *
 * # Cost
 * O(faces + edges of the view).
 */
export function facesAndEdgesBesides(view: ComposedView, kept: readonly NameId[]): readonly NameId[] {
  const keptFaces = new Set(kept);
  const keptEdges = new Set(facesWithEdges(view, kept));
  const others: NameId[] = [];
  const edges = new Set<NameId>();
  for (const [face, mesh] of view.faces) {
    if (keptFaces.has(face)) {
      continue;
    }
    others.push(face);
    for (const edge of mesh.edges) {
      if (!keptEdges.has(edge.edge)) {
        edges.add(edge.edge);
      }
    }
  }
  return [...others, ...edges];
}

/**
 * Whether a name is a face, an edge or a vertex of the view: an object of the kernel's world, as an inspector asks
 * about.
 *
 * # Cost
 * That of [`viewObjects`]: O(1) once the view is indexed.
 */
export function isTopologyOf(view: ComposedView, name: NameId): boolean {
  const kind = viewObjects(view).get(name)?.kind;
  return kind === 'face' || kind === 'edge' || kind === 'vertex';
}

/**
 * The sketch feature that owns a region of the view, or none if the name is no region of a sketch in it.
 *
 * # Cost
 * O(regions of the view's sketches).
 */
export function sketchOfRegion(view: ComposedView, region: NameId): NameId | null {
  for (const sketch of view.sketches) {
    if (sketch.regions.some((candidate) => candidate.name === region)) {
      return sketch.feature;
    }
  }
  return null;
}

/**
 * Whether a feature that goes along the normal of its profile starts out reversed if the region `region` of a sketch of
 * the view gives that normal, as the kernel says (`RegionView.startsReversed`); no if it is no region of the view.
 *
 * # Cost
 * O(regions of the view's sketches).
 */
export function startsReversed(view: ComposedView, region: NameId): boolean {
  return view.sketches.some((sketch) =>
    sketch.regions.some((candidate) => candidate.name === region && candidate.startsReversed),
  );
}

/**
 * The sketch feature that owns a curve of the view (an entity of a sketch), or none if the name is no curve of a sketch
 * in it.
 *
 * # Cost
 * O(curves of the view's sketches).
 */
export function sketchOfCurve(view: ComposedView, curve: NameId): NameId | null {
  for (const sketch of view.sketches) {
    if (sketch.curves.some((candidate) => candidate.entity === curve)) {
      return sketch.feature;
    }
  }
  return null;
}

/**
 * The regions of a sketch of the view that form its profile as a whole (the kernel's even-odd rule: a contour inside
 * another one is a hole of it), in the view's order; none if the view does not show the sketch.
 *
 * # Cost
 * O(sketches + regions of the sketch).
 */
export function sketchProfile(view: ComposedView, sketch: NameId): readonly NameId[] {
  const display = view.sketches.find((candidate) => candidate.feature === sketch);
  return display?.regions.filter((region) => region.inSketchProfile).map((region) => region.name) ?? [];
}

/**
 * The curves of a sketch of the view, in the view's order: its entities that are not construction geometry and have a
 * curve (not a point entity, a text or an entity degenerate where it was solved); none if the view does not show the
 * sketch.
 *
 * # Cost
 * O(sketches + curves of the sketch).
 */
export function sketchCurves(view: ComposedView, sketch: NameId): readonly NameId[] {
  const display = view.sketches.find((candidate) => candidate.feature === sketch);
  return display?.curves.filter((curve) => curve.curve !== null).map((curve) => curve.entity) ?? [];
}

/**
 * What an object of a view is: a face with whether its surface is a plane, a vertex, a point of a sketch, an edge or a
 * curve of a sketch with the kind of its curve, a piece of a curve of a sketch with its entity, a piece of an edge with
 * its edge, a construction plane, a construction curve (e.g. a helix) or a named point of one with its curve. A face, an
 * edge or a vertex names the bodies it belongs to: one, or for an edge or a vertex where bodies touch, each of them. An
 * edge, a curve of a sketch and a construction curve are `closed` if they end where they begin.
 */
export type ViewObject =
  | { readonly kind: 'face'; readonly planar: boolean; readonly bodies: ReadonlySet<NameId> }
  | { readonly kind: 'vertex'; readonly bodies: ReadonlySet<NameId> }
  | {
      readonly kind: 'edge';
      readonly curve: CurveKind;
      readonly closed: boolean;
      readonly bodies: ReadonlySet<NameId>;
    }
  | { readonly kind: 'sketchCurve'; readonly curve: CurveKind | null; readonly closed: boolean }
  | { readonly kind: 'sketchPiece'; readonly entity: NameId }
  | { readonly kind: 'edgePiece'; readonly edge: NameId }
  | { readonly kind: 'sketchPoint' }
  | { readonly kind: 'plane' }
  | { readonly kind: 'curve'; readonly closed: boolean }
  | { readonly kind: 'curvePoint'; readonly curve: NameId };

/**
 * Where an edge or a piece of one, a curve of a sketch or a piece of one, a vertex or a point of a sketch lies:
 * polylines and middle.
 */
interface ViewShape {
  readonly polylines: readonly (readonly number[])[];
  readonly middle: Vec3 | null;
}

/**
 * The shapes of the edges, sketch curves and the pieces of both, points and construction curves of every view asked for
 * so far; a view never changes.
 */
const SHAPES_OF_VIEWS = new WeakMap<ComposedView, ReadonlyMap<NameId, ViewShape>>();

/**
 * The shapes of the edges, sketch curves and the pieces of both, vertices, points of sketches and construction curves of
 * a view by name.
 *
 * # Cost
 * O(faces + points of their edges and vertices + sketch curves, their pieces and points + points of the pieces of edges
 * and of construction curves) the first time for a view, O(1) after.
 */
function viewShapes(view: ComposedView): ReadonlyMap<NameId, ViewShape> {
  const known = SHAPES_OF_VIEWS.get(view);
  if (known !== undefined) {
    return known;
  }
  const found = new Map<NameId, ViewShape>();
  for (const mesh of view.faces.values()) {
    const at = (index: number): Vec3 => [
      mesh.positions[3 * index] ?? 0,
      mesh.positions[3 * index + 1] ?? 0,
      mesh.positions[3 * index + 2] ?? 0,
    ];
    for (const edge of mesh.edges) {
      found.set(edge.edge, { polylines: [Array.from(edge.indices).flatMap(at)], middle: edge.middle });
    }
    for (const vertex of mesh.vertices) {
      const point = at(vertex.index);
      found.set(vertex.vertex, { polylines: [point], middle: point });
    }
  }
  for (const sketch of view.sketches) {
    for (const curve of sketch.curves) {
      found.set(curve.entity, {
        polylines: curve.polylines.map((polyline) => Array.from(polyline)),
        middle: curve.middle,
      });
    }
    for (const { point, position } of sketch.points) {
      found.set(point, { polylines: [position], middle: position });
    }
    for (const piece of sketch.pieces) {
      found.set(piece.name, { polylines: [Array.from(piece.polyline)], middle: piece.middle });
    }
  }
  for (const curve of view.curves) {
    found.set(curve.name, { polylines: [Array.from(curve.polyline)], middle: curve.middle });
    for (const { name, position } of curve.points) {
      found.set(name, { polylines: [position], middle: position });
    }
  }
  for (const piece of view.edgePieces) {
    found.set(piece.name, { polylines: [Array.from(piece.polyline)], middle: piece.middle });
  }
  SHAPES_OF_VIEWS.set(view, found);
  return found;
}

/**
 * The polylines of an edge or a curve of a sketch or a piece of either, a construction curve, or a vertex or a point of
 * a sketch (a single point each) of a view in world coordinates, `x, y, z` per point, one per connected piece (one for an
 * edge, a piece, a point, a construction curve and most curves of a sketch, one per contour of a text), or none if the
 * view has no such object.
 * An edge on several faces has the same polyline on each.
 *
 * # Cost
 * O(faces + points of their edges and vertices + sketch curves and points) the first time for a view, O(1) after.
 */
export function viewPolylines(view: ComposedView, name: NameId): readonly (readonly number[])[] | null {
  return viewShapes(view).get(name)?.polylines ?? null;
}

/**
 * Where a label of an edge or a curve of a sketch or a piece of either, or a vertex or a point of a sketch of a view can
 * stand, in world coordinates: the middle of an edge, a curve or a piece as the kernel reports it (a point on it away
 * from its ends), a vertex or a point itself; none for a text, which has no curve of its own, and if the view has no
 * such object.
 *
 * # Cost
 * That of `viewPolylines`: O(1) once the view is indexed.
 */
export function viewMiddle(view: ComposedView, name: NameId): Vec3 | null {
  return viewShapes(view).get(name)?.middle ?? null;
}

/**
 * Whether a polyline of `positions` (`x, y, z` per point) from the point `first` to the point `last` ends where it begins:
 * the kernel samples a closed curve at one place for both ends, so that they are the same numbers.
 */
function endsWhereItBegins(positions: ArrayLike<number>, first: number | undefined, last: number | undefined): boolean {
  return (
    first !== undefined &&
    last !== undefined &&
    [0, 1, 2].every((axis) => {
      const at = positions[3 * first + axis];
      return at !== undefined && at === positions[3 * last + axis];
    })
  );
}

/** As `endsWhereItBegins`, for a polyline of all of `positions`; false for one of no point. */
function isClosed(positions: ArrayLike<number>): boolean {
  return positions.length > 0 && endsWhereItBegins(positions, 0, positions.length / 3 - 1);
}

/** The objects of every view asked for so far; a view never changes (a change makes a new one), so they stay valid. */
const OBJECTS_OF_VIEWS = new WeakMap<ComposedView, ReadonlyMap<NameId, ViewObject>>();

/**
 * The faces, edges, vertices, sketch curves, the pieces of both, points of sketches, construction planes and
 * construction curves of a view by name, with the bodies of the faces, edges and vertices, e.g. for what an open sketch
 * can take from the model before it, or the body a hovered edge belongs to.
 *
 * # Cost
 * O(faces + edges and vertices of their meshes + sketch curves, their pieces and points + pieces of edges + planes +
 * curves) the first time for a view, O(1) after.
 */
export function viewObjects(view: ComposedView): ReadonlyMap<NameId, ViewObject> {
  const known = OBJECTS_OF_VIEWS.get(view);
  if (known !== undefined) {
    return known;
  }
  const objects = new Map<NameId, ViewObject>();
  // Every face sends the edges and vertices of its boundary, so an edge or a vertex comes once per face at it.
  const bodiesOf = new Map<NameId, Set<NameId>>();
  const bodiesAt = (name: NameId, body: NameId): ReadonlySet<NameId> => {
    const bodies = bodiesOf.get(name) ?? new Set<NameId>();
    bodies.add(body);
    bodiesOf.set(name, bodies);
    return bodies;
  };
  for (const mesh of view.faces.values()) {
    objects.set(mesh.face, { kind: 'face', planar: mesh.planar, bodies: bodiesAt(mesh.face, mesh.body) });
    for (const edge of mesh.edges) {
      objects.set(edge.edge, {
        kind: 'edge',
        curve: edge.curve,
        closed: endsWhereItBegins(mesh.positions, edge.indices[0], edge.indices.at(-1)),
        bodies: bodiesAt(edge.edge, mesh.body),
      });
    }
    for (const vertex of mesh.vertices) {
      objects.set(vertex.vertex, { kind: 'vertex', bodies: bodiesAt(vertex.vertex, mesh.body) });
    }
  }
  for (const sketch of view.sketches) {
    for (const curve of sketch.curves) {
      const [polyline, second] = curve.polylines;
      const closed = polyline !== undefined && second === undefined && isClosed(polyline);
      objects.set(curve.entity, { kind: 'sketchCurve', curve: curve.curve, closed });
    }
    for (const { point } of sketch.points) {
      objects.set(point, { kind: 'sketchPoint' });
    }
    for (const { name, entity } of sketch.pieces) {
      objects.set(name, { kind: 'sketchPiece', entity });
    }
  }
  for (const { name } of view.planes) {
    objects.set(name, { kind: 'plane' });
  }
  for (const { name, polyline, points } of view.curves) {
    objects.set(name, { kind: 'curve', closed: isClosed(polyline) });
    for (const point of points) {
      objects.set(point.name, { kind: 'curvePoint', curve: name });
    }
  }
  for (const { name, edge } of view.edgePieces) {
    objects.set(name, { kind: 'edgePiece', edge });
  }
  OBJECTS_OF_VIEWS.set(view, objects);
  return objects;
}
