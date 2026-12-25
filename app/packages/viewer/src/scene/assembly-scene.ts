// An assembly as the viewer draws and picks it: the meshes of each definition, assembled body by body in the
// definition's own coordinates, and the instances that draw them, one per placement and body, under the placement's
// pose or the body's own. Nothing is copied per placement: the GPU reads a pose per instance (see `layOutAssembly`),
// and picking takes the ray into the coordinates of the definition.
import { type ComposedView, EMPTY_VIEW, type FaceMesh, type NameId, type Revived } from '@purrametric/protocol';

import type { AssemblyRole, Look, Placement, Pose, ShownAssembly } from '../api';
import { check, element } from '../bug';
import { EMPHASIS_NONE, emphasisCode } from '../emphasis';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder, boundsCorners } from '../math/bounds';
import { frameToWorld } from '../math/frame';
import { pointAt } from '../math/vec3';
import { sameValue } from '../same';
import type { PickPolyline, ViewGeometry } from './view-geometry';
import { assembleViewGeometry, bodyNumber } from './view-geometry';
import { ViewState } from './view-state';

/**
 * A body of a definition, the unit in which an assembly is drawn and picked. Invariant: `geometry` holds the faces of
 * this body alone with their edges and vertices, in the definition's coordinates, without sketches, construction
 * geometry or threads; established by [`AssemblyScene.set`].
 */
export interface AssemblyUnit {
  readonly definition: number;
  readonly body: NameId;
  readonly geometry: ViewGeometry;
  /** The looks of the definition's faces, by name. */
  readonly looks: ReadonlyMap<NameId, Look>;
}

/** An instance of a unit: the placement it belongs to, by its index, and the pose it is drawn at. */
export interface UnitInstance {
  readonly placement: number;
  readonly pose: Pose;
}

/** A unit with the instances that draw it. Invariant: there is at least one. */
export interface PlacedUnit {
  readonly unit: AssemblyUnit;
  readonly instances: readonly UnitInstance[];
}

/** The units of a definition, assembled from its view, and the states of its bodies' views they were assembled from. */
interface DefinitionUnits {
  readonly view: ComposedView;
  readonly units: readonly AssemblyUnit[];
  /** By body, kept so that a face whose mesh stays keeps its corner records when the view changes. */
  readonly states: ReadonlyMap<NameId, ViewState>;
}

/** An object the caller knows by a name of its own (see `Placement.known`): its placement and its name there. */
interface KnownObject {
  readonly placement: Placement;
  readonly object: NameId;
}

/**
 * The assembly shown. Invariant: every placement's definition has its units, assembled from the view shown; `revision`
 * grows with every change, so that the GPU copy can tell whether it is current. The caches are of the assembly shown.
 */
export class AssemblyScene {
  private shown: ShownAssembly | null = null;
  private readonly definitions = new Map<number, DefinitionUnits>();
  private placedCache: readonly PlacedUnit[] | null = null;
  private boundsCache: { readonly bounds: Bounds | null } | null = null;
  private looksCache: readonly Look[] | null = null;
  private knownCache: ReadonlyMap<NameId, KnownObject> | null = null;
  private revisionNumber = 0;

  /**
   * Shows an assembly, or none; returns whether it changed: one equal to that shown (see `sameValue`) changes nothing.
   * A definition whose view is the one shown keeps its units; a face whose mesh stays keeps its corner records.
   *
   * # Preconditions
   * Every placement's definition is among the definitions, every body it moves on its own among the bodies of the
   * definition's view, and every face's body among them too.
   *
   * # Errors
   * Throws `ViewerBug` otherwise, or for an inconsistent face mesh; the assembly shown is then unchanged for the
   * definitions not yet taken.
   *
   * # Cost
   * O(f) for the f faces of the definitions whose views changed, and O(t) for the t triangles of the faces with new
   * meshes (see `ViewState.set`); O(p · b) to check the placements.
   */
  set(assembly: ShownAssembly | null): boolean {
    if (sameValue(assembly, this.shown)) {
      return false;
    }
    const definitions = assembly?.definitions ?? new Map<number, ComposedView>();
    for (const id of this.definitions.keys()) {
      if (!definitions.has(id)) {
        this.definitions.delete(id);
      }
    }
    for (const [id, view] of definitions) {
      const held = this.definitions.get(id);
      if (held?.view !== view) {
        this.definitions.set(id, definitionUnits(id, view, held?.states ?? new Map()));
      }
    }
    for (const placement of assembly?.placements ?? []) {
      const { view } = this.unitsOf(placement);
      for (const { body } of placement.bodies) {
        check(
          view.bodies.some((shown) => shown.name === body),
          `body ${body} is not a body of definition ${placement.definition}`,
        );
      }
    }
    this.shown = assembly;
    this.placedCache = null;
    this.boundsCache = null;
    this.looksCache = null;
    this.knownCache = null;
    this.revisionNumber++;
    return true;
  }

  /** What the assembly shown is to the model views, or none without an assembly. */
  get role(): AssemblyRole | null {
    return this.shown?.role ?? null;
  }

  /** The placements shown, in the order given. */
  get placements(): readonly Placement[] {
    return this.shown?.placements ?? [];
  }

  /** The number of changes so far. */
  get revision(): number {
    return this.revisionNumber;
  }

  /**
   * The units drawn with their instances: each unit of a placed definition, in the order the placements first draw
   * them, with an instance per placement of its definition, at the pose of its body in that placement or else the
   * placement's pose.
   *
   * # Cost
   * O(1) until the assembly changes, else O(p · b) for p placements of definitions of b bodies.
   */
  placed(): readonly PlacedUnit[] {
    if (this.placedCache === null) {
      const instances = new Map<AssemblyUnit, UnitInstance[]>();
      this.placements.forEach((placement, index) => {
        for (const unit of this.unitsOf(placement).units) {
          const instance = { placement: index, pose: poseOf(placement, unit.body) };
          const list = instances.get(unit);
          if (list === undefined) {
            instances.set(unit, [instance]);
          } else {
            list.push(instance);
          }
        }
      });
      this.placedCache = [...instances].map(([unit, list]) => ({ unit, instances: list }));
    }
    return this.placedCache;
  }

  /**
   * The box around the faces drawn: around the corners of each unit's box at each of its poses, so that it holds the
   * faces, conservatively; none without faces.
   *
   * # Cost
   * O(1) until the assembly changes, else O(i) for i instances drawn.
   */
  bounds(): Bounds | null {
    if (this.boundsCache === null) {
      const builder = new BoundsBuilder();
      for (const { unit, instances } of this.placed()) {
        const box = unit.geometry.faceBounds;
        if (box === null) {
          continue;
        }
        const corners = boundsCorners(box);
        for (const { pose } of instances) {
          for (const corner of corners) {
            builder.addPoint(...frameToWorld(pose, corner));
          }
        }
      }
      this.boundsCache = { bounds: builder.build() };
    }
    return this.boundsCache.bounds;
  }

  /**
   * The looks the assembly shows: those of its definitions' faces and those of its placements.
   *
   * # Cost
   * O(1) until the assembly changes, else O(l + p) for l looks of faces and p placements.
   */
  looks(): readonly Look[] {
    if (this.looksCache === null) {
      const looks: Look[] = [];
      for (const { view } of this.definitions.values()) {
        looks.push(...view.looks.values());
      }
      for (const { look } of this.placements) {
        if (look !== null) {
          looks.push(look);
        }
      }
      this.looksCache = looks;
    }
    return this.looksCache;
  }

  /**
   * The edge a placement knows by `name` (see `Placement.known`), in world coordinates; empty if none does, or for an
   * object of another kind.
   *
   * # Cost
   * O(k) for the k objects known the first time after a change, then O(e) for the e edges of the definition.
   */
  knownEdge(name: NameId): readonly PickPolyline[] {
    const known = this.knownObjects().get(name);
    if (known === undefined) {
      return [];
    }
    const { placement, object } = known;
    for (const unit of this.unitsOf(placement).units) {
      const edge = unit.geometry.edges.find((candidate) => candidate.name === object);
      if (edge !== undefined) {
        return [{ name, points: placedPoints(poseOf(placement, unit.body), edge.points) }];
      }
    }
    return [];
  }

  /**
   * The objects placements know by `names` (see `Placement.known`), under these names and in world coordinates, a face
   * with its boundary; none if no placement knows any of them.
   *
   * # Cost
   * O(k) for the k objects known the first time after a change, then O(f + p) for the f faces of the definitions placed
   * where names are known and the p points of the faces at the objects named.
   */
  knownGeometry(names: Iterable<NameId>): ViewGeometry | null {
    const wanted = new Map<Placement, Set<NameId>>();
    const found = new Set<NameId>();
    for (const name of names) {
      const known = this.knownObjects().get(name);
      if (known !== undefined) {
        found.add(name);
        const group = wanted.get(known.placement) ?? new Set<NameId>();
        wanted.set(known.placement, group.add(known.object));
      }
    }
    if (found.size === 0) {
      return null;
    }
    const bodies = new Map<NameId, ComposedView['bodies'][number]>();
    const faces = new Map<NameId, Revived<FaceMesh>>();
    for (const [placement, objects] of wanted) {
      const { view } = this.unitsOf(placement);
      const known = (name: NameId) => placement.known?.get(name) ?? name;
      for (const mesh of view.faces.values()) {
        const whole = objects.has(mesh.face);
        const edges = mesh.edges.filter(({ edge }) => whole || objects.has(edge));
        const vertices = mesh.vertices.filter(({ vertex }) => whole || objects.has(vertex));
        const body = view.bodies.find(({ name }) => name === mesh.body);
        if (edges.length === 0 && vertices.length === 0 && !whole) {
          continue;
        }
        check(body !== undefined, `face ${mesh.face} of body ${mesh.body}, which its definition does not list`);
        bodies.set(body.name, body);
        const pose = poseOf(placement, mesh.body);
        const turned = { ...pose, origin: [0, 0, 0] as const };
        faces.set(known(mesh.face), {
          ...mesh,
          face: known(mesh.face),
          positions: placedPoints(pose, mesh.positions),
          normals: placedPoints(turned, mesh.normals),
          // Of a face at an object, but not named itself, only the boundary is drawn.
          sideNormals: whole ? placedPoints(turned, mesh.sideNormals) : new Float32Array(),
          triangles: whole ? mesh.triangles : new Uint32Array(),
          edges: edges.map((edge) => Object.assign({}, edge, { edge: known(edge.edge) })),
          vertices: vertices.map((vertex) => Object.assign({}, vertex, { vertex: known(vertex.vertex) })),
        });
      }
    }
    const state = new ViewState();
    state.set({ ...EMPTY_VIEW, bodies: [...bodies.values()], faces });
    return assembleViewGeometry(state, found);
  }

  /** The objects the placements know by names of the caller's, by these names. */
  private knownObjects(): ReadonlyMap<NameId, KnownObject> {
    if (this.knownCache === null) {
      const objects = new Map<NameId, KnownObject>();
      for (const placement of this.placements) {
        for (const [object, name] of placement.known ?? []) {
          objects.set(name, { placement, object });
        }
      }
      this.knownCache = objects;
    }
    return this.knownCache;
  }

  /** The units of a placement's definition. */
  private unitsOf(placement: Placement): DefinitionUnits {
    const units = this.definitions.get(placement.definition);
    check(units !== undefined, `definition ${placement.definition} of a placement is not shown`);
    return units;
  }
}

/** The pose a placement draws a body of its definition at: the body's own, or else the placement's. */
function poseOf(placement: Placement, body: NameId): Pose {
  return placement.bodies.find((moved) => moved.body === body)?.pose ?? placement.pose;
}

/** The points of a definition (packed `x, y, z`) at a pose, in world coordinates. */
function placedPoints(pose: Pose, points: ArrayLike<number>): Float32Array<ArrayBuffer> {
  const placed = new Float32Array(points.length);
  for (let i = 0; i + 2 < points.length; i += 3) {
    placed.set(frameToWorld(pose, pointAt(points, i / 3)), i);
  }
  return placed;
}

/**
 * The units of a definition from its view: one per body, in the order of the bodies, each assembled from the faces of
 * its body, reusing the states of the bodies in `held`.
 *
 * # Errors
 * Throws `ViewerBug` for a face whose body the view does not list, or for an inconsistent face mesh.
 */
function definitionUnits(
  definition: number,
  view: ComposedView,
  held: ReadonlyMap<NameId, ViewState>,
): DefinitionUnits {
  const faces = new Map<NameId, Map<NameId, Revived<FaceMesh>>>(view.bodies.map((body) => [body.name, new Map()]));
  for (const [name, mesh] of view.faces) {
    const ofBody = faces.get(mesh.body);
    check(ofBody !== undefined, `face ${name} of body ${mesh.body}, which definition ${definition} does not list`);
    ofBody.set(name, mesh);
  }
  const states = new Map<NameId, ViewState>();
  const units = view.bodies.map((body) => {
    const state = held.get(body.name) ?? new ViewState();
    state.set({ ...EMPTY_VIEW, bodies: [body], faces: faces.get(body.name) ?? new Map(), looks: view.looks });
    states.set(body.name, state);
    return { definition, body: body.name, geometry: assembleViewGeometry(state), looks: view.looks };
  });
  return { view, units, states };
}

/**
 * The floats of an instance record, as the vertex shaders read it per instance: the three rows of the matrix of its
 * pose (four floats each: the row of the rotation and that of the translation), then its state.
 */
export const INSTANCE_FLOATS = 16;

/** The offsets of the rows of the matrix in an instance record. */
export const INSTANCE_ROWS = [0, 4, 8] as const;

/**
 * The offset of the state in an instance record, four floats: the emphasis code of its placement (`EMPHASIS_NONE`:
 * the faces' own), the row of its placement's look plus 1 (0: the faces' own), the first slot of its unit in the slot
 * states of the assembly, and the number of the body it draws (see `bodyNumber`), which replaces that of the faces.
 */
export const INSTANCE_STATE = 12;

/** A unit as the GPU draws it: its first slot in the slot states of the assembly and its instance records. */
export interface UnitLayout {
  readonly placed: PlacedUnit;
  readonly slotBase: number;
  /** One record of [`INSTANCE_FLOATS`] per instance, in the order of the instances. */
  readonly records: Float32Array<ArrayBuffer>;
}

/** The assembly as the GPU draws it. Invariant: the units' slots follow each other from 0 in their order. */
export interface AssemblyLayout {
  readonly units: readonly UnitLayout[];
  /** The slots of all units. */
  readonly slotCount: number;
  /** The instances of all units, each drawing one body. */
  readonly instanceCount: number;
}

/**
 * Lays the placed units out for the GPU: their slots one after the other, and a record per instance with the matrix of
 * its pose and its state (see [`INSTANCE_STATE`]). Every instance draws a body of a number of its own (see
 * `bodyNumber`), so that faces of two placements lying on each other are told apart as those of two bodies are.
 *
 * # Preconditions
 * Every instance's placement is one of `placements`; `lookRow` gives the row of a placement's look, or none where the
 * faces keep their own (while the materials are not shown).
 *
 * # Errors
 * Throws `ViewerBug` for a placement beyond `placements`.
 *
 * # Cost
 * O(i) for i instances: 64 bytes per instance, one allocation per unit.
 */
export function layOutAssembly(
  placed: readonly PlacedUnit[],
  placements: readonly Placement[],
  lookRow: (look: Look) => number | null,
): AssemblyLayout {
  let slotBase = 0;
  let instance = 0;
  const units = placed.map((entry) => {
    const records = new Float32Array(entry.instances.length * INSTANCE_FLOATS);
    entry.instances.forEach(({ placement, pose }, index) => {
      const base = index * INSTANCE_FLOATS;
      const { origin, x, y, z } = pose;
      INSTANCE_ROWS.forEach((row, axis) => {
        records.set([element(x, axis), element(y, axis), element(z, axis), element(origin, axis)], base + row);
      });
      const shown = placements[placement];
      check(shown !== undefined, `placement ${placement} beyond the ${placements.length} placements`);
      const row = shown.look === null ? null : lookRow(shown.look);
      records.set(
        [
          shown.emphasis === null ? EMPHASIS_NONE : emphasisCode(shown.emphasis),
          row === null ? 0 : row + 1,
          slotBase,
          bodyNumber(instance),
        ],
        base + INSTANCE_STATE,
      );
      instance++;
    });
    const layout = { placed: entry, slotBase, records };
    slotBase += entry.unit.geometry.slots.count;
    return layout;
  });
  return { units, slotCount: slotBase, instanceCount: instance };
}
