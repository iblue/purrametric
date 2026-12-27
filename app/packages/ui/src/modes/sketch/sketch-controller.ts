// The controller of the open sketch: it turns pointer and key events into events of the active tool (snapped and
// hit-tested against the sketch as drawn and the model before it), carries out the tool's effects through the store,
// and draws the sketch with the tool's preview on the overlay. A Surface Sketch drawn wrapped takes the pointer on its
// Faces, at the place in the flat of the point of the laid mesh under it, on the turn nearest where it was before.
import type {
  LaidFacesView,
  MeshObjectKind,
  NameId,
  Revived,
  SketchView,
  SnapPointView,
  UnwrapStageView,
} from '@purrametric/protocol';
import { neighbourAt, type Op, outsideObjects, outsidePolylines, type SketchPosition } from '@purrametric/store';
import {
  type CurvePlace,
  type OverlayContext,
  type PickHit,
  type PickKind,
  type PlacementHit,
  SAME_PLACE_PX,
  screenDistance,
  type ScreenPoint,
  staysClick,
  vec3,
} from '@purrametric/viewer/api';

import { placedOccurrence } from '../../assembly/shown';
import { translate } from '../../i18n/i18n';
import { shadowsShown, type UiState } from '../../ui-store';
import type { ControllerDependencies, KeyInput, ModeController, PointerInput } from '../controller';
import { PRIMARY_BUTTON } from '../controller';
import { KNOB_HIT_PX } from '../knob';
import type { PlaneBounds } from './grid';
import { dimensionPlane } from './dimension-geometry';
import { axisOfWay, type DragWay, wayAt } from './drag-way';
import { nearestTurn, onTurn, turnsShown } from './flat';
import { directionsAt, directionsOf, directionsOn, nearestLines, type OutsideCurves, pathsOf } from './guides';
import { sketchLabels } from './labels';
import { paintSketch } from './painter';
import { instanceMarks, patternPicks, revisedPattern } from './pattern-draft';
import { isPatternTool, openingPattern, patternOnPage, seedsThere } from './pattern-tool';
import { type SketchDrawing, wrappedProjection } from './projection';
import { EMPTY_INDEX, nearest, type ScreenIndex } from './screen-index';
import { drawnPoints, framePlaneOf, lookupSketch, outsideKind, type Seen, type SketchLookup } from './sketch-model';
import {
  heldBy,
  hitName,
  hitTest,
  type ModelPick,
  type ModelTarget,
  objectOf,
  offeredCurves,
  type Snap,
  snap,
  snapInSpace,
  type SketchHit,
  type SnapOptions,
  type SpaceOptions,
  type ToSketch,
} from './snap';
import {
  axisNear,
  axisVector,
  FLAT,
  nextWorkPlane,
  inPlane,
  planeFrame,
  type SketchPlane,
  shownWorkPlane,
  sketchToWorld,
  sketchToWorldVector,
  type SpaceView,
  type WorkPlane,
  workPlaneAt,
  worldToSketch,
  worldToSketchVector,
} from './space';
import { EMPTY_MEMORY, remember, type SnapMemory, type Touched } from './snap-memory';
import { norm, onPlane, sub, unit, X_DIRECTION } from './planar';
import { createTool } from './tool-registry';
import {
  samePosition,
  type ToolContext,
  type ToolEffect,
  type ToolEvent,
  type ToolInput,
  type ToolInstance,
} from './tools';
import { unwrapMotion } from './unwrap-motion';
import { Wrapping } from './wrap';

/**
 * What the view of the model before the sketch offers to the sketch, with what it is to the pointer there: its vertices,
 * its edges, the points and curves of earlier sketches and its construction curves to snap to, dimension and constrain
 * to, its faces to select (e.g. to convert them), and its construction planes to select (to put points and lines of a
 * 3D sketch on them; a planar sketch hides them).
 */
export const SKETCH_TARGETS: ReadonlyMap<PickKind, ModelTarget['kind']> = new Map<PickKind, ModelTarget['kind']>([
  ['vertex', 'point'],
  ['sketchPoint', 'point'],
  ['curvePoint', 'point'],
  ['edge', 'curve'],
  ['sketchCurve', 'curve'],
  ['face', 'face'],
  ['plane', 'plane'],
  ['curve', 'curve'],
]);

/**
 * What an object of a component around the part offers to the sketch while the part is edited in the context of an
 * assembly: the same as one of the part.
 */
const PLACED_TARGETS: Readonly<Record<MeshObjectKind, ModelTarget['kind']>> = {
  vertex: 'point',
  edge: 'curve',
  face: 'face',
};

/**
 * The kinds of objects the viewer picks while a sketch is open: those of the model, those of the components around it,
 * and the base planes, which a 3D sketch shows as the planes of its frame (a planar sketch hides them).
 */
export const SKETCH_PICKABLE: readonly PickKind[] = [
  ...SKETCH_TARGETS.keys(),
  'placementVertex',
  'placementEdge',
  'placement',
  'basePlane',
];

/** What the pointer did, as it came, with the settings of the tools as they were then. */
interface PointerArrival {
  readonly kind: 'pointer';
  readonly type: 'down' | 'move' | 'up' | 'doubleClick';
  readonly at: PointerInput;
  /**
   * Where it was in the sketch, for one that waits, as the view may move meanwhile; none for one taken at once, and where
   * the view has no place of the sketch.
   */
  readonly on: SketchPosition | null;
  readonly settings: UiState;
}

/**
 * What the user did, as it came: with the pointer, with a key of the tools, by choosing a tool, which takes what comes
 * after it, or anything else that reads or changes the sketch or its selection, e.g. a command (see
 * `UiState.sketchTurn`).
 */
type Arrival =
  | PointerArrival
  | { readonly kind: 'key'; readonly type: 'escape' | 'enter'; readonly settings: UiState }
  | { readonly kind: 'tool'; readonly chosen: ToolInstance; readonly settings: UiState }
  | { readonly kind: 'act'; readonly act: () => void };

/** What the axes a pointer in a 3D sketch follows pass through: the anchor of the tool, else where it took hold. */
function followedFrom(tool: ToolInstance): SketchPosition | null {
  return tool.anchor() ?? tool.held();
}

/**
 * The sketch controller. What the user does, with the pointer, the keys and the commands, is taken one after the other,
 * each in the sketch that the one before it left: while the kernel changes the sketch it waits as it came, so that a click
 * finds the sketch as the user sees it once the answer is drawn, however fast one follows the other.
 *
 * # Preconditions
 * The mode is `sketch` and the store holds the open sketch.
 */
export function sketchController(dependencies: ControllerDependencies): ModeController {
  const { app, ui, viewer, environment } = dependencies;
  /** The tool chosen last, which the view shows. */
  let tool: ToolInstance = createTool(ui.getState().sketchTool);
  /** The tool that takes what waits next: `tool`, or the one before it until its choice is taken in its turn. */
  let taker: ToolInstance = tool;
  let index: ScreenIndex = EMPTY_INDEX;
  let cursor: Snap | null = null;
  let lookup: SketchLookup | null = null;
  /** The sketch as the last frame drew it, which `index` tells about; none before the first frame. */
  let drawnSketch: Revived<SketchView> | null = null;
  /** Whether a tool waits for the answer to its last batch or measurement before it takes the next events. */
  let answerAwaited = false;
  /** What the user did that is not taken yet, in order (see `ready`). */
  const waiting: Arrival[] = [];
  /** Where the click taken last pressed, on the screen; none once something else than the pointer was taken. */
  let lastPress: ScreenPoint | null = null;
  /** Whether something the user did is being taken now: what follows from it belongs to it and does not wait behind it. */
  let taking = false;
  /** The operations the kernel was last asked to preview, as text, or none if it shows no preview of the tool. */
  let previewed: string | null = null;
  /** What the pointer touched while the tool is active. */
  let memory: SnapMemory = EMPTY_MEMORY;
  /** The components around the part the pointer met, by their paths, with whether the kernel still owes their names. */
  const met = new Map<string, 'awaited' | 'answered'>();
  /** The points the kernel offers to snap to, for the question asked last that it answered. */
  let snapPoints: readonly Revived<SnapPointView>[] = [];
  /** The question the kernel was last asked about them: the revision of the sketch, the anchor, the components met. */
  let askedSnapPoints: string | null = null;
  /**
   * The place of the pointer in the flat of a Surface Sketch: where it was last found, on the turn it went to; the
   * origin before that. Wrapped, the pointer goes to the turn nearest it (see `toSketchOf`).
   */
  let place: SketchPosition = [0, 0, 0];
  /** The size of a pixel of the view in millimetres, as the last frame was drawn. */
  let pixel = 1;
  /** The pointer as it was last over the view; none after it left. */
  let lastPointer: PointerInput | null = null;
  /**
   * The revision of the sketch the pointer was last looked up in by the active tool; none where it would find something
   * else now, with another tool, with other points to snap to or without the preview that the sketch showed then.
   */
  let lookedUpIn: number | null = null;
  /** The instance of the pattern whose page is open whose marker the pointer is on, or none. */
  let pointedInstance: ToolInput['instance'] = null;
  /** The Faces of the open Surface Sketch read for drawing it wrapped, with the laid Faces they were read from. */
  let wrapping: { readonly laid: Revived<LaidFacesView>; readonly faces: Wrapping } | null = null;
  /** The Faces at the stage of Unwrap or Wrap drawn last, with the stage they were read at. */
  let staged: { readonly stage: Revived<UnwrapStageView>; readonly faces: Wrapping } | null = null;
  /** Unwrap and Wrap over time. */
  const motion = unwrapMotion({ ui, environment, stageAt: (stage) => app.actions.unwrapStage(stage) });

  const unsubscribe = ui.subscribe((state, previous) => {
    if (state.sketchTool !== previous.sketchTool) {
      // What waits was done with the tool before, which still takes it.
      tool = createTool(state.sketchTool);
      const chosen: Arrival = { kind: 'tool', chosen: tool, settings: state };
      cursor = null;
      memory = EMPTY_MEMORY;
      lookedUpIn = null;
      syncPreview();
      syncSnapPoints();
      if (taking) {
        take(chosen);
      } else {
        arrived(chosen);
      }
      viewer.requestPaint();
    }
    if (state.mirrorPicks !== previous.mirrorPicks || state.sketchPattern !== previous.sketchPattern) {
      syncPreview();
      viewer.requestPaint();
    }
    if (state.gridShown !== previous.gridShown) {
      viewer.requestPaint();
    }
    if (state.unwrapped !== previous.unwrapped) {
      // What the pointer snapped to lies elsewhere on the screen now.
      cursor = null;
      viewer.requestPaint();
    }
  });
  const unsubscribeSketch = app.store.subscribe((state, previous) => {
    if (state.sketch !== previous.sketch) {
      if (state.sketch && previous.sketch && state.sketch.revision !== previous.sketch.revision && !answerAwaited) {
        revise(state.sketch);
      }
      syncSnapPoints();
    }
    if (state.neighbours !== previous.neighbours) {
      // Under a pointer that rests lies now an object the sketch can take.
      lookedUpIn = null;
      syncSnapPoints();
      viewer.requestPaint();
    }
    if (state.sketchChanges === 0 && previous.sketchChanges > 0) {
      takeWaiting();
    }
    if (state.sketch !== previous.sketch || state.selection !== previous.selection || state.hover !== previous.hover) {
      viewer.requestPaint();
    }
  });

  const sketch = (): Revived<SketchView> | null => app.store.getState().sketch;

  /** The objects outside the sketch the lookup was built with. */
  let lookupOutside: ReturnType<typeof outsideObjects> | null = null;

  /** The lookup of the open sketch, built again only when the sketch or what lies outside it changed. */
  const lookupOf = (open: Revived<SketchView>): SketchLookup => {
    const outside = outsideObjects(app.store.getState());
    if (lookup?.sketch !== open || lookupOutside !== outside) {
      lookup = lookupSketch(open, outside);
      lookupOutside = outside;
    }
    return lookup;
  };

  /** The line of sight in the coordinates of the open sketch. */
  const viewOf = (open: Revived<SketchView>): SketchPosition => worldToSketchVector(open.frame, viewer.viewDirection());

  /** The line of sight in the open sketch if that is a 3D sketch, none in a plane, where a pointer is a place. */
  const sightIn = (open: Revived<SketchView>): SketchPosition | null =>
    open.space === 'spatial' ? viewOf(open) : null;

  /** The work plane positions of a 3D sketch go on now (see `shownWorkPlane`). */
  const workPlaneOf = (open: Revived<SketchView>): WorkPlane => shownWorkPlane(ui.getState().workPlane, viewOf(open));

  /** The direction towards the viewer in the coordinates of the open sketch: +z in a planar one, which faces it. */
  const facingOf = (open: Revived<SketchView>): SketchPosition =>
    open.space === 'planar' ? [0, 0, 1] : vec3.scale(viewOf(open), -1);

  /**
   * The plane a free position of a 3D sketch goes on: that of the dimension whose label the tool places (see
   * `dimensionPlane`), else the work plane through what its axes pass through (see `followedFrom`), else the origin.
   */
  const planeOf = (open: Revived<SketchView>, of: ToolInstance): SketchPlane => {
    const placing = of.labelOf(lookupOf(open));
    return placing === null
      ? workPlaneAt(workPlaneOf(open), followedFrom(of) ?? [0, 0, 0])
      : dimensionPlane(placing, facingOf(open));
  };

  /**
   * How the open sketch lies on its Faces where it is drawn on them: wrapped, with the place of the pointer whose
   * nearest copies are listed; while the Faces move, at their stage, every object as itself. None for a sketch drawn in
   * its plane: a sketch that is not a Surface Sketch, one unwrapped, and one moving whose Faces still lie in the flat.
   */
  const drawnOn = (
    open: Revived<SketchView>,
  ): { readonly faces: Wrapping; readonly place: SketchPosition | null } | null => {
    const laid = app.store.getState().flat?.laid;
    const unwrapped = ui.getState().unwrapped;
    if (!open.surface || !laid) {
      return null;
    }
    if (wrapping?.laid !== laid) {
      // A stage read on the Faces before belongs to them.
      wrapping = { laid, faces: Wrapping.of(laid) };
      staged = null;
    }
    if (unwrapped === null) {
      return { faces: wrapping.faces, place };
    }
    const { shown } = unwrapped;
    if (shown.kind !== 'moving') {
      return null;
    }
    if (shown.stage === null) {
      // Before the first stage the Faces lie where they set out from.
      return shown.toward === 'flat' ? { faces: wrapping.faces, place: null } : null;
    }
    if (staged?.stage !== shown.stage) {
      staged = { stage: shown.stage, faces: wrapping.faces.staged(shown.stage) };
    }
    return { faces: staged.faces, place: null };
  };

  /** The Faces of the open sketch read for finding the pointer on them: wrapped at rest; none otherwise. */
  const wrappedOf = (open: Revived<SketchView>): Wrapping | null => {
    const drawn = drawnOn(open);
    return drawn === null || drawn.place === null ? null : drawn.faces;
  };

  /** Whether the Faces of the open sketch move between the model and the flat: the pointer finds nothing then. */
  const moving = () => ui.getState().unwrapped?.shown.kind === 'moving';

  /**
   * Where a position of the open sketch lies on the screen, for snapping: through its frame, or wrapped on its Faces
   * (see `wrappedProjection`).
   */
  const toScreenOf = (open: Revived<SketchView>): SketchDrawing['point'] => {
    const drawn = drawnOn(open);
    if (drawn === null) {
      return (position) => viewer.project(sketchToWorld(open.frame, position));
    }
    const projection = wrappedProjection(drawn.faces, turnsShown(open), drawn.place, {
      project: (point) => viewer.project(point),
      occluded: (point) => viewer.occluded(point),
    });
    return (position) => projection.point(position);
  };

  /**
   * Turns a screen position into the open sketch's coordinates: onto its plane, or in a 3D sketch onto the plane of
   * the tool (see `planeOf`); wrapped, onto the Faces under it, at the place in the flat of the point of the laid mesh
   * there, on the turn shown nearest the pointer's place (see `nearestTurn`), or none off the Faces; none while the
   * Faces move.
   */
  const toSketchOf = (open: Revived<SketchView>, of: ToolInstance = tool): ToSketch => {
    if (moving()) {
      return () => null;
    }
    const faces = wrappedOf(open);
    if (faces !== null) {
      const turns = turnsShown(open);
      return (at: ScreenPoint) => {
        const hit = viewer.faceAt(at);
        const q = hit && faces.flatAt(hit.name, hit.triangle, hit.point);
        if (!q) {
          return null;
        }
        const main: SketchPosition = [q[0], q[1], 0];
        return onTurn(nearestTurn(turns, main, place), main);
      };
    }
    if (open.space === 'planar') {
      return (at: ScreenPoint) => viewer.pointInFrame(at, open.frame);
    }
    const plane = planeOf(open, of);
    const frame = planeFrame(open.frame, plane);
    return (at: ScreenPoint) => {
      const local = viewer.pointInFrame(at, frame);
      return local && inPlane(plane, [local[0], local[1]]);
    };
  };

  /** How the open 3D sketch is seen (see `SpaceView`). */
  const spaceViewOf = (open: Revived<SketchView>): SpaceView => ({
    toScreen: (position) => viewer.project(position, open.frame),
    sight: viewOf(open),
    onAxis: (at, anchor, axis) => {
      const world = viewer.pointOnLine(
        at,
        sketchToWorld(open.frame, anchor),
        sketchToWorldVector(open.frame, axisVector(axis)),
      );
      return world && worldToSketch(open.frame, world);
    },
  });

  /** The way the drag of what the tool `of` holds in a 3D sketch goes with the pointer there (see `wayAt`), if any. */
  const wayOf = (open: Revived<SketchView>, of: ToolInstance, pointer: PointerInput): DragWay | null => {
    const [way, from] = [of.way(), of.held()];
    return way !== null && from && open.space === 'spatial'
      ? wayAt(way, from, pointer.screen, workPlaneOf(open), spaceViewOf(open), !pointer.suppressSnap)
      : null;
  };

  /** What a pointer in a 3D sketch follows: the axes of its frame through the anchor, in a drag those of its way. */
  const spaceOptionsOf = (open: Revived<SketchView>, way: DragWay | null): SpaceOptions => {
    const view = spaceViewOf(open);
    return {
      axisAt: (at, anchor) =>
        way === null ? (axisNear(at, anchor, view)?.axis ?? null) : axisOfWay(way, anchor, at, workPlaneOf(open), view),
      onAxis: view.onAxis,
      pixel,
    };
  };

  /**
   * Where the open sketch has a point of the model, given in world coordinates: its image in the plane, along the normal
   * of the plane, as the kernel takes objects of the model into the sketch, however the view looks at the plane; in a 3D
   * sketch the point itself. A Surface Sketch drawn on its Faces has it where the Faces are seen under it, or not at all.
   */
  const imageOf = (open: Revived<SketchView>, point: SketchPosition): SketchPosition | null => {
    if (wrappedOf(open) !== null) {
      const screen = viewer.project(point);
      return screen && toSketchOf(open)(screen);
    }
    const [x, y, z] = worldToSketch(open.frame, point);
    return [x, y, open.space === 'spatial' ? z : 0];
  };

  /**
   * The name the sketch knows an object of a component around by, `awaited` where the kernel still has to tell the
   * names of its component, which it is asked for here when the pointer first meets the component; none if it told
   * none.
   */
  const knownName = (hit: PlacementHit): NameId | 'awaited' | null => {
    const { assembly, neighbours } = app.store.getState();
    const path = (assembly && placedOccurrence(assembly, hit.placement))?.path;
    if (path === undefined) {
      return null;
    }
    const neighbour = neighbourAt(neighbours, path);
    if (neighbour !== null) {
      return neighbour.known.get(hit.name) ?? null;
    }
    const key = path.join();
    if (!met.has(key)) {
      met.set(key, 'awaited');
      void app.actions.meetNeighbour(path).then(() => {
        met.set(key, 'answered');
        takeWaiting();
      });
    }
    return met.get(key) === 'awaited' ? 'awaited' : null;
  };

  /** Whether an object of a component lies under a screen position whose name the kernel still has to tell. */
  const awaitsName = (at: ScreenPoint): boolean => {
    if (app.store.getState().assembly === null) {
      return false;
    }
    const hit = viewer.pick(at);
    return hit?.kind === 'placement' && knownName(hit) === 'awaited';
  };

  /** What the sketch takes an object under the pointer for, by its name; none for what is no object outside it. */
  const targetOf = (hit: PickHit, open: Revived<SketchView>): Pick<ModelTarget, 'kind' | 'name'> | null => {
    if (hit.kind === 'basePlane') {
      const name = framePlaneOf(open, hit.plane);
      return name === null ? null : { kind: 'plane', name };
    }
    if (hit.kind === 'placement') {
      const name = knownName(hit);
      return typeof name === 'number' ? { kind: PLACED_TARGETS[hit.object], name } : null;
    }
    // On the Debug tab the viewer picks debug shapes as well.
    if (hit.kind === 'origin' || hit.kind === 'debug') {
      return null;
    }
    const kind = SKETCH_TARGETS.get(hit.kind);
    return kind === undefined ? null : { kind, name: hit.name };
  };

  /**
   * The objects outside the sketch under a screen position, those of the model and of the components around, with where
   * the sketch has them (see `imageOf`); a base plane as the plane of the frame of a 3D sketch it is.
   */
  const modelPickOf =
    (open: Revived<SketchView>): ModelPick =>
    (at: ScreenPoint) => {
      const hit = viewer.pick(at);
      const found = hit && targetOf(hit, open);
      if (!hit || !found) {
        return null;
      }
      const seen = viewer.project(hit.point);
      const position = imageOf(open, hit.point);
      if (!seen || !position) {
        return null;
      }
      // Drawn on its Faces, a Surface Sketch lies nowhere beside them.
      const source = wrappedOf(open) === null ? worldToSketch(open.frame, hit.point) : position;
      const target: ModelTarget = { ...found, seen, source, position };
      return found.kind === 'curve' ? { ...target, screen: imageOnScreen(found.name, open) } : target;
    };

  /**
   * The points of the polylines of an object outside the sketch in world coordinates, one polyline after the other with
   * a break (none) between them; a vertex and a point of an earlier sketch have one point; empty if there is no such
   * object.
   */
  const modelPoints = (name: NameId): readonly (SketchPosition | null)[] => {
    const points: (SketchPosition | null)[] = [];
    const shape = outsidePolylines(app.store.getState(), name);
    for (const polyline of shape?.polylines ?? []) {
      if (points.length > 0) {
        points.push(null);
      }
      for (let i = 0; i + 2 < polyline.length; i += 3) {
        const point: SketchPosition = [polyline[i] ?? 0, polyline[i + 1] ?? 0, polyline[i + 2] ?? 0];
        points.push(shape?.pose ? sketchToWorld(shape.pose, point) : point);
      }
    }
    return points;
  };

  /**
   * The image of an object of the model on the screen (see `imageOf`), as `modelPoints` lists its points, none where one
   * lies behind the camera: of a Surface Sketch drawn on its Faces, where the object itself is seen.
   */
  const imageOnScreen = (name: NameId, open: Revived<SketchView>): readonly (ScreenPoint | null)[] => {
    const wrapped = wrappedOf(open) !== null;
    return modelPoints(name).map((point) => {
      const image = point && (wrapped ? point : imageOf(open, point));
      return image && viewer.project(wrapped ? image : sketchToWorld(open.frame, image));
    });
  };

  /**
   * What the pointer is over, as something to remember on the turn it is found on: a point, or a line of the sketch or
   * of the model.
   */
  const touched = (hit: SketchHit | null, open: Revived<SketchView>): Touched | null => {
    const known = lookupOf(open);
    if (hit?.kind === 'point') {
      const [outside] = modelPoints(hit.name);
      const position = known.seenPosition(hit) ?? (outside ? imageOf(open, outside) : null);
      return position && { kind: 'point', name: hit.name, turn: hit.turn, position };
    }
    if (hit?.kind !== 'curve') {
      return null;
    }
    if (known.entity(hit.name)?.geometry.type === 'line') {
      // The direction of a line of the sketch is read again when it is used.
      return { kind: 'line', name: hit.name, turn: hit.turn, direction: X_DIRECTION };
    }
    const direction = outsideDirection(hit.name, known, open);
    return direction && { kind: 'line', name: hit.name, turn: hit.turn, direction };
  };

  /**
   * The unit direction of the image of a line outside the sketch, or none for another object and for a line whose image is
   * a point, which the view shows no longer than one place.
   */
  const outsideDirection = (name: NameId, known: SketchLookup, open: Revived<SketchView>) => {
    const outside = known.outside(name);
    if (outside === null || outsideKind(outside, open.space) !== 'line') {
      return null;
    }
    const points = modelPoints(name);
    const [first, last] = [points[0], points.at(-1)];
    const start = first && imageOf(open, first);
    const end = last && imageOf(open, last);
    if (!start || !end) {
      return null;
    }
    const run = sub(onPlane(end), onPlane(start));
    return norm(run) > SAME_PLACE_PX * pixel ? unit(run, X_DIRECTION) : null;
  };

  /** What the sketch does not hold of the curves outside it: their centres from the kernel, their directions as drawn. */
  const outsideCurves = (known: SketchLookup, open: Revived<SketchView>): OutsideCurves => ({
    center: (name) => snapPoints.find(({ kind }) => kind.type === 'center' && kind.curve === name)?.position ?? null,
    direction: (name) => outsideDirection(name, known, open),
  });

  /**
   * How deep the view shows the curves a point the kernel offers lies on (see `SnapOptions.depthOf`): of the model each
   * curve at the place whose image the point is, in a 3D sketch at the point itself, the centre of a circle wherever
   * the circle is seen; the sketch draws its own curves in front of everything. None if a curve is not seen there, or
   * is no longer in the sketch.
   */
  const depthOf =
    (open: Revived<SketchView>): SnapOptions['depthOf'] =>
    ({ offered, turn, position }) => {
      const known = lookupOf(open);
      const at: CurvePlace =
        offered.type === 'center'
          ? 'anywhere'
          : { point: sketchToWorld(open.frame, position), direction: sightIn(open) ?? open.frame.z };
      const depths = offeredCurves(offered, turn).map(({ name }) =>
        known.entity(name) ? -Infinity : known.outside(name) ? viewer.curveDepth(name, at) : null,
      );
      return depths.reduce(
        (deepest, depth) => (deepest === null || depth === null ? null : Math.max(deepest, depth)),
        -Infinity,
      );
    };

  /** What the pointer snaps to besides what is drawn, for a pointer event the tool `of` takes with `settings`. */
  const snapOptions = (
    pointer: PointerInput,
    open: Revived<SketchView>,
    of: ToolInstance,
    { originShown, angleRaster, gridSnap }: UiState,
  ): SnapOptions => {
    const known = lookupOf(open);
    const lineFrom = of.lineFrom();
    const anchor = of.anchor();
    const outside = outsideCurves(known, open);
    const remembered = memory.points.flatMap((point) => {
      const now = known.seenPosition(point) ?? (known.outside(point.name) ? point.position : null);
      return now ? [{ name: point.name, turn: point.turn, position: now }] : [];
    });
    return {
      suppressed: pointer.suppressSnap,
      excluded: of.excluded(known),
      keepsLevel: of.keepsLevel(known),
      placed: of.placed(),
      alignWith: originShown ? [{ name: known.origin, turn: 0, position: [0, 0, 0] }, ...remembered] : remembered,
      directions:
        lineFrom && anchor
          ? [
              ...(lineFrom.point === null ? [] : directionsAt(lineFrom.point, known, outside)),
              ...lineFrom.curves.flatMap((curve) => directionsOn(curve, anchor, known, outside)),
              ...directionsOf(memory.lines, known),
              ...directionsOf(nearestLines(index.curves, pointer.screen, known), known),
            ]
          : [],
      paths: pathsOf(known),
      scope: of.snapScope(),
      toScreen: toScreenOf(open),
      depthOf: depthOf(open),
      angleRaster,
      // The grid lies in the plane of the sketch, where it is drawn: not on the Faces of a sketch drawn on them.
      grid: gridSnap && drawnOn(open) === null,
    };
  };

  /** The pointer as the tool `of` sees it in the sketch as drawn, with the settings `settings`. */
  const input = (
    pointer: PointerInput,
    open: Revived<SketchView>,
    of: ToolInstance,
    settings: UiState = ui.getState(),
  ): ToolInput => {
    const way = wayOf(open, of, pointer);
    const toSketch = toSketchOf(open, of);
    const model = modelPickOf(open);
    const options = snapOptions(pointer, open, of, settings);
    const space = spaceOptionsOf(open, way);
    const from = of.held();
    const axis = way !== null && from && !options.suppressed ? space.axisAt(pointer.screen, from) : null;
    const onWay = from && axis !== null ? space.onAxis(pointer.screen, from, axis) : toSketch(pointer.screen);
    return {
      snap:
        open.space === 'spatial'
          ? snapInSpace(pointer.screen, index, toSketch, followedFrom(of), model, options, space)
          : snap(pointer.screen, index, toSketch, of.anchor(), model, options),
      position: toSketch(pointer.screen),
      hit: hitTest(pointer.screen, index, toSketch, model, of.prefers(context(open, settings))),
      instance: nearest(index.markers, pointer.screen, KNOB_HIT_PX)?.index ?? null,
      screen: pointer.screen,
      drag: way === null ? null : { way, place: onWay },
      toggle: pointer.toggle,
    };
  };

  const context = (open: Revived<SketchView>, settings: UiState = ui.getState()): ToolContext => ({
    construction: settings.construction,
    text: { ...settings.textDraft, text: translate(settings.locale, 'sketch.newText') },
    selection: app.store.getState().selection,
    polygonSides: settings.polygonSides,
    splineDegree: settings.splineDegree,
    filletRadius: settings.filletRadius,
    chamfer: settings.chamfer,
    bridgeEnds: settings.bridgeEnds,
    // No setting a click carries, but what the clicks and keys before it, and the page, left the tool at.
    mirrorPicks: ui.getState().mirrorPicks,
    editedPattern: settings.editedPattern,
    pattern: ui.getState().sketchPattern,
    activeField: ui.getState().activeField,
    plane: open.space === 'spatial' ? workPlaneAt(workPlaneOf(open), [0, 0, 0]) : FLAT,
    lookup: lookupOf(open),
    outside: outsideCurves(lookupOf(open), open),
    sameClick: (a, b) => {
      const toScreen = toScreenOf(open);
      const [p, q] = [toScreen(a), toScreen(b)];
      return p && q ? staysClick(p, q) : samePosition(a, b);
    },
  });

  /** The line of sight a drag in the open sketch goes along (see `sightIn`). */
  const sightNow = (): SketchPosition | null => {
    const open = sketch();
    return open && sightIn(open);
  };

  /** Carries out the effects of the tool `of`. */
  const apply = (effects: readonly ToolEffect[], of: ToolInstance) => {
    for (const effect of effects) {
      switch (effect.type) {
        case 'batch':
          sendBatch(effect.ops, of);
          break;
        case 'drag':
          void app.actions.dragPoint(effect.point, effect.target, sightNow());
          break;
        case 'dragEntity':
          void app.actions.dragEntity(effect.entity, effect.grab, effect.target, sightNow());
          break;
        case 'endDrag':
          void app.actions.endDrag(effect.ops);
          break;
        case 'select':
          select(effect.names, effect.toggle);
          break;
        case 'dimension':
          ui.setState({ dimension: { draft: effect.draft, place: effect.place } });
          break;
        case 'measure':
          measure(effect.picks, of);
          break;
        case 'editText':
          app.actions.select([effect.text]);
          ui.setState({ editedText: effect.text });
          break;
        case 'mirrorPicks':
          ui.setState({ mirrorPicks: effect.picks });
          break;
        case 'pattern':
          ui.setState({ sketchPattern: effect.draft, activeField: effect.field });
          break;
        case 'editPattern': {
          const open = sketch();
          const opening = open && openingPattern(effect.pattern, open);
          // A tool the user chose meanwhile stays.
          if (opening && of === tool) {
            ui.setState(opening);
          }
          break;
        }
        case 'exitTool':
          dropRepeated();
          ui.setState({ sketchPattern: null, activeField: null });
          if (of === tool) {
            ui.setState({ sketchTool: 'select' });
          } else {
            // The user chose another tool meanwhile, which stays; what comes before its choice selects.
            taker = createTool('select');
          }
          break;
      }
    }
    viewer.requestPaint();
  };

  /**
   * Drops what waits and only repeats the click taken last, e.g. the second click of a double click: it was meant for
   * the tool that this click left, and would pick with the next one.
   */
  const dropRepeated = () => {
    const click = lastPress;
    if (click === null) {
      return;
    }
    const other = waiting.findIndex((next) => next.kind !== 'pointer' || !staysClick(click, next.at.screen));
    waiting.splice(0, other < 0 ? waiting.length : other);
  };

  const select = (names: readonly NameId[], toggle: boolean) => {
    if (!toggle) {
      app.actions.select(names);
      return;
    }
    for (const name of names) {
      app.actions.toggleSelected(name);
    }
  };

  /** Asks the kernel for the dimensions a pick allows and tells the tool that asked, before the events after the pick. */
  const measure = (picks: readonly Seen[], asker: ToolInstance) => {
    answerAwaited = true;
    void app.actions.dimensionCandidates(picks).then((candidates) => {
      answerAwaited = false;
      if (asker === taker) {
        deliver({ type: 'candidates', picks, candidates: candidates ?? [] }, asker);
      }
      takeWaiting();
    });
  };

  /**
   * Has the kernel preview what a click at the pointer would create, or end the preview if nothing. Not while an answer
   * is awaited: a batch would be previewed on top of itself, and its answer settles the preview. A preview the kernel
   * refuses ends too, or the one before it would stay at a position the pointer has left.
   * Until the end of a preview is answered the sketch still shows it, e.g. a corner cut back: the pointer, which may be
   * on that corner again and found none there, is taken once more on the sketch without it.
   */
  const syncPreview = () => {
    const open = sketch();
    if (answerAwaited || !open) {
      return;
    }
    const ops = tool.draft(cursor, context(open));
    const wanted = ops && JSON.stringify(ops);
    if (wanted === previewed) {
      return;
    }
    previewed = wanted;
    if (!ops) {
      ui.setState({ sketchRefused: null });
      void app.actions.endSketchPreview().then(() => {
        if (previewed === null) {
          lookedUpIn = null;
          viewer.requestPaint();
        }
      });
      return;
    }
    void app.actions.previewSketch(ops).then((result) => {
      if (previewed !== wanted || result.kind === 'superseded') {
        return;
      }
      ui.setState({ sketchRefused: result.kind === 'refused' ? result.error : null });
      if (result.kind === 'refused') {
        void app.actions.endSketchPreview();
      }
    });
  };

  /**
   * Asks the kernel for the points to snap to if the question changed: another state of the sketch's history, another
   * start of a line, or another component around whose objects the sketch knows. A preview or a drag asks nothing: it
   * changes neither. An answer to an older question is dropped.
   */
  const syncSnapPoints = () => {
    const open = sketch();
    if (!open) {
      return;
    }
    const anchor = tool.lineFrom() ? tool.anchor() : null;
    const question = JSON.stringify([open.revision, anchor, app.store.getState().neighbours.length]);
    if (question === askedSnapPoints) {
      return;
    }
    askedSnapPoints = question;
    void app.actions.snapPoints(anchor).then((points) => {
      if (points && question === askedSnapPoints) {
        snapPoints = points;
        lookedUpIn = null;
        viewer.requestPaint();
      }
    });
  };

  /** Takes back the last click the tool holds (see `UiState.sketchBack`), in its turn. */
  const goBack = () =>
    inItsTurn(() => {
      step(taker, (known) => taker.goBack(known));
      viewer.requestPaint();
    });

  /** Says whether an undo takes back a click of the tool (see `UiState.sketchBack`), after its state changed. */
  const syncBack = () => {
    const sketchBack = taker.canGoBack() ? goBack : null;
    if (ui.getState().sketchBack !== sketchBack) {
      ui.setState({ sketchBack });
    }
  };

  /**
   * Has the active tool take over a change of the sketch's history that no batch of a tool made (an undo, a redo, a
   * command), which also ended the preview in the kernel: what the tool and the pointer hold of the sketch may be gone.
   */
  const revise = (open: Revived<SketchView>) => {
    const known = lookupOf(open);
    for (const of of new Set([tool, taker])) {
      of.revise(known);
    }
    cursor = cursor && heldBy(known, cursor);
    previewed = null;
    const { sketchPattern } = ui.getState();
    if (sketchPattern) {
      const pattern = revisedPattern(sketchPattern, known);
      const leaves = pattern === null && patternOnPage(ui.getState()) !== null;
      ui.setState({ sketchPattern: pattern, ...(leaves && { sketchTool: 'select' }) });
    }
    syncBack();
    syncPreview();
  };

  /** Does `act` as something the user did, taken now (see `taking`). */
  const asTaken = (act: () => void) => {
    const before = taking;
    taking = true;
    try {
      act();
    } finally {
      taking = before;
    }
  };

  /**
   * Carries out what a tool does now in the open sketch with `settings`, if there is one, and what follows from its new
   * state.
   */
  const step = (
    of: ToolInstance,
    does: (known: ToolContext) => readonly ToolEffect[],
    settings: UiState = ui.getState(),
  ) => {
    const open = sketch();
    if (open) {
      asTaken(() => apply(does(context(open, settings)), of));
      syncBack();
      syncPreview();
      syncSnapPoints();
    }
  };

  /** Hands an event to a tool now. */
  const deliver = (event: ToolEvent, of: ToolInstance, settings?: UiState) =>
    step(of, (known) => of.handle(event, known), settings);

  /** Sends the batch of a tool and tells the tool how it went, before the events that waited for it. */
  const sendBatch = (ops: readonly Op[], sender: ToolInstance) => {
    answerAwaited = true;
    void app.actions.editSketch(ops).then((result) => {
      answerAwaited = false;
      if (result.kind === 'ok') {
        // The edit replaces the preview in the kernel.
        previewed = null;
      }
      if (sender === taker) {
        deliver(
          result.kind === 'ok' ? { type: 'applied', created: result.sketch.created } : { type: 'refused' },
          sender,
        );
      } else {
        syncPreview();
      }
      takeWaiting();
    });
  };

  /**
   * Whether what the user did can be taken as they meant it: a tool has every answer it waits for, no change of the sketch
   * is on its way, and for the pointer the view shows the sketch as it is, so that it finds what the user will see
   * there, and the sketch knows the object of a component under it.
   */
  const ready = (arrival: Arrival): boolean =>
    !answerAwaited &&
    app.store.getState().sketchChanges === 0 &&
    (arrival.kind !== 'pointer' ||
      (drawnSketch !== null && drawnSketch === sketch() && !awaitsName(arrival.at.screen)));

  /** Takes what waited, in order, as far as it can be taken now. */
  const takeWaiting = () => {
    for (let next = waiting[0]; next !== undefined && ready(next); next = waiting[0]) {
      waiting.shift();
      take(next);
    }
  };

  /**
   * Takes what arrived now, in the sketch as drawn. A pointer that waited is where it pointed to in the sketch when it
   * arrived, also after the view moved meanwhile. What is no act of a tool is done also after the sketch closed, e.g. the
   * command to save the part that follows its end.
   */
  const take = (arrival: Arrival) => {
    if (arrival.kind !== 'pointer') {
      lastPress = null;
    } else if (arrival.type === 'down') {
      lastPress = arrival.at.screen;
    }
    if (arrival.kind === 'act') {
      asTaken(arrival.act);
      return;
    }
    const open = sketch();
    if (!open) {
      return;
    }
    const { settings } = arrival;
    if (arrival.kind === 'tool') {
      const { chosen } = arrival;
      const { sketchPattern } = ui.getState();
      taker = chosen;
      if (sketchPattern) {
        // Chosen while the page of the pattern was open: the pattern goes, and the tool begins with what it repeats.
        ui.setState({ sketchPattern: null, activeField: null });
        select(seedsThere(sketchPattern, lookupOf(open)), false);
      }
      step(chosen, (known) => chosen.begin(known), settings);
      return;
    }
    const of = taker;
    if (arrival.kind === 'key') {
      deliver({ type: arrival.type }, of, settings);
      return;
    }
    const { type, at, on } = arrival;
    const there = on && toScreenOf(open)(on);
    const screen = there && screenDistance(there, at.screen) > SAME_PLACE_PX ? there : at.screen;
    const toolInput = input({ ...at, screen }, open, of, settings);
    if (toolInput.position) {
      place = toolInput.position;
    }
    if (type === 'move' && of === tool) {
      lookedUpIn = open.revision;
      cursor = toolInput.snap;
      memory = remember(memory, touched(toolInput.hit, open));
    }
    deliver({ type, input: toolInput }, of, settings);
    if (type === 'move' && of === tool) {
      showTaken(toolInput);
    }
  };

  /**
   * Takes what the user did, at once or after what waits. A move of the pointer does not wait for the kernel, only for its
   * turn, so that a drag and the view follow the pointer; the view follows a move that waits as well.
   */
  const arrived = (arrival: Arrival) => {
    const move = arrival.kind === 'pointer' && arrival.type === 'move';
    if (waiting.length === 0 && (move || ready(arrival))) {
      take(arrival);
      return;
    }
    const open = sketch();
    waiting.push(
      arrival.kind === 'pointer' && open ? { ...arrival, on: toSketchOf(open)(arrival.at.screen) } : arrival,
    );
    if (move && open) {
      const toolInput = input(arrival.at, open, tool);
      cursor = toolInput.snap;
      showTaken(toolInput);
      viewer.requestPaint();
    }
  };

  const pointer = (type: PointerArrival['type'], at: PointerInput) => {
    if (sketch()) {
      lastPointer = at;
      arrived({ kind: 'pointer', type, at, on: null, settings: ui.getState() });
    }
  };

  const key = (type: 'escape' | 'enter') => arrived({ kind: 'key', type, settings: ui.getState() });

  /** See `UiState.sketchTurn`. */
  const inItsTurn = (act: () => void) => {
    if (taking) {
      act();
    } else {
      arrived({ kind: 'act', act });
    }
  };

  /**
   * Shows what a click at the pointer would take, the object as hovered and the position in the status line: what the
   * position snaps to where the tool places something there, else what lies under the pointer.
   */
  const showTaken = ({ snap: snapped, position, hit, instance }: ToolInput) => {
    const placed = tool.marksSnap() ? snapped : null;
    pointedInstance = instance;
    ui.setState({ cursor: placed?.position ?? position });
    app.actions.setHover(instance ? null : tool.marksSnap() ? snapped && objectOf(snapped) : hit && hitName(hit));
  };

  /** The part of the sketch's plane the corners of the view show, or none where one looks along the plane. */
  const shownBounds = (overlay: OverlayContext, open: Revived<SketchView>): PlaneBounds | null => {
    const toSketch = toSketchOf(open);
    const { clientWidth: width, clientHeight: height } = overlay.context.canvas;
    const xs: number[] = [];
    const ys: number[] = [];
    for (const [x, y] of [
      [0, 0],
      [width, 0],
      [0, height],
      [width, height],
    ] as const) {
      const corner = toSketch({ x, y });
      if (!corner) {
        return null;
      }
      xs.push(corner[0]);
      ys.push(corner[1]);
    }
    return { minX: Math.min(...xs), maxX: Math.max(...xs), minY: Math.min(...ys), maxY: Math.max(...ys) };
  };

  syncSnapPoints();
  ui.setState({ sketchTurn: inItsTurn, sketchKey: key });

  return {
    pickable: () => SKETCH_PICKABLE,
    pointerDown(at) {
      if (at.button === PRIMARY_BUTTON) {
        pointer('down', at);
      }
    },
    pointerMove: (at) => pointer('move', at),
    pointerUp(at) {
      if (at.button === PRIMARY_BUTTON) {
        pointer('up', at);
      }
    },
    doubleClick: (at) => pointer('doubleClick', at),
    pointerLeave() {
      lastPointer = null;
      cursor = null;
      pointedInstance = null;
      ui.setState({ cursor: null });
      app.actions.setHover(null);
      syncPreview();
      viewer.requestPaint();
    },
    wheel: () => false,
    keyDown({ key: pressed }: KeyInput) {
      if (pressed === 'Escape') {
        key('escape');
        return true;
      }
      if (pressed === 'Enter') {
        key('enter');
        return true;
      }
      if (pressed === 'Tab' && sketch()?.space === 'spatial') {
        inItsTurn(() => {
          const open = sketch();
          if (open) {
            // The plane after the one positions go on now, which may stand in for one seen edge-on.
            ui.setState({ workPlane: nextWorkPlane(workPlaneOf(open)) });
            tool.takePlane(lookupOf(open));
            viewer.requestPaint();
          }
        });
        return true;
      }
      return false;
    },
    reach() {
      const open = sketch();
      // On its Faces it reaches no farther than they do.
      return open === null || drawnOn(open) !== null ? [] : drawnPoints(open);
    },
    paint(overlay: OverlayContext) {
      pixel = overlay.pixel;
      const open = sketch();
      if (!open) {
        index = EMPTY_INDEX;
        drawnSketch = null;
        return;
      }
      const state = app.store.getState();
      const drawn = drawnOn(open);
      const pattern = patternOnPage(ui.getState());
      // The camera moves under a pointer that rests, and an answer of the kernel changes the sketch under it: the pointer
      // is taken again where it is, as if it had moved there, once this frame is drawn; wrapped on its Faces, on the turn
      // nearest where it was.
      const resting = lastPointer;
      const now = resting && toSketchOf(open)(resting.screen);
      const elsewhere = now !== null && now.some((coordinate, axis) => coordinate !== place[axis]);
      const again = resting !== null && (elsewhere || lookedUpIn !== open.revision);
      queueMicrotask(() => {
        takeWaiting();
        if (again && lastPointer === resting && waiting.length === 0) {
          pointer('move', resting);
        }
      });
      index = paintSketch(overlay, {
        sketch: open,
        frame: open.frame,
        // What the page of a pattern holds shows as selected: it is what the user picked.
        selection: new Set(pattern ? [...state.selection, ...patternPicks(pattern)] : state.selection),
        hover: state.hover,
        preview: tool.preview(cursor),
        markers: pattern ? instanceMarks(pattern, open, pointedInstance ?? null) : [],
        labels: sketchLabels(ui.getState().locale),
        originShown: ui.getState().originShown,
        snapPoints,
        snap: tool.marksSnap() ? cursor : null,
        grid: ui.getState().gridShown && open.space === 'planar' && !drawn ? shownBounds(overlay, open) : null,
        facing: facingOf(open),
        laid: open.surface ? (state.flat?.laid ?? null) : null,
        wrapped: drawn && { wrapping: drawn.faces, place: drawn.place },
        shadows: shadowsShown(ui.getState().unwrapped),
        // A free position lies on the work plane, which the mark shows; on a point, an axis or a curve it does not.
        workPlane:
          open.space === 'spatial' && tool.marksSnap() && cursor?.target.kind === 'free' && cursor.inference === null
            ? { plane: workPlaneOf(open), at: cursor.position }
            : null,
      });
      drawnSketch = open;
    },
    dispose() {
      // The clicks that wait go with the sketch; what is no act of a tool is still done, once it is closed.
      const acts = waiting.splice(0).flatMap((arrival) => (arrival.kind === 'act' ? [arrival.act] : []));
      queueMicrotask(() => {
        for (const act of acts) {
          act();
        }
      });
      lastPointer = null;
      motion.dispose();
      unsubscribe();
      unsubscribeSketch();
      // A value being typed belongs to the sketch, and so does the flat it is drawn in.
      ui.setState({
        cursor: null,
        dimension: null,
        unwrapped: null,
        sketchTurn: null,
        sketchKey: null,
        sketchBack: null,
        sketchRefused: null,
        sketchPattern: null,
        // The tool of a pattern is nothing without the pattern it holds.
        ...(isPatternTool(ui.getState().sketchTool) && { sketchTool: 'select' }),
      });
    },
  };
}
