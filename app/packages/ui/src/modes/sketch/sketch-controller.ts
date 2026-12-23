// The controller of the open sketch: it turns pointer and key events into events of the active tool (snapped and
// hit-tested against the sketch as drawn and the model before it), carries out the tool's effects through the store,
// and draws the sketch with the tool's preview on the overlay. A Surface Sketch drawn wrapped takes the pointer on its
// Faces, at the place in the flat of the point of the laid mesh under it, on the turn nearest where it was before.
import type {
  ComposedView,
  LaidFacesView,
  NameId,
  Revived,
  SketchView,
  SnapPointView,
  UnwrapStageView,
} from '@purrametric/protocol';
import { type Op, type SketchPosition, viewObjects, viewPolylines } from '@purrametric/store';
import { type OverlayContext, type PickKind, type ScreenPoint, vec3 } from '@purrametric/viewer/api';

import { translate } from '../../i18n/i18n';
import { shadowsShown } from '../../ui-store';
import type { ControllerDependencies, KeyInput, ModeController, PointerInput } from '../controller';
import { PRIMARY_BUTTON } from '../controller';
import type { PlaneBounds } from './grid';
import { dimensionPlane } from './dimension-geometry';
import { nearestTurn, onTurn, turnsShown } from './flat';
import { directionsAt, directionsOf, directionsOn, nearestLines, type OutsideCurves, pathsOf } from './guides';
import { sketchLabels } from './labels';
import { paintSketch } from './painter';
import { type SketchDrawing, wrappedProjection } from './projection';
import { EMPTY_INDEX, type ScreenIndex } from './screen-index';
import { framePlaneOf, lookupSketch, outsideKind, type Seen, type SketchLookup } from './sketch-model';
import {
  hitTest,
  type ModelPick,
  type ModelTarget,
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
  nextWorkPlane,
  inPlane,
  planeFrame,
  type SketchPlane,
  shownWorkPlane,
  sketchToWorld,
  sketchToWorldVector,
  type WorkPlane,
  workPlaneAt,
  worldToSketch,
  worldToSketchVector,
} from './space';
import { EMPTY_MEMORY, remember, type SnapMemory, type Touched } from './snap-memory';
import { onPlane, sub, unit, X_DIRECTION } from './planar';
import { createTool } from './tool-registry';
import type { ToolContext, ToolEffect, ToolEvent, ToolInput, ToolInstance } from './tools';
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
 * The kinds of objects the viewer picks while a sketch is open: those of the model, and the base planes, which a 3D
 * sketch shows as the planes of its frame (a planar sketch hides them).
 */
export const SKETCH_PICKABLE: readonly PickKind[] = [...SKETCH_TARGETS.keys(), 'basePlane'];

/**
 * The sketch controller.
 *
 * # Preconditions
 * The mode is `sketch` and the store holds the open sketch.
 */
export function sketchController(dependencies: ControllerDependencies): ModeController {
  const { app, ui, viewer, environment } = dependencies;
  let tool: ToolInstance = createTool(ui.getState().sketchTool);
  let index: ScreenIndex = EMPTY_INDEX;
  let cursor: Snap | null = null;
  let lookup: SketchLookup | null = null;
  /** Whether the tool's last batch is still on its way; the tool waits for its answer before the next events. */
  let inFlight = false;
  /** The events (but pointer moves) that arrived while a batch was on its way, in order. */
  const waiting: ToolEvent[] = [];
  /** The operations the kernel was last asked to preview, as text, or none if it shows no preview of the tool. */
  let previewed: string | null = null;
  /** What the pointer touched while the tool is active. */
  let memory: SnapMemory = EMPTY_MEMORY;
  /** The points the kernel offers to snap to, for the question asked last that it answered. */
  let snapPoints: readonly Revived<SnapPointView>[] = [];
  /** The question the kernel was last asked about them: the revision of the sketch and the anchor. */
  let askedSnapPoints: string | null = null;
  /**
   * The place of the pointer in the flat of a Surface Sketch: where it was last found, on the turn it went to; the
   * origin before that. Wrapped, the pointer goes to the turn nearest it (see `toSketchOf`).
   */
  let place: SketchPosition = [0, 0, 0];
  /** The pointer as it last moved over the view; none after it left. */
  let lastPointer: PointerInput | null = null;
  /** The Faces of the open Surface Sketch read for drawing it wrapped, with the laid Faces they were read from. */
  let wrapping: { readonly laid: Revived<LaidFacesView>; readonly faces: Wrapping } | null = null;
  /** The Faces at the stage of Unwrap or Wrap drawn last, with the stage they were read at. */
  let staged: { readonly stage: Revived<UnwrapStageView>; readonly faces: Wrapping } | null = null;
  /** Unwrap and Wrap over time. */
  const motion = unwrapMotion({ ui, environment, stageAt: (stage) => app.actions.unwrapStage(stage) });

  const unsubscribe = ui.subscribe((state, previous) => {
    if (state.sketchTool !== previous.sketchTool) {
      tool = createTool(state.sketchTool);
      // What a tool picks next is asked anew each time it is chosen.
      ui.setState({ mirrorPicks: null });
      waiting.length = 0;
      cursor = null;
      memory = EMPTY_MEMORY;
      syncPreview();
      syncSnapPoints();
      viewer.requestPaint();
    }
    if (state.mirrorPicks !== previous.mirrorPicks) {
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
      syncSnapPoints();
    }
    if (state.sketch !== previous.sketch || state.selection !== previous.selection || state.hover !== previous.hover) {
      viewer.requestPaint();
    }
  });

  const sketch = (): Revived<SketchView> | null => app.store.getState().sketch;

  /** The view of the model before the sketch the lookup was built with. */
  let lookupBase: ComposedView | null = null;

  /** The lookup of the open sketch, built again only when the sketch or the model before it changed. */
  const lookupOf = (open: Revived<SketchView>): SketchLookup => {
    const base = app.store.getState().views.Base;
    if (lookup?.sketch !== open || lookupBase !== base) {
      lookup = lookupSketch(open, viewObjects(base));
      lookupBase = base;
    }
    return lookup;
  };

  /** The line of sight in the coordinates of the open sketch. */
  const viewOf = (open: Revived<SketchView>): SketchPosition => worldToSketchVector(open.frame, viewer.viewDirection());

  /** The work plane positions of a 3D sketch go on now (see `shownWorkPlane`). */
  const workPlaneOf = (open: Revived<SketchView>): WorkPlane => shownWorkPlane(ui.getState().workPlane, viewOf(open));

  /**
   * Where the work plane of a 3D sketch passes through: the anchor of the tool, else what it holds, else the origin.
   */
  const throughOf = (open: Revived<SketchView>): SketchPosition =>
    tool.anchor() ?? tool.held(lookupOf(open)) ?? [0, 0, 0];

  /** The direction towards the viewer in the coordinates of the open sketch: +z in a planar one, which faces it. */
  const facingOf = (open: Revived<SketchView>): SketchPosition =>
    open.space === 'planar' ? [0, 0, 1] : vec3.scale(viewOf(open), -1);

  /**
   * The plane a free position of a 3D sketch goes on: that of the dimension whose label the tool places (see
   * `dimensionPlane`), else the work plane through the anchor (see `throughOf`).
   */
  const planeOf = (open: Revived<SketchView>): SketchPlane => {
    const placing = tool.labelOf(lookupOf(open));
    return placing === null ? workPlaneAt(workPlaneOf(open), throughOf(open)) : dimensionPlane(placing, facingOf(open));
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
  const toSketchOf = (open: Revived<SketchView>): ToSketch => {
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
    const plane = planeOf(open);
    const frame = planeFrame(open.frame, plane);
    return (at: ScreenPoint) => {
      const local = viewer.pointInFrame(at, frame);
      return local && inPlane(plane, [local[0], local[1]]);
    };
  };

  /** What a pointer in a 3D sketch follows: the axes of its frame through the anchor. */
  const spaceOptionsOf = (open: Revived<SketchView>): SpaceOptions => ({
    axisAt: (at, anchor) => axisNear(at, anchor, (position) => viewer.project(position, open.frame), viewOf(open)),
    onAxis: (at, anchor, axis) => {
      const world = viewer.pointOnLine(
        at,
        sketchToWorld(open.frame, anchor),
        sketchToWorldVector(open.frame, axisVector(axis)),
      );
      return world && worldToSketch(open.frame, world);
    },
  });

  /**
   * The objects of the model under a screen position, where they are seen in the sketch's plane; a base plane as the
   * plane of the frame of a 3D sketch it is.
   */
  const modelPickOf =
    (open: Revived<SketchView>): ModelPick =>
    (at: ScreenPoint) => {
      const hit = viewer.pick(at);
      // On the Debug tab the viewer picks debug shapes as well; a placement of the assembly around is no object of the
      // part.
      if (hit === null || hit.kind === 'origin' || hit.kind === 'debug' || hit.kind === 'placement') {
        return null;
      }
      if (hit.kind === 'basePlane') {
        const name = framePlaneOf(open, hit.plane);
        return name === null ? null : { kind: 'plane', name, position: worldToSketch(open.frame, hit.point) };
      }
      const kind = SKETCH_TARGETS.get(hit.kind);
      if (kind === undefined) {
        return null;
      }
      // In a 3D sketch an object of the model lies where it is; in a plane where it is seen in it, and wrapped where
      // the Faces are seen under it.
      const screen = viewer.project(hit.point);
      const position =
        open.space === 'spatial' ? worldToSketch(open.frame, hit.point) : screen && toSketchOf(open)(screen);
      if (!position) {
        return null;
      }
      return kind === 'curve'
        ? { kind, name: hit.name, position, screen: polylineOnScreen(hit.name) }
        : { kind, name: hit.name, position };
    };

  /**
   * The polylines of an object of the model before the sketch on the screen, one after the other with a break (none)
   * between them; empty if the view has none.
   */
  const polylineOnScreen = (name: NameId): readonly (ScreenPoint | null)[] => {
    const polylines = viewPolylines(app.store.getState().views.Base, name) ?? [];
    const screen: (ScreenPoint | null)[] = [];
    for (const polyline of polylines) {
      if (screen.length > 0) {
        screen.push(null);
      }
      for (let i = 0; i + 2 < polyline.length; i += 3) {
        screen.push(viewer.project([polyline[i] ?? 0, polyline[i + 1] ?? 0, polyline[i + 2] ?? 0]));
      }
    }
    return screen;
  };

  /**
   * What the pointer is over, as something to remember on the turn it is found on: a point, or a line of the sketch or
   * of the model.
   */
  const touched = (hit: SketchHit | null, open: Revived<SketchView>, toSketch: ToSketch): Touched | null => {
    const known = lookupOf(open);
    if (hit?.kind === 'point') {
      const position = known.seenPosition(hit) ?? modelPickPosition(hit.name, toSketch, open);
      return position && { kind: 'point', name: hit.name, turn: hit.turn, position };
    }
    if (hit?.kind !== 'curve') {
      return null;
    }
    if (known.entity(hit.name)?.geometry.type === 'line') {
      // The direction of a line of the sketch is read again when it is used.
      return { kind: 'line', name: hit.name, turn: hit.turn, direction: X_DIRECTION };
    }
    const direction = outsideDirection(hit.name, known, toSketch);
    return direction && { kind: 'line', name: hit.name, turn: hit.turn, direction };
  };

  /** The unit direction of a line outside the sketch in its plane, or none for another object. */
  const outsideDirection = (name: NameId, known: SketchLookup, toSketch: ToSketch) => {
    const outside = known.outside(name);
    if (outside === null || outsideKind(outside) !== 'line') {
      return null;
    }
    const screen = polylineOnScreen(name);
    const [first, last] = [screen[0], screen[screen.length - 1]];
    const start = first && toSketch(first);
    const end = last && toSketch(last);
    return start && end ? unit(sub(onPlane(end), onPlane(start)), X_DIRECTION) : null;
  };

  /** What the sketch does not hold of the curves outside it: their centres from the kernel, their directions as drawn. */
  const outsideCurves = (known: SketchLookup, toSketch: ToSketch): OutsideCurves => ({
    center: (name) => snapPoints.find(({ kind }) => kind.type === 'center' && kind.curve === name)?.position ?? null,
    direction: (name) => outsideDirection(name, known, toSketch),
  });

  /**
   * Where a vertex of the model or a point of an earlier sketch is seen in the plane of the sketch; in a 3D sketch where
   * it lies.
   */
  const modelPickPosition = (name: NameId, toSketch: ToSketch, open: Revived<SketchView>) => {
    if (open.space === 'spatial') {
      const [polyline] = viewPolylines(app.store.getState().views.Base, name) ?? [];
      const [x, y, z] = [polyline?.[0], polyline?.[1], polyline?.[2]];
      return x === undefined || y === undefined || z === undefined ? null : worldToSketch(open.frame, [x, y, z]);
    }
    const [screen] = polylineOnScreen(name);
    return screen ? toSketch(screen) : null;
  };

  /** What the pointer snaps to besides what is drawn, for a pointer event. */
  const snapOptions = (pointer: PointerInput, open: Revived<SketchView>): SnapOptions => {
    const known = lookupOf(open);
    const { originShown, angleRaster, gridSnap } = ui.getState();
    const lineFrom = tool.lineFrom();
    const anchor = tool.anchor();
    const outside = outsideCurves(known, toSketchOf(open));
    const remembered = memory.points.flatMap((point) => {
      const now = known.seenPosition(point) ?? (known.outside(point.name) ? point.position : null);
      return now ? [{ name: point.name, turn: point.turn, position: now }] : [];
    });
    return {
      suppressed: pointer.suppressSnap,
      excluded: tool.excluded(known),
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
      scope: tool.snapScope(),
      toScreen: toScreenOf(open),
      angleRaster,
      // The grid lies in the plane of the sketch, where it is drawn: not on the Faces of a sketch drawn on them.
      grid: gridSnap && drawnOn(open) === null,
    };
  };

  const input = (pointer: PointerInput, open: Revived<SketchView>): ToolInput => {
    const toSketch = toSketchOf(open);
    const model = modelPickOf(open);
    const options = snapOptions(pointer, open);
    return {
      snap:
        open.space === 'spatial'
          ? snapInSpace(pointer.screen, index, toSketch, tool.anchor(), model, options, spaceOptionsOf(open))
          : snap(pointer.screen, index, toSketch, tool.anchor(), model, options),
      position: toSketch(pointer.screen),
      hit: hitTest(pointer.screen, index, toSketch, model),
      screen: pointer.screen,
      toggle: pointer.toggle,
    };
  };

  const context = (open: Revived<SketchView>): ToolContext => ({
    construction: ui.getState().construction,
    text: { ...ui.getState().textDraft, text: translate(ui.getState().locale, 'sketch.newText') },
    selection: app.store.getState().selection,
    polygonSides: ui.getState().polygonSides,
    splineDegree: ui.getState().splineDegree,
    filletRadius: ui.getState().filletRadius,
    chamfer: ui.getState().chamfer,
    bridgeEnds: ui.getState().bridgeEnds,
    mirrorPicks: ui.getState().mirrorPicks,
    lookup: lookupOf(open),
    outside: outsideCurves(lookupOf(open), toSketchOf(open)),
  });

  const apply = (effects: readonly ToolEffect[]) => {
    for (const effect of effects) {
      switch (effect.type) {
        case 'batch':
          sendBatch(effect.ops);
          break;
        case 'drag':
          void app.actions.dragPoint(effect.point, effect.target);
          break;
        case 'dragEntity':
          void app.actions.dragEntity(effect.entity, effect.grab, effect.target);
          break;
        case 'endDrag':
          void app.actions.endDrag();
          break;
        case 'select':
          select(effect.names, effect.toggle);
          break;
        case 'dimension':
          ui.setState({ dimension: { draft: effect.draft, place: effect.place } });
          break;
        case 'measure':
          measure(effect.picks);
          break;
        case 'editText':
          app.actions.select([effect.text]);
          ui.setState({ editedText: effect.text });
          break;
        case 'mirrorPicks':
          ui.setState({ mirrorPicks: effect.picks });
          break;
        case 'exitTool':
          ui.setState({ sketchTool: 'select' });
          break;
      }
    }
    viewer.requestPaint();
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

  /** Asks the kernel for the dimensions a pick allows and tells the tool that asked, if it is still the active one. */
  const measure = (picks: readonly Seen[]) => {
    const asker = tool;
    void app.actions.dimensionCandidates(picks).then((candidates) => {
      if (tool === asker) {
        deliver({ type: 'candidates', picks, candidates: candidates ?? [] });
      }
    });
  };

  /**
   * Has the kernel preview what a click at the pointer would create, or end the preview if nothing. Not while a batch
   * is on its way: it would be previewed on top of itself, and its answer settles the preview. A preview the kernel
   * refuses ends too, or the one before it would stay at a position the pointer has left.
   */
  const syncPreview = () => {
    const open = sketch();
    if (inFlight || !open) {
      return;
    }
    const ops = cursor && tool.draft(cursor, context(open));
    const wanted = ops && JSON.stringify(ops);
    if (wanted === previewed) {
      return;
    }
    previewed = wanted;
    if (!ops) {
      void app.actions.endSketchPreview();
      return;
    }
    void app.actions.previewSketch(ops).then((result) => {
      if (result.kind === 'refused' && previewed === wanted) {
        void app.actions.endSketchPreview();
      }
    });
  };

  /**
   * Asks the kernel for the points to snap to if the question changed: another state of the sketch's history, or another
   * start of a line. A preview or a drag asks nothing: it changes neither. An answer to an older question is dropped.
   */
  const syncSnapPoints = () => {
    const open = sketch();
    if (!open) {
      return;
    }
    const anchor = tool.lineFrom() ? tool.anchor() : null;
    const question = JSON.stringify([open.revision, anchor]);
    if (question === askedSnapPoints) {
      return;
    }
    askedSnapPoints = question;
    void app.actions.snapPoints(anchor).then((points) => {
      if (points && question === askedSnapPoints) {
        snapPoints = points;
        viewer.requestPaint();
      }
    });
  };

  /** Hands an event to the tool now. */
  const deliver = (event: ToolEvent) => {
    const open = sketch();
    if (open) {
      apply(tool.handle(event, context(open)));
      syncPreview();
      syncSnapPoints();
    }
  };

  /** Hands an event to the tool, or keeps it until the batch on its way is answered (moves only update the view). */
  const dispatch = (event: ToolEvent) => {
    if (inFlight && event.type !== 'move') {
      waiting.push(event);
      return;
    }
    deliver(event);
  };

  /** Sends the tool's batch and tells the tool how it went, before the events that waited for it. */
  const sendBatch = (ops: readonly Op[]) => {
    inFlight = true;
    const sender = tool;
    void app.actions.editSketch(ops).then((result) => {
      inFlight = false;
      if (result.kind === 'ok') {
        // The edit replaces the preview in the kernel.
        previewed = null;
      }
      if (tool === sender) {
        deliver(result.kind === 'ok' ? { type: 'applied', created: result.sketch.created } : { type: 'refused' });
      } else {
        syncPreview();
      }
      flush();
    });
  };

  /** Delivers the events that waited, until one of them sends a batch again. */
  const flush = () => {
    if (inFlight) {
      return;
    }
    const next = waiting.shift();
    if (next) {
      deliver(next);
      flush();
    }
  };

  const pointer = (type: 'down' | 'move' | 'up' | 'doubleClick', at: PointerInput) => {
    const open = sketch();
    if (!open) {
      return;
    }
    const toolInput = input(at, open);
    lastPointer = at;
    if (toolInput.position) {
      place = toolInput.position;
    }
    if (type === 'move') {
      cursor = toolInput.snap;
      ui.setState({ cursor: toolInput.position });
      const hit = toolInput.hit;
      app.actions.setHover(hit === null ? null : hit.kind === 'label' ? hit.constraint : hit.name);
      memory = remember(memory, touched(hit, open, toSketchOf(open)));
    }
    dispatch({ type, input: toolInput });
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
      ui.setState({ cursor: null });
      app.actions.setHover(null);
      syncPreview();
      viewer.requestPaint();
    },
    wheel: () => false,
    keyDown(key: KeyInput) {
      if (key.key === 'Escape') {
        dispatch({ type: 'escape' });
        return true;
      }
      if (key.key === 'Enter') {
        dispatch({ type: 'enter' });
        return true;
      }
      const open = sketch();
      if (key.key === 'Tab' && open?.space === 'spatial') {
        // The plane after the one positions go on now, which may stand in for one seen edge-on.
        ui.setState({ workPlane: nextWorkPlane(workPlaneOf(open)) });
        viewer.requestPaint();
        return true;
      }
      return false;
    },
    paint(overlay: OverlayContext) {
      const open = sketch();
      if (!open) {
        index = EMPTY_INDEX;
        return;
      }
      const state = app.store.getState();
      const drawn = drawnOn(open);
      // Wrapped, the Faces move under a pointer that rests while the camera moves: it is taken again where it is, on
      // the turn nearest where it was, as if it had moved there, once this frame is drawn.
      const resting = lastPointer;
      const now = wrappedOf(open) && resting && toSketchOf(open)(resting.screen);
      if (resting && now && (now[0] !== place[0] || now[1] !== place[1])) {
        queueMicrotask(() => {
          if (lastPointer === resting) {
            pointer('move', resting);
          }
        });
      }
      index = paintSketch(overlay, {
        sketch: open,
        frame: open.frame,
        selection: new Set(state.selection),
        hover: state.hover,
        preview: tool.preview(cursor),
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
    },
    dispose() {
      motion.dispose();
      unsubscribe();
      unsubscribeSketch();
      // A value being typed belongs to the sketch, and so does the flat it is drawn in.
      ui.setState({ cursor: null, dimension: null, unwrapped: null });
    },
  };
}
