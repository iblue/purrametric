// The controller of the open sketch: it turns pointer and key events into events of the active tool (snapped and
// hit-tested against the sketch as drawn and the model before it), carries out the tool's effects through the store,
// and draws the sketch with the tool's preview on the overlay.
import type { ComposedView, NameId, Revived, SketchView } from '@purrametric/protocol';
import { type Op, viewObjects } from '@purrametric/store';
import type { OverlayContext, PickKind, ScreenPoint } from '@purrametric/viewer/api';

import type { ControllerDependencies, KeyInput, ModeController, PointerInput } from '../controller';
import { PRIMARY_BUTTON } from '../controller';
import { sketchLabels } from './labels';
import { paintSketch } from './painter';
import { EMPTY_INDEX, type ScreenIndex } from './screen-index';
import { lookupSketch, type SketchLookup } from './sketch-model';
import { hitTest, type ModelPick, type Snap, snap, type ToSketch } from './snap';
import { createTool } from './tool-registry';
import type { ToolContext, ToolEffect, ToolEvent, ToolInput, ToolInstance } from './tools';

/**
 * What the view of the model before the sketch offers to the sketch: its vertices, edges and the curves of earlier
 * sketches to snap to, dimension and constrain to, and its faces to select (e.g. to convert them).
 */
export const SKETCH_PICKABLE: readonly PickKind[] = ['vertex', 'edge', 'sketchCurve', 'face'];

/**
 * The sketch controller.
 *
 * # Preconditions
 * The mode is `sketch` and the store holds the open sketch.
 */
export function sketchController(dependencies: ControllerDependencies): ModeController {
  const { app, ui, viewer } = dependencies;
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

  const unsubscribe = ui.subscribe((state, previous) => {
    if (state.sketchTool !== previous.sketchTool) {
      tool = createTool(state.sketchTool);
      waiting.length = 0;
      cursor = null;
      syncPreview();
      viewer.requestRender();
    }
  });
  const unsubscribeSketch = app.store.subscribe((state, previous) => {
    if (state.sketch !== previous.sketch || state.selection !== previous.selection || state.hover !== previous.hover) {
      viewer.requestRender();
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

  const toSketchOf =
    (open: Revived<SketchView>): ToSketch =>
    (at: ScreenPoint) =>
      viewer.pointInFrame(at, open.frame);

  /** The objects of the model under a screen position, where they are seen in the sketch's plane. */
  const modelPickOf =
    (open: Revived<SketchView>): ModelPick =>
    (at: ScreenPoint) => {
      const hit = viewer.pick(at);
      if (
        hit === null ||
        hit.kind === 'basePlane' ||
        hit.kind === 'origin' ||
        hit.kind === 'debug' ||
        hit.kind === 'region'
      ) {
        return null;
      }
      const screen = viewer.project(hit.point);
      const position = screen && viewer.pointInFrame(screen, open.frame);
      if (!position) {
        return null;
      }
      const kind = hit.kind === 'vertex' ? 'point' : hit.kind === 'face' ? 'face' : 'curve';
      return { kind, name: hit.name, position };
    };

  const input = (pointer: PointerInput, open: Revived<SketchView>): ToolInput => {
    const toSketch = toSketchOf(open);
    const model = modelPickOf(open);
    return {
      snap: snap(pointer.screen, index, toSketch, tool.anchor(), model),
      position: toSketch(pointer.screen),
      hit: hitTest(pointer.screen, index, toSketch, model),
      screen: pointer.screen,
      toggle: pointer.toggle,
    };
  };

  const context = (open: Revived<SketchView>): ToolContext => ({
    construction: ui.getState().construction,
    lookup: lookupOf(open),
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
        case 'exitTool':
          ui.setState({ sketchTool: 'select' });
          break;
      }
    }
    viewer.requestRender();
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
  const measure = (picks: readonly NameId[]) => {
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

  /** Hands an event to the tool now. */
  const deliver = (event: ToolEvent) => {
    const open = sketch();
    if (open) {
      apply(tool.handle(event, context(open)));
      syncPreview();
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
    if (type === 'move') {
      cursor = toolInput.snap;
      ui.setState({ cursor: toolInput.position });
      const hit = toolInput.hit;
      app.actions.setHover(hit === null ? null : hit.kind === 'label' ? hit.constraint : hit.name);
    }
    dispatch({ type, input: toolInput });
  };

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
      cursor = null;
      ui.setState({ cursor: null });
      app.actions.setHover(null);
      syncPreview();
      viewer.requestRender();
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
      return false;
    },
    paint(overlay: OverlayContext) {
      const open = sketch();
      if (!open) {
        index = EMPTY_INDEX;
        return;
      }
      const state = app.store.getState();
      index = paintSketch(overlay, {
        sketch: open,
        frame: open.frame,
        selection: new Set(state.selection),
        hover: state.hover,
        preview: tool.preview(cursor),
        labels: sketchLabels(ui.getState().locale),
        originShown: ui.getState().originShown,
      });
    },
    dispose() {
      unsubscribe();
      unsubscribeSketch();
      // A value being typed belongs to the sketch.
      ui.setState({ cursor: null, dimension: null });
    },
  };
}
