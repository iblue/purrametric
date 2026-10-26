// The controller of the open sketch: it turns pointer and key events into events of the active tool (snapped and
// hit-tested against the sketch as drawn), carries out the tool's effects through the store, and draws the sketch
// with the tool's preview on the overlay.
import type { NameId, Revived, SketchView } from '@purrametric/protocol';
import type { OverlayContext, ScreenPoint } from '@purrametric/viewer/api';

import { frameForViewer } from '../../viewer-values';
import type { ControllerDependencies, KeyInput, ModeController, PointerInput } from '../controller';
import { PRIMARY_BUTTON } from '../controller';
import { paintSketch } from './painter';
import { EMPTY_INDEX, type ScreenIndex } from './screen-index';
import { lookupSketch, type SketchLookup } from './sketch-model';
import { hitTest, type Snap, snap, type ToSketch } from './snap';
import { createTool } from './tool-registry';
import type { ToolContext, ToolEffect, ToolEvent, ToolInput, ToolInstance } from './tools';

/**
 * The sketch controller.
 *
 * # Preconditions
 * The mode is `sketch` and the store holds the open sketch.
 */
export function sketchController(dependencies: ControllerDependencies): ModeController {
  const { app, ui, viewer, labels } = dependencies;
  let tool: ToolInstance = createTool(ui.getState().sketchTool);
  let index: ScreenIndex = EMPTY_INDEX;
  let cursor: Snap | null = null;
  let lookup: SketchLookup | null = null;

  const unsubscribe = ui.subscribe((state, previous) => {
    if (state.sketchTool !== previous.sketchTool) {
      tool = createTool(state.sketchTool);
      cursor = null;
      viewer.requestRender();
    }
  });
  const unsubscribeSketch = app.store.subscribe((state, previous) => {
    if (state.sketch !== previous.sketch || state.selection !== previous.selection || state.hover !== previous.hover) {
      viewer.requestRender();
    }
  });

  const sketch = (): Revived<SketchView> | null => app.store.getState().sketch;

  /** The lookup of the open sketch, built again only when the sketch changed. */
  const lookupOf = (open: Revived<SketchView>): SketchLookup => {
    if (lookup?.sketch !== open) {
      lookup = lookupSketch(open);
    }
    return lookup;
  };

  const toSketchOf = (open: Revived<SketchView>): ToSketch => {
    const frame = frameForViewer(open.frame);
    return (at: ScreenPoint) => viewer.pointInFrame(at, frame);
  };

  const input = (pointer: PointerInput, open: Revived<SketchView>): ToolInput => {
    const toSketch = toSketchOf(open);
    return {
      snap: snap(pointer.screen, index, toSketch, tool.anchor()),
      position: toSketch(pointer.screen),
      hit: hitTest(pointer.screen, index, toSketch),
      screen: pointer.screen,
      toggle: pointer.toggle,
    };
  };

  const context = (open: Revived<SketchView>): ToolContext => ({
    ticket: () => app.actions.ticket(),
    construction: ui.getState().construction,
    lookup: lookupOf(open),
  });

  const apply = (effects: readonly ToolEffect[]) => {
    for (const effect of effects) {
      switch (effect.type) {
        case 'actions':
          void app.actions.applySketchActions(effect.actions);
          break;
        case 'drag':
          void app.actions.dragPoint(effect.point, effect.target);
          break;
        case 'select':
          select(effect.names, effect.toggle);
          break;
        case 'dimension':
          ui.setState({ dimension: { draft: effect.draft, at: effect.at, replaces: effect.replaces } });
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

  const send = (event: ToolEvent) => {
    const open = sketch();
    if (open) {
      apply(tool.handle(event, context(open)));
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
    apply(tool.handle({ type, input: toolInput }, context(open)));
  };

  return {
    pickable: () => [],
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
      viewer.requestRender();
    },
    keyDown(key: KeyInput) {
      if (key.key === 'Escape') {
        send({ type: 'escape' });
        return true;
      }
      if (key.key === 'Enter') {
        send({ type: 'enter' });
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
        frame: frameForViewer(open.frame),
        selection: new Set(state.selection),
        hover: state.hover,
        preview: tool.preview(cursor),
        labels: labels(),
      });
    },
    dispose() {
      unsubscribe();
      unsubscribeSketch();
      ui.setState({ cursor: null });
    },
  };
}
