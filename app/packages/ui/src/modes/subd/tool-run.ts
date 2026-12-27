// Running a tool of the SubD mode: what it builds for the selection and the values now, choosing it, applying it, ending
// it, and keeping its preview in step with its values. The store holds the state of the tool; this decides what the
// kernel is asked.
import type { Revived, SubdOp } from '@purrametric/protocol';
import {
  type App,
  type AppState,
  basePlanesOf,
  type HeldCage,
  type SubdSelection,
  type SubdState,
  vertexKeysOf,
} from '@purrametric/store';

import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../../ui-store';
import { valuesOfSettings } from './handle-settings';
import { firstFieldId, leaveFields, valuesFromSelection } from './tool-fields';
import { activeTool, toolById } from './tool-registry';
import {
  type BuildContext,
  defaultValues,
  isSelective,
  meetsNeed,
  type Point,
  runsAtOnce,
  selectedElements,
  type SubdTool,
} from './tool';
import { TRANSFORM_TOOL } from './tools-shape';

/** The keys of the distinct vertices of the selected elements, as the cage has them. */
export function verticesOfSelection(cage: HeldCage, selection: SubdSelection): ReadonlySet<number> {
  const keys = new Set<number>();
  for (const element of selection.values()) {
    for (const key of vertexKeysOf(cage, element)) {
      keys.add(key);
    }
  }
  return keys;
}

/**
 * The centre of the selection: the mean of the positions of the distinct vertices of the selected elements, as the cage
 * the UI holds has them; none for a selection without vertices. It places the manipulator and is the pivot of a turn or
 * a scaling; where the vertices lie is the kernel's, this only averages what it sent.
 *
 * # Cost
 * O(selected elements · their vertices).
 */
export function centreOf(cage: HeldCage, selection: SubdSelection): Point | null {
  const keys = verticesOfSelection(cage, selection);
  let [x, y, z] = [0, 0, 0];
  for (const key of keys) {
    const vertex = cage.vertices.get(key);
    if (vertex !== undefined) {
      x += vertex.position[0];
      y += vertex.position[1];
      z += vertex.position[2];
    }
  }
  return keys.size === 0 ? null : [x / keys.size, y / keys.size, z / keys.size];
}

/** What the tools of the open cage build with: the base planes, and the centre of the selection. */
export function buildContextOf(state: Pick<AppState, 'connection'>, open: SubdState): BuildContext {
  return { basePlanes: basePlanesOf(state.connection), pivot: centreOf(open.held.cage, open.selection) };
}

/**
 * The operations the chosen tool builds for the selection and the values now; none without a tool or while what it
 * needs is not selected or its values do not build.
 */
export function chosenOps(state: Pick<AppState, 'connection'>, open: SubdState): readonly Revived<SubdOp>[] | null {
  const chosen = activeTool(open);
  if (chosen === null) {
    return null;
  }
  const selected = selectedElements(open.selection.values());
  if (!meetsNeed(chosen.tool.needs, selected)) {
    return null;
  }
  const ops = chosen.tool.build(selected, chosen.state.values, buildContextOf(state, open));
  return ops !== null && ops.length > 0 ? ops : null;
}

/** Whether the tool can be chosen now: with the selection it needs, or, outside the mode, if it adds a component. */
export function toolEnabled(state: AppState, tool: SubdTool): boolean {
  if (state.connection.status !== 'ready') {
    return false;
  }
  if (state.subd === null) {
    return state.mode.kind === 'model' && tool.creates;
  }
  return meetsNeed(tool.needs, selectedElements(state.subd.selection.values()));
}

/**
 * Chooses a tool: with its default values and armed; a tool without parameters runs at once on the selection. Outside the
 * mode a tool that creates inserts the feature, opens its cage, and then starts with the objects of the model that were
 * selected (see `valuesFromSelection`). A tool with fields that take objects of the model starts with the first of them
 * active.
 *
 * # Preconditions
 * The tool is enabled (see `toolEnabled`).
 */
export async function startTool(app: App, ui: StoreApi<UiState>, tool: SubdTool): Promise<void> {
  const before = app.store.getState();
  // The new feature takes the place of the selection, so what is selected is read before it is there.
  const begun = before.subd === null ? valuesFromSelection(tool, before) : defaultValues(tool);
  if (before.subd === null && !(await app.actions.createSubd())) {
    return;
  }
  // Transform goes on with the space and the softness of the handle.
  const values =
    tool.id === TRANSFORM_TOOL.id ? { ...begun, ...valuesOfSettings(ui.getState().handleSettings) } : begun;
  app.actions.setSubdTool({ id: tool.id, values, selective: isSelective(tool) });
  // A tool that takes objects of the model starts with its first field active: the first click in the view fills it.
  ui.setState({ activeField: firstFieldId(tool, values) });
  if (runsAtOnce(tool)) {
    await applyTool(app);
    app.actions.setSubdTool(null);
  }
}

/**
 * Applies the chosen tool: the operations it builds are one step of the history of the cage. The tool stays chosen, with
 * the values it has, and shows nothing more until a value or the selection changes.
 */
export async function applyTool(app: App): Promise<void> {
  const state = app.store.getState();
  const open = state.subd;
  const ops = open === null ? null : chosenOps(state, open);
  if (open !== null && ops !== null) {
    const result = await app.actions.editSubd(ops);
    // What a tool made that adds a component to the cage is made: the next click selects, the manipulator is there.
    if (result.kind === 'ok' && open.tool !== null && toolById(open.tool.id).creates) {
      app.actions.setSubdTool(null);
    }
  }
}

/**
 * Finishes the cage with what it shows: the operations of a chosen tool whose preview is shown are applied first, as OK on
 * the page of a feature applies its draft, so that a box clicked and finished is a box. A refused tool leaves the mode
 * open with the refusal shown.
 */
export async function finishWithTool(app: App): Promise<void> {
  const state = app.store.getState();
  const open = state.subd;
  const chosen = open === null ? null : activeTool(open);
  const shown = open !== null && chosen !== null && chosen.tool.preview && chosen.state.armed;
  if (shown && chosenOps(state, open) !== null) {
    const result = await app.actions.editSubd(chosenOps(state, open) ?? []);
    if (result.kind !== 'ok') {
      return;
    }
    app.actions.setSubdTool(null);
  }
  await app.actions.finishSubd();
}

/** Ends the chosen tool and shows the cage as its history has it. */
export async function endTool(app: App, ui: StoreApi<UiState>): Promise<void> {
  const open = app.store.getState().subd;
  app.actions.setSubdTool(null);
  leaveFields(ui);
  if (open?.previewing === true) {
    await app.actions.endSubdPreview();
  }
}

/**
 * Keeps the preview of the chosen tool in step with its values and the selection: the kernel is asked to show what the
 * tool would make while the tool is armed and builds operations, and to drop the preview when it stops. Only a change of
 * the operations asks again.
 *
 * Returns what stops it.
 */
export function followPreview(app: App): () => void {
  /** The operations the kernel was last asked to show, as text, or none if it shows no preview of the tool. */
  let asked: string | null = null;
  const sync = () => {
    const state = app.store.getState();
    const open = state.subd;
    const chosen = open === null ? null : activeTool(open);
    const ops =
      open === null || chosen === null || !chosen.tool.preview || !chosen.state.armed ? null : chosenOps(state, open);
    const wanted = ops === null ? null : JSON.stringify(ops);
    if (wanted === asked) {
      return;
    }
    const before = asked;
    asked = wanted;
    if (ops !== null) {
      void app.actions.previewSubd(ops);
    } else if (open !== null && (before !== null || open.previewing)) {
      // A closed cage took its preview with it: only an open one is asked to drop it.
      void app.actions.endSubdPreview();
    }
  };
  let last: SubdState | null = app.store.getState().subd;
  const stop = app.store.subscribe((state) => {
    const open = state.subd;
    // The cage the answer to a preview changes is not asked about again: only the tool, its values, and the selection.
    if (open !== last && (open?.tool !== last?.tool || open?.selection !== last?.selection)) {
      sync();
    }
    last = open;
  });
  sync();
  return stop;
}
