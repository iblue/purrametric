// What the page keeps of itself across a reload (an edit of code that is no component, a new build of the kernel, F5),
// per browser tab: where the camera looks from, what the view shows, the tabs, and what the application held by name
// (the open sketch or the page of a feature with its draft, the selection). The part comes back from the autosave;
// this brings back where the user was in it. Kept when the page is left, recalled once when it starts. The names come
// back with the numbers of the new session (see `Held` of the store).
import type { App, AppState, Held } from '@purrametric/store';
import { PROTOCOL_VERSION } from '@purrametric/protocol';
import type { CameraState } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import { isEvaluateTool, type Preferences, type Restoring, type UiState, type ViewMemory } from './ui-store';

/** The key under which the view is kept. */
export const VIEW_MEMORY_KEY = 'purrametric.view';

/** The view as kept: with the version of the protocol, whose wire form the names and the draft have. */
interface KeptView {
  readonly protocol: number;
  readonly view: ViewMemory;
}

/** Whether a value is a list of `n` finite numbers. */
function isNumbers(value: unknown, n: number): value is number[] {
  return Array.isArray(value) && value.length === n && value.every((x) => typeof x === 'number' && Number.isFinite(x));
}

/** Whether a value is a camera state as `ViewMemory` keeps it. */
function isCamera(value: unknown): value is CameraState {
  return (
    typeof value === 'object' &&
    value !== null &&
    'orientation' in value &&
    'target' in value &&
    'height' in value &&
    isNumbers(value.orientation, 4) &&
    isNumbers(value.target, 3) &&
    typeof value.height === 'number'
  );
}

/**
 * Whether a value is what the application held, as far as its frame goes. Its draft and its nodes are in the wire form
 * of the protocol of the same version (see `recallView`); the kernel refuses nodes that are no names.
 */
function isHeld(value: unknown): value is Held {
  return (
    typeof value === 'object' &&
    value !== null &&
    'mode' in value &&
    'selection' in value &&
    'nodes' in value &&
    typeof value.mode === 'object' &&
    value.mode !== null &&
    'kind' in value.mode &&
    (value.mode.kind === 'model' ||
      value.mode.kind === 'sketch' ||
      value.mode.kind === 'subd' ||
      value.mode.kind === 'editFeature') &&
    Array.isArray(value.selection) &&
    Array.isArray(value.nodes)
  );
}

/**
 * The view kept for this tab, or none if nothing was kept, what was kept is no view, or it was kept by another
 * version of the protocol (its names and draft could not be read).
 *
 * # Preconditions
 * None; a storage that throws (e.g. disabled) counts as empty.
 */
export function recallView(storage: Preferences | null): ViewMemory | null {
  let parsed: unknown;
  try {
    parsed = JSON.parse(storage?.read(VIEW_MEMORY_KEY) ?? 'null');
  } catch {
    return null;
  }
  if (
    typeof parsed !== 'object' ||
    parsed === null ||
    !('protocol' in parsed && 'view' in parsed) ||
    parsed.protocol !== PROTOCOL_VERSION ||
    typeof parsed.view !== 'object' ||
    parsed.view === null
  ) {
    return null;
  }
  const view = parsed.view;
  if (
    !('camera' in view && 'basePlanesShown' in view && 'originShown' in view && 'displayStyle' in view) ||
    !(
      'commandTab' in view &&
      'featureTab' in view &&
      'debugColumn' in view &&
      'evaluateTool' in view &&
      'activeField' in view &&
      'held' in view
    )
  ) {
    return null;
  }
  const {
    camera,
    basePlanesShown,
    originShown,
    displayStyle,
    commandTab,
    featureTab,
    debugColumn,
    evaluateTool,
    activeField,
    held,
  } = view;
  const valid =
    (camera === null || isCamera(camera)) &&
    typeof basePlanesShown === 'boolean' &&
    typeof originShown === 'boolean' &&
    (displayStyle === 'shadedWithEdges' ||
      displayStyle === 'shadedWithEdgesAndTriangles' ||
      displayStyle === 'shaded' ||
      displayStyle === 'wireframe') &&
    (commandTab === 'features' ||
      commandTab === 'surfaces' ||
      commandTab === 'subd' ||
      commandTab === 'sketch' ||
      commandTab === 'evaluate' ||
      commandTab === 'assembly' ||
      commandTab === 'debug') &&
    (featureTab === 'features' || featureTab === 'surfaces') &&
    (debugColumn === 'debugger' || debugColumn === 'tests') &&
    (evaluateTool === null || isEvaluateTool(evaluateTool)) &&
    (activeField === null || typeof activeField === 'string') &&
    (held === null || isHeld(held));
  return valid
    ? {
        camera,
        basePlanesShown,
        originShown,
        displayStyle,
        commandTab,
        featureTab,
        debugColumn,
        evaluateTool,
        activeField,
        held,
      }
    : null;
}

/** Where the user is now. */
export function currentView(ui: UiState, app: App): ViewMemory {
  return {
    camera: ui.viewer?.camera() ?? null,
    basePlanesShown: ui.basePlanesShown,
    originShown: ui.originShown,
    displayStyle: ui.displayStyle,
    commandTab: ui.commandTab,
    featureTab: ui.featureTab,
    debugColumn: ui.debugColumn,
    evaluateTool: ui.evaluateTool,
    activeField: ui.activeField,
    held: app.actions.held(),
  };
}

/**
 * Keeps the view for this tab; a storage that refuses it keeps nothing, and the next start begins with the default
 * view.
 *
 * # Preconditions
 * None.
 */
export function keepView(storage: Preferences | null, view: ViewMemory): void {
  const kept: KeptView = { protocol: PROTOCOL_VERSION, view };
  storage?.write(VIEW_MEMORY_KEY, JSON.stringify(kept));
}

/**
 * Brings back what the application held before the reload, once the part is back, and the active field of a page
 * that opens again. A sketch that does not open again (the part changed) leaves the camera to turn as usual later.
 *
 * # Preconditions
 * The application has started (its part is back).
 */
export async function restoreView(app: App, ui: StoreApi<UiState>, recalled: ViewMemory | null): Promise<void> {
  if (recalled?.held) {
    await app.actions.restore(recalled.held);
    if (app.store.getState().mode.kind === 'editFeature') {
      ui.setState({ activeField: recalled.activeField });
    }
  }
  forgetSketch(ui);
  forgetTabbed(ui);
}

/**
 * True, once, when a sketch opens as the sketch restored after a reload: then the camera stays where it was instead of
 * turning to the sketch's plane. Clears it from what is restored.
 */
export function restoredSketchOpened(app: AppState, ui: StoreApi<UiState>): boolean {
  if (ui.getState().restoring?.sketch !== true || app.mode.kind !== 'sketch') {
    return false;
  }
  forgetSketch(ui);
  return true;
}

/** Takes the camera of what is restored as consumed: the 3D view took it. */
export function forgetCamera(ui: StoreApi<UiState>): void {
  ui.setState(({ restoring }) => ({ restoring: settled(restoring && { ...restoring, camera: null }) }));
}

/** Takes the sketch of what is restored as done. */
function forgetSketch(ui: StoreApi<UiState>): void {
  ui.setState(({ restoring }) => ({ restoring: settled(restoring && { ...restoring, sketch: false }) }));
}

/** Takes the mode with a tab of its own that was open as done: it opened again, or did not. */
function forgetTabbed(ui: StoreApi<UiState>): void {
  ui.setState(({ restoring }) => ({ restoring: settled(restoring && { ...restoring, tabbed: false }) }));
}

/** What is still to restore, or none once everything is back. */
function settled(restoring: Restoring | null): Restoring | null {
  return restoring === null || (restoring.camera === null && !restoring.sketch && !restoring.tabbed) ? null : restoring;
}
