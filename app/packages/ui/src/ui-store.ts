// The state of the UI itself, apart from the application's: the language, the open tabs, the sizes of the panels, the
// sketcher's tool, the active selection field of a page, menus and editors. Nothing here is sent to the kernel.
import type { BasePlane } from '@purrametric/protocol';
import type { Held } from '@purrametric/store';
import type { CameraState, DebugHit, PickHit, ScreenPoint, Viewer } from '@purrametric/viewer/api';
import { createStore, type StoreApi } from 'zustand/vanilla';

import { type Locale, preferredLocale } from './i18n/i18n';
import type { DimensionDraft, ValuePlace } from './modes/sketch/dimensions';
import type { SketchToolId } from './modes/sketch/tools';

/** The tabs of the command toolbar; `debug` only where a debugger of the kernel is available. */
export type CommandTab = 'features' | 'sketch' | 'evaluate' | 'debug';

/** A dimension being typed: what it applies to, and where its editor shows. */
export interface DimensionEditing {
  readonly draft: DimensionDraft;
  readonly place: ValuePlace;
}

/**
 * An open context menu: the commands it offers at a position of the page, and the object of the 3D view it was opened
 * on, which its commands act on (e.g. the plane a new sketch is placed on), or none.
 */
export interface ContextMenu {
  readonly at: ScreenPoint;
  readonly commands: readonly string[];
  readonly target: PickHit | null;
}

/** A shape of a drawn debug value under the pointer, and where the pointer is, in CSS pixels of the viewport. */
export interface DebugHover {
  readonly hit: DebugHit;
  readonly at: ScreenPoint;
}

/** What the left column shows on the Debug tab: the debugger, or the part tests. */
export type DebugColumn = 'debugger' | 'tests';

/** The state of the UI. */
export interface UiState {
  readonly locale: Locale;
  readonly commandTab: CommandTab;
  /** The sketcher's tool. */
  readonly sketchTool: SketchToolId;
  /** Whether the drawing tools create construction geometry. */
  readonly construction: boolean;
  /** The selection field of the open page that receives picks, or none. */
  readonly activeField: string | null;
  /** Whether the base planes are shown where a sketch can be placed. */
  readonly basePlanesShown: boolean;
  /** Whether the origin is shown: that of the world in the model, that of the open sketch in the sketcher. */
  readonly originShown: boolean;
  /** Whether the request log is open. */
  readonly logOpen: boolean;
  /** Whether the Debug tab hides the model, so that the drawn variables are seen without the part. */
  readonly debugModelHidden: boolean;
  /** What the left column shows on the Debug tab. */
  readonly debugColumn: DebugColumn;
  /** Whether the left column shows the X-Ray on the Evaluate tab. */
  readonly xrayOpen: boolean;
  /** The pointer in the open sketch's coordinates, for the status bar. */
  readonly cursor: readonly [number, number, number] | null;
  readonly menu: ContextMenu | null;
  readonly dimension: DimensionEditing | null;
  /** The 3D view once the viewport created it, or none. */
  readonly viewer: Viewer | null;
  /** Set when the browser cannot run the 3D view (no WebGL 2). */
  readonly viewerUnavailable: boolean;
  /** The width of the left column and the height of the source panel, as the user dragged them. */
  readonly panels: PanelSizes;
  /** The base plane under the pointer, in the view or the tree; base planes are values, not named objects. */
  readonly hoverPlane: BasePlane | null;
  /** The shape of a drawn debug value under the pointer, while the Debug tab is open. */
  readonly debugHover: DebugHover | null;
  /**
   * What the start brings back of the view before the reload (see `view-memory`), until it is back: the camera, which
   * the 3D view takes when it is created, and whether a sketch opens again, whose opening then keeps the camera.
   */
  readonly restoring: Restoring | null;
}

/** Where the user was before a reload of the page, as `view-memory` keeps it. */
export interface ViewMemory {
  /** Where the camera looked from, or none without a 3D view. */
  readonly camera: CameraState | null;
  readonly basePlanesShown: boolean;
  readonly originShown: boolean;
  readonly commandTab: CommandTab;
  readonly debugColumn: DebugColumn;
  readonly xrayOpen: boolean;
  /** The selection field of the open page that took picks, or none. */
  readonly activeField: string | null;
  /** What the application held by name: the open sketch or page with its draft, and the selection. */
  readonly held: Held | null;
}

/** What the start brings back of the view before a reload. */
export interface Restoring {
  readonly camera: CameraState | null;
  /** Whether the sketch that was open opens again: its opening keeps the camera instead of turning to the sketch. */
  readonly sketch: boolean;
}

/** The key under which the chosen language is stored. */
export const LOCALE_KEY = 'purrametric.locale';

/** Where the UI keeps preferences across reloads, e.g. `localStorage`. */
export interface Preferences {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

/**
 * Sizes of panels the user can drag, in CSS pixels; none where the user has not dragged it, so that the style's default
 * applies.
 */
export interface PanelSizes {
  readonly leftWidth: number | null;
  readonly sourceHeight: number | null;
}

/** The keys under which the sizes of the panels are stored, by panel. */
export const PANEL_KEYS: Readonly<Record<keyof PanelSizes, string>> = {
  leftWidth: 'purrametric.leftWidth',
  sourceHeight: 'purrametric.sourceHeight',
};

/**
 * The stored sizes of the panels; a size not stored, or stored as anything but a positive number, is none.
 *
 * # Preconditions
 * None; a storage that throws (e.g. disabled) counts as empty.
 */
export function initialPanelSizes(preferences: Preferences | null): PanelSizes {
  const stored = (key: string): number | null => {
    let text: string | null = null;
    try {
      text = preferences?.getItem(key) ?? null;
    } catch {
      text = null;
    }
    const size = Number(text ?? Number.NaN);
    return Number.isFinite(size) && size > 0 ? size : null;
  };
  return { leftWidth: stored(PANEL_KEYS.leftWidth), sourceHeight: stored(PANEL_KEYS.sourceHeight) };
}

/**
 * Keeps the size of a panel, in the state and across reloads.
 *
 * # Preconditions
 * `size` is positive.
 */
export function resizePanel(
  ui: StoreApi<UiState>,
  preferences: Preferences | null,
  panel: keyof PanelSizes,
  size: number,
): void {
  ui.setState({ panels: { ...ui.getState().panels, [panel]: size } });
  try {
    preferences?.setItem(PANEL_KEYS[panel], String(size));
  } catch {
    // A disabled storage keeps the size for this page only.
  }
}

/**
 * The stored language, or the one the browser prefers.
 *
 * # Preconditions
 * None; a storage that throws (e.g. disabled) counts as empty.
 */
export function initialLocale(preferences: Preferences | null, languages: readonly string[]): Locale {
  let stored: string | null = null;
  try {
    stored = preferences?.getItem(LOCALE_KEY) ?? null;
  } catch {
    stored = null;
  }
  return stored === 'de' || stored === 'en' ? stored : preferredLocale(languages);
}

/** The sizes of panels nobody dragged: the style's defaults. */
export const DEFAULT_PANELS: PanelSizes = { leftWidth: null, sourceHeight: null };

/**
 * Creates the UI's state, with the view before a reload if one was `recalled`.
 *
 * # Preconditions
 * None.
 */
export function createUiStore(
  locale: Locale,
  panels: PanelSizes = DEFAULT_PANELS,
  recalled: ViewMemory | null = null,
): StoreApi<UiState> {
  return createStore<UiState>()(() => ({
    locale,
    commandTab: recalled?.commandTab ?? 'features',
    sketchTool: 'select',
    construction: false,
    activeField: null,
    basePlanesShown: recalled?.basePlanesShown ?? true,
    originShown: recalled?.originShown ?? true,
    logOpen: false,
    debugModelHidden: false,
    debugColumn: recalled?.debugColumn ?? 'debugger',
    xrayOpen: recalled?.xrayOpen ?? false,
    cursor: null,
    menu: null,
    dimension: null,
    viewer: null,
    viewerUnavailable: false,
    panels,
    hoverPlane: null,
    debugHover: null,
    restoring: recalled === null ? null : { camera: recalled.camera, sketch: recalled.held?.mode.kind === 'sketch' },
  }));
}
