// The state of the UI itself, apart from the application's: the language, the open tabs, the sizes of the panels, the
// sketcher's tool, the active selection field of a page, menus, editors and dialogs. Nothing here is sent to the
// kernel.
import type {
  BasePlane,
  NameId,
  OccurrenceReferenceView,
  RequestError,
  Revived,
  UnwrapStageView,
  XrayView,
} from '@purrametric/protocol';
import type { StrainQuantity } from '@purrametric/viewer/api';
import type { Held, SafeStorage } from '@purrametric/store';
import type {
  CameraState,
  DebugHit,
  DisplayStyle,
  Motion,
  ScreenPoint,
  StandardView,
  Theme,
  Viewer,
} from '@purrametric/viewer/api';
import { createStore, type StoreApi } from 'zustand/vanilla';

import {
  NO_RECENT_COMMANDS,
  parseRecentCommands,
  RECENT_COMMANDS_KEY,
  type RecentCommands,
} from './commands/recent-commands';
import { DEFAULT_STL_SETTINGS, parseStlSettings, STL_SETTINGS_KEY, type StlSettings } from './commands/stl-export';
import { wireValue } from './features/expression';
import {
  DEFAULT_EVALUATE_SETTINGS,
  EVALUATE_SETTINGS_KEY,
  type EvaluateSettings,
  parseEvaluateSettings,
} from './evaluate/settings';
import type { Placing } from './assembly/shown';
import { type Locale, LOCALES, preferredLocale } from './i18n/i18n';
import type { PickedObject } from './features/feature-module';
import type { ThemeChoice } from './theme';
import { DEFAULT_FREEFORM_TOOLS, type FreeformTools } from './features/freeform-tools';
import type { HandleValue } from './modes/handle-value';
import { type ChamferOptions, DEFAULT_CHAMFER } from './modes/sketch/chamfer-tool';
import type { DimensionDraft, ValuePlace } from './modes/sketch/dimensions';
import type { MirrorPicks } from './modes/sketch/mirror-tool';
import type { PatternDraft } from './modes/sketch/pattern-draft';
import type { WorkPlane } from './modes/sketch/space';
import {
  DEFAULT_HANDLE_SETTINGS,
  HANDLE_SETTINGS_KEY,
  type HandleSettings,
  parseHandleSettings,
} from './modes/subd/handle-settings';
import {
  type BridgeEndOptions,
  DEFAULT_BRIDGE_END,
  DEFAULT_FILLET_RADIUS,
  DEFAULT_POLYGON_SIDES,
  DEFAULT_SPLINE_DEGREE,
  DEFAULT_TEXT_FONT,
  DEFAULT_TEXT_HEIGHT,
  type SketchToolId,
  type TextDraft,
} from './modes/sketch/tools';

/**
 * The tabs of the command toolbar; `debug` only where a debugger of the kernel is available. `assembly` is the tab of an
 * assembly that is the model; the others are those of a part, alone or edited in context.
 */
export type CommandTab = 'features' | 'surfaces' | 'subd' | 'sketch' | 'evaluate' | 'assembly' | 'debug';

/**
 * The tabs whose commands start features: Features, where a new feature builds solids, and Surfaces, where it builds
 * sheets.
 */
export type FeatureTab = 'features' | 'surfaces';

/** Whether a tab is one whose commands start features. */
export function isFeatureTab(tab: CommandTab): tab is FeatureTab {
  return tab === 'features' || tab === 'surfaces';
}

/**
 * The change of the UI's state that brings the tab `tab` forward: a tab of features is also the one the user works
 * on from then on (see `UiState.featureTab`).
 *
 * # Preconditions
 * None.
 */
export function withCommandTab(
  tab: CommandTab,
): Pick<UiState, 'commandTab'> | Pick<UiState, 'commandTab' | 'featureTab'> {
  return isFeatureTab(tab) ? { commandTab: tab, featureTab: tab } : { commandTab: tab };
}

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
  /** The object of the model the menu was opened on, for the commands that act on it, or none. */
  readonly target: PickedObject | null;
  /**
   * The face of another occurrence of the assembly around a part edited in context that the menu was opened on, for the
   * commands that take it into the part, or none.
   */
  readonly occurrence: Revived<OccurrenceReferenceView> | null;
}

/** A shape of a drawn debug value under the pointer, and where the pointer is, in CSS pixels of the viewport. */
export interface DebugHover {
  readonly hit: DebugHit;
  readonly at: ScreenPoint;
}

/**
 * What an open page asks the user to confirm before it can be applied: a question about its parameters as they are
 * (see `UiState.pageConfirmation`).
 */
export interface PageConfirmation {
  /**
   * What the question is about, e.g. the source of a copy and whether it is linked: the page asks again when the
   * parameters it depends on change, and a confirmation of another question does not count.
   */
  readonly key: string;
  /** Whether the user confirmed it. */
  readonly confirmed: boolean;
}

/**
 * Whether the open page lets itself be applied as far as its question is concerned: it asks none, or the user
 * confirmed it.
 *
 * # Preconditions
 * None.
 */
export function pageConfirmed(state: Pick<UiState, 'pageConfirmation'>): boolean {
  return state.pageConfirmation?.confirmed ?? true;
}

/**
 * A sketch on the clipboard of the application, by its name in the part it was copied in: it belongs to that part
 * while the part's number (`AppState.partNumber`) stays the one it was copied at.
 */
export interface ClipboardSketch {
  readonly sketch: NameId;
  /** The number of the part it was copied in. */
  readonly part: number;
}

/** The view selector while the 3D view shows it. */
export interface ViewSelectorState {
  /**
   * The view of the selector's face under the pointer and where the pointer is, in CSS pixels of the viewport, for the
   * tag that names the view; none while the pointer is beside the faces.
   */
  readonly hover: { readonly view: StandardView; readonly at: ScreenPoint } | null;
}

/** The view selector as it is first shown: the pointer on none of its faces yet. */
export const VIEW_SELECTOR_SHOWN: ViewSelectorState = { hover: null };

/** What follows once an unnamed part has its name: it is stored, downloaded, or exported as STEP or as STL. */
export type NamingPurpose = 'store' | 'download' | 'exportStep' | 'exportStl';

/**
 * A dialog about the part as the user's document, which takes the keys while it is open: the library of stored parts
 * to open one from, the name an unnamed part gets before it is stored, downloaded or exported, the variables of the
 * part (the equations), or the choices of an export as STL.
 */
export type PartDialog =
  | { readonly kind: 'library' }
  | { readonly kind: 'equations' }
  | {
      readonly kind: 'naming';
      /** What follows once the part has its name. */
      readonly purpose: NamingPurpose;
      /** The name the dialog offers to begin with. */
      readonly suggestion: string;
    }
  | { readonly kind: 'exportStl' }
  /** The bill of materials of the assembly. */
  | { readonly kind: 'bom' };

/** What the left column shows on the Debug tab: the debugger, or the part tests. */
export type DebugColumn = 'debugger' | 'tests';

/** The state of the UI. */
/**
 * An open Surface Sketch that is not at rest on its Faces: Unwrap moves its Faces into the flat, then fades in the turns
 * beside the main one; Wrap fades them out, then moves the Faces back onto the model.
 */
export interface Unwrapped {
  /** Where the camera looked from while the sketch was wrapped: Wrap turns it back there. */
  readonly camera: CameraState;
  /** What the view shows of the Faces now. */
  readonly shown: UnwrapShown;
  /**
   * What the strain tint shows on the Faces in the flat (see `StrainQuantity`), or none: no tint, as Unwrap starts.
   * The tint is shown only while the Faces are at rest in the flat.
   */
  readonly strain: StrainQuantity | null;
}

/** What the view shows of the Faces of a Surface Sketch that is not at rest on them (see `Unwrapped`). */
export type UnwrapShown =
  /**
   * Moving between the Faces and the flat toward `toward`: at the stage the kernel gave last, or before the first at
   * the end it set out from.
   */
  | {
      readonly kind: 'moving';
      readonly toward: 'flat' | 'faces';
      readonly stage: Revived<UnwrapStageView> | null;
    }
  /**
   * In the flat, the turns beside the main one and the copies drawn on them shown by the share `shadows` (from 0 to 1),
   * fading in after Unwrap or out before Wrap, or at rest (none), with the shadows shown whole.
   */
  | { readonly kind: 'flat'; readonly shadows: number; readonly fading: 'in' | 'out' | null };

/** The share by which the turns beside the main one are shown: 1 but while they fade in or out (see `UnwrapShown`). */
export function shadowsShown(unwrapped: Unwrapped | null): number {
  return unwrapped?.shown.kind === 'flat' ? unwrapped.shown.shadows : 1;
}

export interface UiState {
  readonly locale: Locale;
  readonly commandTab: CommandTab;
  /**
   * The tab of features the user chose last: what a new feature builds by default (solids on Features, sheets on
   * Surfaces), also while another tab is in front, and where the command toolbar returns when a sketch closes.
   */
  readonly featureTab: FeatureTab;
  /** The sketcher's tool. */
  readonly sketchTool: SketchToolId;
  /**
   * Has an act done in its turn after everything the user did in the open sketch before it: at once, or, while clicks and
   * keys wait for the kernel, after them. An act within an act belongs to it and is done at once. None outside a sketch;
   * an act that waits when the sketch closes is done then. See `inTurn`.
   */
  readonly sketchTurn: ((act: () => void) => void) | null;
  /**
   * Gives the active tool of the open sketch a key as if it was pressed in the 3D view, after the clicks made so far:
   * what OK and Cancel on the page of a tool do. None outside a sketch.
   */
  readonly sketchKey: ((key: 'enter' | 'escape') => void) | null;
  /**
   * Takes back the last click the active tool of the open sketch holds and has sent nothing for, e.g. a point of a
   * spline that is still drawn: what an undo does then. None while the tool holds no such click, and outside a sketch.
   */
  readonly sketchBack: (() => void) | null;
  /** Why the kernel refused what the active tool of the sketcher would do, whose preview is not shown then, or none. */
  readonly sketchRefused: Revived<RequestError> | null;
  /** Whether the drawing tools create construction geometry. */
  readonly construction: boolean;
  /** The font and the height of the text the text tool places. */
  readonly textDraft: Omit<TextDraft, 'text'>;
  /** The text of the open sketch whose string the user types now, or none. */
  readonly editedText: NameId | null;
  /** The number of sides of the polygon the polygon tool draws. */
  readonly polygonSides: number;
  /** The degree the tool of the spline by control points draws with. */
  readonly splineDegree: number;
  /** The radius of the fillet tool, in mm. */
  readonly filletRadius: number;
  /** How the chamfer tool of the sketcher measures. */
  readonly chamfer: ChamferOptions;
  /** The options of the first and the second end of the bridge tool. */
  readonly bridgeEnds: readonly [BridgeEndOptions, BridgeEndOptions];
  /**
   * What the clicks of the mirror tool pick: as the tool begins, by what is selected then, and as the user or its page
   * chose since (see `mirrorPicks` of the tool).
   */
  readonly mirrorPicks: MirrorPicks;
  /**
   * The pattern of the sketch the tool of the patterns is chosen for, to change it (see `openingPattern`); none for a
   * new one.
   */
  readonly editedPattern: NameId | null;
  /**
   * The pattern the tool of the patterns holds, from when it begins until it is left or the next tool begins: clicks
   * and keys that wait for the kernel still reach it after another tool was chosen. Its page shows as long as
   * `patternOnPage` finds it. None with any other tool.
   */
  readonly sketchPattern: PatternDraft | null;
  /** The work plane new positions of a 3D sketch go on, unless it is seen edge-on; Tab steps through them. */
  readonly workPlane: WorkPlane;
  /**
   * How the open Surface Sketch is drawn: wrapped on its Faces in the model (none), or unwrapped or on its way there
   * or back (see `Unwrapped`). A Surface Sketch opens wrapped.
   */
  readonly unwrapped: Unwrapped | null;
  /** Whether the open sketch shows its grid. */
  readonly gridShown: boolean;
  /** Whether a free position in a sketch snaps to the grid. */
  readonly gridSnap: boolean;
  /** Whether a line from an anchor in a sketch snaps to the angle raster. */
  readonly angleRaster: boolean;
  /** Whether the open sketch shows the curvature combs of its splines. */
  readonly sketchComb: boolean;
  /** The selection field of the open page that receives picks, or none. */
  readonly activeField: string | null;
  /**
   * The objects the open page offers to pick, which the 3D view outlines while its field is active (e.g. the Faces a
   * Surface Sketch can take next); none outside such a page.
   */
  readonly offered: readonly NameId[];
  /**
   * Whether the page of a loft shows all its connectors, not only those of its connections (and the first without
   * any).
   */
  readonly allConnectors: boolean;
  /**
   * What the open page asks the user to confirm before it can be applied (e.g. what a copy of a sketch does not keep of
   * its source), or none if it asks nothing; OK waits for the confirmation. The page sets it while it is open.
   */
  readonly pageConfirmation: PageConfirmation | null;
  /**
   * The number fields on the page (or in the open dialog) that show an entry they do not take, each by an id of its
   * own: what applies the page waits until there is none (see `entriesTaken`), since the page still holds the number
   * from before the entry. A field enters itself while it is so.
   */
  readonly untakenEntries: ReadonlySet<string>;
  /** The sketch Copy put on the clipboard of the application, or none; Paste makes a copy of it. */
  readonly clipboard: ClipboardSketch | null;
  /**
   * Whether the base planes are shown always; otherwise only where they are needed (see `shownBasePlanes`). Not until
   * asked.
   */
  readonly basePlanesShown: boolean;
  /** Whether the origin is shown: that of the world in the model, that of the open sketch in the sketcher. */
  readonly originShown: boolean;
  /** How the 3D view draws the model's faces and edges. */
  readonly displayStyle: DisplayStyle;
  /**
   * How what moves on its own (the camera to a new view, Unwrap and Wrap of a Surface Sketch) reaches its end: over time,
   * or at once, as the user's system asks for (see `UiEnvironment.motion`).
   */
  readonly motion: Motion;
  /** The theme as the user chose it; the one shown follows from it and from `systemTheme` (see `shownTheme`). */
  readonly themeChoice: ThemeChoice;
  /** The theme the user's system asks for (see `UiEnvironment.systemTheme`), shown while the choice is the system's. */
  readonly systemTheme: Theme;
  /** Whether the request log is open. */
  readonly logOpen: boolean;
  /** Whether the dialog with the versions of the application, its kernel and their protocol is open. */
  readonly versionOpen: boolean;
  /** Whether the Debug tab hides the model, so that the drawn variables are seen without the part. */
  readonly debugModelHidden: boolean;
  /** What the left column shows on the Debug tab. */
  readonly debugColumn: DebugColumn;
  /** The tool the left column shows on the Evaluate tab, or none: one at a time. */
  readonly evaluateTool: EvaluateTool | null;
  /**
   * The faces the open tool of the Evaluate tab looks at, which show as they are while the rest of the model fades
   * (the two bodies of the pair Interference Detection shows); none while it looks at the whole model.
   */
  readonly evaluateFocus: readonly NameId[] | null;
  /** The density the mass properties are computed with, in g/mm³, as the user set it. */
  readonly massDensity: number;
  /** The settings of the Evaluate tools, kept across reloads (see `keepEvaluateSettings`). */
  readonly evaluateSettings: EvaluateSettings;
  /** The choices of the dialog of the export as STL, kept across reloads (see `keepStlSettings`). */
  readonly stlSettings: StlSettings;
  /** The settings of the handle on the selection of a cage, kept across reloads (see `keepHandleSettings`). */
  readonly handleSettings: HandleSettings;
  /**
   * The analysis that colours the faces, or none: one at a time. It stays on when its tool closes, until the user
   * switches it off, and also shows while a feature's page is open.
   */
  readonly faceAnalysis: FaceAnalysisKind | 'structural' | null;
  /** A structural plot belongs to one optimization in one document. */
  readonly structuralPlot: {
    readonly document: number;
    readonly feature: NameId;
    readonly quantity: 'stress' | 'displacement';
  } | null;
  /** Which section of a feature page its tree entry opens. */
  readonly featureSection: string | null;
  /**
   * The section view as the user set it last, or none before it was first opened; it is kept while the section is
   * hidden, so that it comes back where it was.
   */
  readonly section: SectionState | null;
  /** Whether the section cuts the model: it stays on when its tool closes, until the user switches it off. */
  readonly sectionShown: boolean;
  /**
   * Where the pointer is on the 3D view, in CSS pixels, while the curvature map is on (for the curvature under it);
   * none otherwise or while the pointer is off the view.
   */
  readonly pointerAt: ScreenPoint | null;
  /**
   * The position in the open sketch's coordinates that a click at the pointer takes, for the status bar: the one it snaps
   * to where the active tool places something, else that of the pointer.
   */
  readonly cursor: readonly [number, number, number] | null;
  readonly menu: ContextMenu | null;
  /** Whether the search of commands is open: its field takes the focus. */
  readonly commandSearch: boolean;
  /**
   * The command last run from the menu of each panel of the command toolbar, per tab (see `shownCommands`), kept across
   * reloads (see `keepRecentCommands`).
   */
  readonly recentCommands: RecentCommands;
  /** The open dialog about the part as a document, or none. */
  readonly partDialog: PartDialog | null;
  /**
   * The component on its way into the assembly while the page Insert Component follows the pointer with it, or none
   * while the pointer is on nothing it can be placed on.
   */
  readonly placing: Placing | null;
  /** The view selector while the 3D view shows it, or none; never restored across a reload. */
  readonly viewSelector: ViewSelectorState | null;
  readonly dimension: DimensionEditing | null;
  /** How the handles of the open Freeform page work, and what is picked of its nets (see `freeformNetsController`). */
  readonly freeform: FreeformTools;
  /** The value of the handle dragged last in the 3D view, which the user can type (see `showHandleValue`), or none. */
  readonly handleValue: HandleValue | null;
  /** The 3D view once the viewport created it, or none. */
  readonly viewer: Viewer | null;
  /** Set when the browser cannot run the 3D view (no WebGL 2). */
  readonly viewerUnavailable: boolean;
  /** The width of the left column and the height of the source panel, as the user dragged them. */
  readonly panels: PanelSizes;
  /** The base plane under the pointer, in the view or the tree; base planes are values, not named objects. */
  readonly hoverPlane: BasePlane | null;
  /**
   * The control point of the open Edit Curve page or of the X-Ray under the pointer: by its mark in the 3D view (its
   * knob or the manipulator at it), or by the rows of the panel that stand for it; control points are indices of the
   * report, not named objects.
   */
  readonly hoverControlPoint: number | null;
  /** What the open X-Ray shows of an object, in its panel and in the 3D view, or none. */
  readonly xray: Revived<XrayView> | null;
  /**
   * The control point the user picked in the X-Ray, in the list or in the 3D view, by its index.
   *
   * Invariant: none without a net in `xray`, otherwise one of its points; established by `showXray`.
   */
  readonly pickedControlPoint: number | null;
  /** The shape of a drawn debug value under the pointer, while the Debug tab is open. */
  readonly debugHover: DebugHover | null;
  /**
   * What the start brings back of the view before the reload (see `view-memory`), until it is back: the camera, which
   * the 3D view takes when it is created, and whether a sketch opens again, whose opening then keeps the camera.
   */
  readonly restoring: Restoring | null;
}

/** A tool of the Evaluate tab that takes the left column while it is open. */
export type EvaluateTool =
  | 'measure'
  | 'massProperties'
  | 'interference'
  | 'section'
  | 'zebra'
  | 'contours'
  | 'sides'
  | 'draftAnalysis'
  | 'curvature'
  | 'comb'
  | 'continuity'
  | 'appearance'
  | 'xray';

/** The tools of the Evaluate tab. */
export const EVALUATE_TOOLS: readonly EvaluateTool[] = [
  'measure',
  'massProperties',
  'interference',
  'section',
  'zebra',
  'contours',
  'sides',
  'draftAnalysis',
  'curvature',
  'comb',
  'continuity',
  'appearance',
  'xray',
];

/**
 * The tool of the Evaluate tab whose panel takes the left column, or none: the chosen tool while the Evaluate tab is in
 * front.
 */
export function shownEvaluateTool(state: Pick<UiState, 'commandTab' | 'evaluateTool'>): EvaluateTool | null {
  return state.commandTab === 'evaluate' ? state.evaluateTool : null;
}

/** Whether a value, e.g. one read back from storage, names a tool of the Evaluate tab. */
export function isEvaluateTool(value: unknown): value is EvaluateTool {
  return EVALUATE_TOOLS.some((tool) => tool === value);
}

/** The analyses that colour the faces, one at a time, each named as its tool of the Evaluate tab. */
export type FaceAnalysisKind = 'zebra' | 'contours' | 'sides' | 'draftAnalysis' | 'curvature';

/**
 * The section view: the model cut by a base plane moved along its normal; the side the normal points to is cut away,
 * or the other side if `reversed`.
 */
export interface SectionState {
  readonly plane: BasePlane;
  /** The distance of the cut from the base plane along its normal, in millimetres. */
  readonly offset: number;
  readonly reversed: boolean;
}

/**
 * The density the mass properties start with, in g/mm³: that of water, so that the mass in grams is the volume in
 * cubic centimetres until the user sets the density of the material.
 */
export const DEFAULT_DENSITY = wireValue('density', 1);

/** Where the user was before a reload of the page, as `view-memory` keeps it. */
export interface ViewMemory {
  /** Where the camera looked from, or none without a 3D view. */
  readonly camera: CameraState | null;
  readonly basePlanesShown: boolean;
  readonly originShown: boolean;
  readonly displayStyle: DisplayStyle;
  readonly commandTab: CommandTab;
  readonly featureTab: FeatureTab;
  readonly debugColumn: DebugColumn;
  readonly evaluateTool: EvaluateTool | null;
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
  /**
   * Whether a mode with a tab of its own (a sketch, a cage) opens again: its opening keeps the tab that was in front.
   */
  readonly tabbed: boolean;
}

/** The key under which the chosen language is stored. */
export const LOCALE_KEY = 'purrametric.locale';

/** Where the UI keeps preferences across reloads, e.g. `localStorage` made safe; it never throws. */
export type Preferences = SafeStorage;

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
 * None.
 */
export function initialPanelSizes(preferences: Preferences | null): PanelSizes {
  const stored = (key: string): number | null => {
    const size = Number(preferences?.read(key) ?? Number.NaN);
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
  // A storage that refuses it keeps the size for this page only.
  preferences?.write(PANEL_KEYS[panel], String(size));
}

/**
 * The stored language, or the one the browser prefers if none of ours is stored.
 *
 * # Preconditions
 * None.
 */
export function initialLocale(preferences: Preferences | null, languages: readonly string[]): Locale {
  const stored = preferences?.read(LOCALE_KEY) ?? null;
  return LOCALES.find((locale) => locale === stored) ?? preferredLocale(languages);
}

/**
 * The stored settings of the Evaluate tools; every setting not stored, or stored invalid, is its default.
 *
 * # Preconditions
 * None.
 */
export function initialEvaluateSettings(preferences: Preferences | null): EvaluateSettings {
  return parseEvaluateSettings(preferences?.read(EVALUATE_SETTINGS_KEY) ?? null);
}

/**
 * Keeps the settings of the Evaluate tools across reloads whenever they change, until the returned function is
 * called.
 *
 * # Preconditions
 * None.
 */
export function keepEvaluateSettings(ui: StoreApi<UiState>, preferences: Preferences | null): () => void {
  return keepPreference(ui, preferences, EVALUATE_SETTINGS_KEY, (state) => state.evaluateSettings);
}

/**
 * Stores what `read` finds in the state under `key` whenever it changes, until the returned function is called. A storage
 * that refuses it keeps it for this page only.
 */
function keepPreference(
  ui: StoreApi<UiState>,
  preferences: Preferences | null,
  key: string,
  read: (state: UiState) => unknown,
): () => void {
  return ui.subscribe((state, previous) => {
    if (read(state) !== read(previous)) {
      preferences?.write(key, JSON.stringify(read(state)));
    }
  });
}

/**
 * Changes the settings of one Evaluate tool.
 *
 * # Preconditions
 * The changed values are valid for their settings (see `parseEvaluateSettings`).
 */
export function changeEvaluateSettings<K extends keyof EvaluateSettings>(
  ui: StoreApi<UiState>,
  tool: K,
  change: Partial<EvaluateSettings[K]>,
): void {
  const settings = ui.getState().evaluateSettings;
  ui.setState({ evaluateSettings: { ...settings, [tool]: { ...settings[tool], ...change } } });
}

/** The numbers of control points of the net of `xray`, to be compared; none without a net. */
function netSize(xray: Revived<XrayView>): string | null {
  return xray.net?.counts.join('×') ?? null;
}

/**
 * Shows `xray` in the X-Ray, or nothing. A picked control point stays while the net is of the same object with the same
 * numbers of points, e.g. when the mesh is switched on or a feature moved the points; otherwise it is let go.
 *
 * # Preconditions
 * None.
 */
export function showXray(ui: StoreApi<UiState>, xray: Revived<XrayView> | null): void {
  const { xray: before, pickedControlPoint } = ui.getState();
  const same = before !== null && before.object === xray?.object && netSize(before) === netSize(xray);
  ui.setState({ xray, hoverControlPoint: null, pickedControlPoint: same ? pickedControlPoint : null });
}

/**
 * The stored choices of the dialog of the export as STL; every choice not stored, or stored invalid, is its default.
 *
 * # Preconditions
 * None.
 */
export function initialStlSettings(preferences: Preferences | null): StlSettings {
  return parseStlSettings(preferences?.read(STL_SETTINGS_KEY) ?? null);
}

/**
 * Keeps the choices of the dialog of the export as STL across reloads whenever they change, until the returned function
 * is called.
 *
 * # Preconditions
 * None.
 */
export function keepStlSettings(ui: StoreApi<UiState>, preferences: Preferences | null): () => void {
  return keepPreference(ui, preferences, STL_SETTINGS_KEY, (state) => state.stlSettings);
}

/**
 * The stored settings of the handle on the selection of a cage; every setting not stored, or stored invalid, is its
 * default.
 *
 * # Preconditions
 * None.
 */
export function initialHandleSettings(preferences: Preferences | null): HandleSettings {
  return parseHandleSettings(preferences?.read(HANDLE_SETTINGS_KEY) ?? null);
}

/**
 * Keeps the settings of the handle on the selection of a cage across reloads whenever they change, until the returned
 * function is called.
 *
 * # Preconditions
 * None.
 */
export function keepHandleSettings(ui: StoreApi<UiState>, preferences: Preferences | null): () => void {
  return keepPreference(ui, preferences, HANDLE_SETTINGS_KEY, (state) => state.handleSettings);
}

/**
 * The stored recent commands of the panels; none for what is not stored or stored invalid.
 *
 * # Preconditions
 * None.
 */
export function initialRecentCommands(preferences: Preferences | null): RecentCommands {
  return parseRecentCommands(preferences?.read(RECENT_COMMANDS_KEY) ?? null);
}

/**
 * Keeps the recent commands of the panels across reloads whenever they change, until the returned function is called.
 *
 * # Preconditions
 * None.
 */
export function keepRecentCommands(ui: StoreApi<UiState>, preferences: Preferences | null): () => void {
  return keepPreference(ui, preferences, RECENT_COMMANDS_KEY, (state) => state.recentCommands);
}

/** The sizes of panels nobody dragged: the style's defaults. */
export const DEFAULT_PANELS: PanelSizes = { leftWidth: null, sourceHeight: null };

/** What the UI's state starts with besides the language: what the page kept, and what the user's system asks for. */
export interface UiStart extends Pick<
  UiState,
  | 'panels'
  | 'evaluateSettings'
  | 'recentCommands'
  | 'stlSettings'
  | 'handleSettings'
  | 'motion'
  | 'themeChoice'
  | 'systemTheme'
> {
  /** The view before a reload, or none. */
  readonly recalled: ViewMemory | null;
}

/** The start of a page that kept nothing, on a system that asks for nothing. */
const DEFAULT_START: UiStart = {
  panels: DEFAULT_PANELS,
  recalled: null,
  evaluateSettings: DEFAULT_EVALUATE_SETTINGS,
  recentCommands: NO_RECENT_COMMANDS,
  stlSettings: DEFAULT_STL_SETTINGS,
  handleSettings: DEFAULT_HANDLE_SETTINGS,
  motion: 'full',
  themeChoice: 'system',
  systemTheme: 'light',
};

/**
 * Creates the UI's state in the language `locale`, from what `start` gives; what it leaves out is that of a page that
 * kept nothing, on a system that asks for nothing.
 *
 * # Preconditions
 * None.
 */
export function createUiStore(locale: Locale, start: Partial<UiStart> = {}): StoreApi<UiState> {
  const {
    panels,
    recalled,
    evaluateSettings,
    recentCommands,
    stlSettings,
    handleSettings,
    motion,
    themeChoice,
    systemTheme,
  } = { ...DEFAULT_START, ...start };
  return createStore<UiState>()(() => ({
    locale,
    commandTab: recalled?.commandTab ?? 'features',
    featureTab: recalled?.featureTab ?? 'features',
    sketchTool: 'select',
    sketchTurn: null,
    sketchKey: null,
    sketchBack: null,
    sketchRefused: null,
    construction: false,
    textDraft: { font: DEFAULT_TEXT_FONT, height: DEFAULT_TEXT_HEIGHT },
    editedText: null,
    polygonSides: DEFAULT_POLYGON_SIDES,
    splineDegree: DEFAULT_SPLINE_DEGREE,
    filletRadius: DEFAULT_FILLET_RADIUS,
    chamfer: DEFAULT_CHAMFER,
    bridgeEnds: [DEFAULT_BRIDGE_END, DEFAULT_BRIDGE_END],
    mirrorPicks: 'sources',
    editedPattern: null,
    sketchPattern: null,
    workPlane: 'xy',
    unwrapped: null,
    gridShown: false,
    gridSnap: false,
    angleRaster: false,
    sketchComb: false,
    activeField: null,
    offered: [],
    allConnectors: false,
    pageConfirmation: null,
    untakenEntries: new Set(),
    clipboard: null,
    basePlanesShown: recalled?.basePlanesShown ?? false,
    originShown: recalled?.originShown ?? true,
    displayStyle: recalled?.displayStyle ?? 'shadedWithEdges',
    motion,
    themeChoice,
    systemTheme,
    logOpen: false,
    versionOpen: false,
    debugModelHidden: false,
    debugColumn: recalled?.debugColumn ?? 'debugger',
    evaluateTool: recalled?.evaluateTool ?? null,
    evaluateFocus: null,
    massDensity: DEFAULT_DENSITY,
    evaluateSettings,
    stlSettings,
    handleSettings,
    faceAnalysis: null,
    structuralPlot: null,
    featureSection: null,
    section: null,
    sectionShown: false,
    pointerAt: null,
    cursor: null,
    menu: null,
    commandSearch: false,
    recentCommands,
    partDialog: null,
    placing: null,
    viewSelector: null,
    dimension: null,
    freeform: DEFAULT_FREEFORM_TOOLS,
    handleValue: null,
    viewer: null,
    viewerUnavailable: false,
    panels,
    hoverPlane: null,
    hoverControlPoint: null,
    xray: null,
    pickedControlPoint: null,
    debugHover: null,
    restoring:
      recalled === null
        ? null
        : {
            camera: recalled.camera,
            sketch: recalled.held?.mode.kind === 'sketch',
            tabbed: recalled.held?.mode.kind === 'sketch' || recalled.held?.mode.kind === 'subd',
          },
  }));
}
