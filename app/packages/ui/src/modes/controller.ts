// The controller of a mode: pointer and key events of the 3D view go to the controller of the active mode, which
// decides what they mean (selecting in the model, picking into a page's field, drawing in a sketch).
import type { App } from '@purrametric/store';
import type { OverlayContext, PickHit, PickKind, ScreenPoint, Vec3, Viewer } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { UiEnvironment } from '../commands/command';
import type { WheelTurn } from '../features/stepping';
import type { UiState } from '../ui-store';

/** The left mouse button, the one that selects and draws. */
export const PRIMARY_BUTTON = 0;

/** A pointer event on the 3D view. */
export interface PointerInput {
  readonly screen: ScreenPoint;
  readonly button: number;
  /** Whether a modifier that extends the selection is held (Ctrl, Shift or Cmd). */
  readonly toggle: boolean;
  /** Whether snapping is suppressed (Ctrl or Cmd held), in a mode that snaps. */
  readonly suppressSnap: boolean;
  /** Whether the pointer reaches for what lies behind the nearest object under it (Alt held), where that means something. */
  readonly behind: boolean;
  /** Whether a drag of a handle follows the pointer a tenth of its way (Shift held), see `followFine`. */
  readonly fine: boolean;
}

/** A turn of the wheel over the 3D view. */
export interface WheelInput extends WheelTurn {
  readonly screen: ScreenPoint;
}

/** A key pressed while the 3D view or the page has the focus (not a text field). */
export interface KeyInput {
  readonly key: string;
}

/** The controller of a mode. */
export interface ModeController {
  /** What the 3D view lets the user pick in this mode. */
  pickable(): readonly PickKind[];
  pointerDown(input: PointerInput): void;
  pointerMove(input: PointerInput): void;
  pointerUp(input: PointerInput): void;
  doubleClick(input: PointerInput): void;
  pointerLeave(): void;
  /** Handles a turn of the wheel; returns whether it did, so that the view does not zoom meanwhile. */
  wheel(input: WheelInput): boolean;
  /** Handles a key; returns whether it did. */
  keyDown(input: KeyInput): boolean;
  /**
   * A key that `keyDown` handled was released, or the page lost the keyboard while it was held; left out by a mode in
   * which no key means something while it is held.
   */
  keyUp?(input: KeyInput): void;
  /** Draws the mode's overlay, or nothing. */
  paint(overlay: OverlayContext): void;
  /**
   * The points up to which the overlay draws something of the document, in world coordinates, which a fit of the camera
   * shows with the model (see `Viewer.addOverlay`); left out by a mode whose overlay draws only marks.
   */
  reach?(): readonly Vec3[];
  /** Releases subscriptions. */
  dispose(): void;
}

/** What a controller works with. */
export interface ControllerDependencies {
  readonly app: App;
  readonly ui: StoreApi<UiState>;
  readonly viewer: Viewer;
  /** The page around the view: its frames time what moves over several of them. */
  readonly environment: UiEnvironment;
}

/**
 * The name of a hit for hover and selection, or none for a base plane, the origin or a debug shape, which have no
 * names, and for a placement of an assembly, whose face is named in its definition, not in the part.
 */
export function hitName(hit: PickHit | null): number | null {
  return hit && hit.kind !== 'basePlane' && hit.kind !== 'origin' && hit.kind !== 'debug' && hit.kind !== 'placement'
    ? hit.name
    : null;
}
