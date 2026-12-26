// How the handles of the open Freeform page work and what they show: settings of the hand, not of the feature. They stay
// from page to page while the application runs, so that the next face is shaped as the last one was; the picked control
// points and the edge whose joint the page shows end with the page.
import type { NameId } from '@purrametric/protocol';

import type { PickedPoints } from '../modes/freeform-net';
import type { MoveSettings } from './freeform';

/** The settings of the handles of the Freeform page. */
export interface FreeformTools extends MoveSettings {
  /** The control points picked, or none. */
  readonly picked: PickedPoints | null;
  /** The edge whose joint the page shows in full, or none. */
  readonly edge: NameId | null;
  /** Whether the nets show in the 3D view; hidden, they take no input. */
  readonly net: boolean;
  /** Whether needles show how far each place of a face went. */
  readonly needles: boolean;
  /** How far the lightest net may lie from the face, in mm. */
  readonly tolerance: number;
  /** Whether the page opened a Freeform that shaped the picked faces already, in place of a new one. */
  readonly reopened: boolean;
}

/** The tolerance of the lightest net at the start, in mm: a hundredth, what panels of a class A surface may differ by. */
const DEFAULT_TOLERANCE = 0.01;

/** The settings at the start: the surface's own axes, so that a drag pushes along the normal, and no falloff. */
export const DEFAULT_FREEFORM_TOOLS: FreeformTools = {
  picked: null,
  edge: null,
  frame: 'surface',
  falloff: 0,
  net: true,
  needles: false,
  tolerance: DEFAULT_TOLERANCE,
  reopened: false,
};

/** What of the settings ends with a page. */
export const PAGE_FREEFORM_TOOLS: Pick<FreeformTools, 'picked' | 'edge' | 'reopened'> = {
  picked: null,
  edge: null,
  reopened: false,
};
