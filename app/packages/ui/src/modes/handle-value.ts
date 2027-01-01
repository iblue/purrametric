// The value of a drag of a handle in the 3D view, as a number the user can type: how far the drag moved, turned or
// scaled. A mode shows it while it drags and leaves it standing after the release; a number typed for it takes the
// place of what the drag reached. This holds what the field needs and where it stands; the field itself is
// `HandleValueField`, which the viewport shows for whatever stands here. It knows no mode: what a number typed does is
// the function the mode gives.
import type { Vec3 } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { ExpressionUnit, ValueRange } from '../features/expression';
import type { MessageKey } from '../i18n/i18n';
import type { UiState } from '../ui-store';

/** A value of a handle the user can type. */
export interface HandleValue {
  /** What the value is, e.g. the length moved: the name of the field. */
  readonly label: MessageKey;
  readonly unit: ExpressionUnit;
  /** What the drag reached, on the wire (millimetres, radians, a factor). */
  readonly value: number;
  /** The values the field takes. */
  readonly range: ValueRange;
  /** Where the handle stands, in world coordinates: the field stays beside it when the camera moves. */
  readonly at: Vec3;
  /**
   * Puts `value`, on the wire and in `range`, in the place of what the drag reached. None while the drag lasts: the
   * field then only shows the value.
   */
  readonly apply: ((value: number) => void) | null;
}

/**
 * Shows the value of a handle in the view, in place of the one shown.
 *
 * # Preconditions
 * None.
 */
export function showHandleValue(ui: StoreApi<UiState>, value: HandleValue): void {
  ui.setState({ handleValue: value });
}

/**
 * Takes the value of a handle away; nothing without one.
 *
 * # Preconditions
 * None.
 */
export function hideHandleValue(ui: StoreApi<UiState>): void {
  if (ui.getState().handleValue !== null) {
    ui.setState({ handleValue: null });
  }
}
