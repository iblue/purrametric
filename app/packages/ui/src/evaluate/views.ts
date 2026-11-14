// Which state of the part the kernel evaluates for what the 3D view shows. The kernel evaluates the main state and the
// preview of an open page; the states before a feature (shown while a page previews nothing or a ghost) are evaluated
// as the main state, whose faces they share but for the feature being edited.
import { activeView, type Mode } from '@purrametric/store';
import type { ViewKind } from '@purrametric/protocol';

/**
 * The view the kernel evaluates for the view shown: the preview where the preview is shown, else the main view.
 *
 * # Preconditions
 * None.
 */
export function evaluatedView(mode: Mode): ViewKind {
  return activeView(mode) === 'Preview' ? 'Preview' : 'Main';
}
