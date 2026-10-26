// The debug values the 3D view shows on the Debug tab, in one list: the variables the debugger draws, then the object
// the inspector shows. The view colours a value by its index in this list, and the card at the pointer finds the value
// of a shape by it, so both take the list from here.
import type { DebugValue, Revived } from '@purrametric/protocol';
import { drawnValues } from '@purrametric/store';

import { useAppState, useDebugState } from '../context';

/** The debug values shown: the drawn variables, then the inspected object's drawing. */
export function useShownDebugValues(): readonly Revived<DebugValue>[] {
  const drawn = useDebugState()?.drawn;
  const inspection = useAppState((state) => state.inspection);
  const variables = drawn === undefined ? [] : drawnValues(drawn);
  return inspection === null ? variables : [...variables, inspection.value.drawing];
}
