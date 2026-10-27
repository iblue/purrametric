// The debug values the 3D view shows, in one list: the variables the debugger draws, placed freely (they lie anywhere,
// often inside a body), then the object the inspector shows, on the model (its mesh lies on the model's faces). The
// view colours a value by its index in this list, and the card at the pointer finds the value of a shape by it, so both
// take the list from here.
import { drawnValues } from '@purrametric/store';
import type { ShownDebugValue } from '@purrametric/viewer/api';
import { useMemo } from 'react';

import { useAppState, useDebugState } from '../context';

/** The debug values shown: the drawn variables, then the inspected object's drawing. */
export function useShownDebugValues(): readonly ShownDebugValue[] {
  const drawn = useDebugState()?.drawn;
  const inspection = useAppState((state) => state.inspection);
  return useMemo(() => {
    const variables: ShownDebugValue[] = (drawn === undefined ? [] : drawnValues(drawn)).map((value) => ({
      value,
      placement: 'free',
    }));
    return inspection === null ? variables : [...variables, { value: inspection.value.drawing, placement: 'onModel' }];
  }, [drawn, inspection]);
}
