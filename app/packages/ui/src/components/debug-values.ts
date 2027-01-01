// The debug values the 3D view shows, in one list: the variables the debugger draws, placed freely (they lie anywhere,
// often inside a body), then the object the inspector shows and the mesh of the X-Ray, on the model (a mesh lies on the
// model's faces). The view colours a value by its index in this list, and the card at the pointer finds the value of a
// shape by it, so both take the list from here.
import { drawnValues } from '@purrametric/store';
import type { ShownDebugValue } from '@purrametric/viewer/api';
import { useMemo } from 'react';

import { useAppState, useDebugState, useUi } from '../context';

/** The debug values shown: the drawn variables, then the inspected object's drawing and the mesh of the X-Ray. */
export function useShownDebugValues(): readonly ShownDebugValue[] {
  const drawn = useDebugState()?.drawn;
  const inspection = useAppState((state) => state.inspection);
  const shapes = useUi((state) => state.xray?.shapes ?? null);
  return useMemo(() => {
    const variables: ShownDebugValue[] = (drawn === undefined ? [] : drawnValues(drawn)).map((value) => ({
      value,
      placement: 'free',
    }));
    const onModel: ShownDebugValue[] =
      inspection === null ? [] : [{ value: inspection.value.drawing, placement: 'onModel' }];
    if (shapes !== null && shapes.length > 0) {
      // Its description and names belong to the card of the debug tools, which the X-Ray does not show.
      onModel.push({ value: { description: '', shapes, names: [] }, placement: 'onModel' });
    }
    return [...variables, ...onModel];
  }, [drawn, inspection, shapes]);
}
