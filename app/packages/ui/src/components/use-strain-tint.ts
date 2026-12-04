// The strain tint of the open Surface Sketch as the state has it, for what colours the Faces and what explains it.
import type { StrainAnalysis } from '@purrametric/viewer/api';
import { useMemo } from 'react';

import { useAppState, useUi } from '../context';
import { strainAnalysis } from '../modes/sketch/strain-tint';

/**
 * The strain tint that is shown now (see `strainAnalysis`), or none; the same object while nothing it depends on
 * changes.
 *
 * # Preconditions
 * Within the UI context.
 */
export function useStrainTint(): StrainAnalysis | null {
  const unwrapped = useUi((state) => state.unwrapped);
  const modeKind = useAppState((state) => state.mode.kind);
  const surface = useAppState((state) => state.sketch?.surface);
  const laid = useAppState((state) => state.flat?.laid);
  return useMemo(
    () => (modeKind === 'sketch' ? strainAnalysis(unwrapped, surface, laid) : null),
    [modeKind, unwrapped, surface, laid],
  );
}
