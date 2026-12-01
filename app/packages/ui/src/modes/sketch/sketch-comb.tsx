// The curvature comb of the open sketch: while the user has it on, the splines of the sketch (through points and by
// control points) are combed as they are now, again after every change of the sketch, and drawn as the Evaluate tab's
// comb draws them, with its default settings.
// An open panel of the Evaluate tab owns the marks of the view and the comb evaluation, so the sketch's comb gives way
// while one is shown.
import type { Revived, SketchView } from '@purrametric/protocol';
import type { EvaluationQuery, Mode } from '@purrametric/store';
import { useMemo } from 'react';

import { combQuery, useCombDisplay, useCombEvaluation } from '../../components/evaluate/comb-display';
import { useAppState, useUi } from '../../context';
import { type CombSettings, DEFAULT_EVALUATE_SETTINGS } from '../../evaluate/settings';
import { shownEvaluateTool } from '../../ui-store';

/** The settings of the sketch's comb: those the Evaluate tab's comb starts with (its density, the factor 1). */
export const SKETCH_COMB: CombSettings = DEFAULT_EVALUATE_SETTINGS.comb;

/**
 * The question of the combs of the splines of the open sketch, in the order of its entities; none if it has no spline.
 *
 * # Cost
 * O(entities).
 */
export function sketchCombQuery(mode: Mode, sketch: Revived<SketchView>): EvaluationQuery<'comb'> | null {
  const splines = sketch.entities
    .filter((entity) => entity.geometry.type === 'interpolatingSpline' || entity.geometry.type === 'controlPointSpline')
    .map((entity) => entity.name);
  return splines.length === 0 ? null : combQuery(mode, splines, SKETCH_COMB);
}

/** Asks and draws the combs of the open sketch's splines while it is mounted. */
function ShownSketchComb() {
  const viewer = useUi((state) => state.viewer);
  const mode = useAppState((state) => state.mode);
  const sketch = useAppState((state) => state.sketch);
  const ready = useAppState((state) => state.connection.status === 'ready');
  // Asked again with every new state of the sketch, so that the combs follow its edits and drags.
  const query = useMemo(
    () => (!ready || sketch === null ? null : sketchCombQuery(mode, sketch)),
    [ready, mode, sketch],
  );
  const { combs } = useCombEvaluation(query);
  useCombDisplay(viewer, combs, SKETCH_COMB);
  return null;
}

/**
 * The comb of the open sketch in the 3D view: shown while a sketch is open, the user has switched it on, and no panel of
 * the Evaluate tab is shown.
 */
export function SketchComb() {
  const sketching = useAppState((state) => state.mode.kind === 'sketch');
  const on = useUi((state) => state.sketchComb && shownEvaluateTool(state) === null);
  return sketching && on ? <ShownSketchComb /> : null;
}
