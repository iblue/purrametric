// What the Evaluate tools show in the 3D view beyond their panels: the section, the analysis that colours the faces,
// and how the part is rendered (its materials, the lighting). Both stay on when their tool closes and also show while a
// feature's page is open, so they are kept in step with the state here, in the viewport, not in the panels. While
// stripes or lines lie over the faces, the store asks the kernel for finer meshes. The curvature map is asked of the
// kernel for the meshes the view holds, again whenever they change.
import type { NameId } from '@purrametric/protocol';
import { activeView, basePlanesOf, type EvaluationQuery, viewObjects } from '@purrametric/store';
import type { CurvatureAnalysis, FaceAnalysis, ValueRange, Viewer } from '@purrametric/viewer/api';
import { useEffect, useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { useStrainTint } from '../components/use-strain-tint';
import { useAppState, useUi, useUiContext } from '../context';
import { contourAnalysis, contourBounds } from './contours';
import { viewerSection } from './section';
import { evaluatedView } from './views';
import type { CurvatureSettings } from './settings';

/** The number of bands of a banded curvature map: ten steps read as a scale without blurring into a ramp. */
export const CURVATURE_BANDS = 10;

/**
 * The range of a curvature map before the kernel's answer is there: any valid one, as no face has values yet and all
 * are drawn grey.
 */
const AWAITED_RANGE: ValueRange = { min: -1, max: 1 };

/** The range a curvature map shows: the fixed one of the quantity, or the kernel's automatic one. */
export function curvatureRange(
  settings: CurvatureSettings,
  auto: Readonly<Record<CurvatureSettings['quantity'], readonly [number, number]>> | null,
): ValueRange | null {
  const fixed = settings.fixed[settings.quantity];
  if (!settings.auto && fixed !== undefined) {
    return fixed;
  }
  const range = auto?.[settings.quantity];
  return range === undefined ? null : { min: range[0], max: range[1] };
}

/** The faces among names of the view, in their order. */
function facesAmong(names: readonly NameId[], objects: ReadonlyMap<NameId, { readonly kind: string }>): NameId[] {
  return names.filter((name) => objects.get(name)?.kind === 'face');
}

/**
 * Keeps the curvature map asked of the kernel while it colours the faces: for the meshes of the view shown, and for
 * the selected faces only if the user chose so (none then without a selected face). It is asked again when the meshes
 * or the faces it is asked for change, not with every selection. The answer stays in the store's evaluations for the
 * panel's legend.
 */
function useCurvatureMap(on: boolean): void {
  const { app } = useUiContext();
  const mode = useAppState((state) => state.mode);
  const shown = useAppState((state) => state.views[activeView(state.mode)]);
  const kind = evaluatedView(mode);
  const onlySelected = useUi((state) => state.evaluateSettings.curvature.onlySelected);
  const faces = useAppState(
    useShallow((state) => (onlySelected ? facesAmong(state.selection, viewObjects(shown)) : [])),
  );
  const ready = useAppState((state) => state.connection.status === 'ready');
  const query = useMemo((): EvaluationQuery<'curvatureMap'> | null => {
    if (!on || !ready || shown.faces.size === 0) {
      return null;
    }
    return onlySelected && faces.length === 0 ? null : { type: 'curvatureMap', view: kind, faces };
  }, [on, ready, shown, onlySelected, faces, kind]);
  useEffect(() => {
    void app.actions.evaluate('curvatureMap', query);
  }, [app, query]);
  useEffect(() => () => void app.actions.evaluate('curvatureMap', null), [app]);
}

/**
 * The analysis the viewer colours the faces with: the strain tint of an open Surface Sketch while it is shown, else
 * the one of the Evaluate tools, from the settings and, for curvature, the kernel's map.
 */
function useFaceAnalysis(): FaceAnalysis | null {
  const strain = useStrainTint();
  const evaluated = useEvaluatedAnalysis();
  return strain ?? evaluated;
}

/** The analysis of the Evaluate tools, none while none is on. */
function useEvaluatedAnalysis(): FaceAnalysis | null {
  const kind = useUi((state) => state.faceAnalysis);
  const settings = useUi((state) => state.evaluateSettings);
  const map = useAppState((state) => state.evaluations.curvatureMap);
  const bounds = useAppState(contourBounds);
  useCurvatureMap(kind === 'curvature');
  return useMemo((): FaceAnalysis | null => {
    switch (kind) {
      case null:
        return null;
      case 'zebra': {
        const z = settings.zebra;
        return { kind: 'zebra', mode: z.mode, light: z.light, stripes: z.stripes, width: z.width, turned: z.turned };
      }
      case 'contours':
        return contourAnalysis(settings.contours, bounds);
      case 'sides':
        return { kind: 'sides' };
      case 'draftAnalysis':
        return { kind: 'draft', pull: settings.draft.pull, angle: settings.draft.angle };
      case 'curvature': {
        const answer = map?.value?.map ?? null;
        const range = curvatureRange(settings.curvature, answer?.ranges ?? null);
        const values = new Map(answer?.faces.map((face) => [face.face, face.curvatures]) ?? []);
        const analysis: CurvatureAnalysis = {
          kind: 'curvature',
          quantity: settings.curvature.quantity,
          range: range ?? AWAITED_RANGE,
          bands: settings.curvature.banded ? CURVATURE_BANDS : 0,
          values,
        };
        return analysis;
      }
    }
  }, [kind, settings, map, bounds]);
}

/**
 * Keeps the section and the analysis of the faces in the viewer in step with the UI's state.
 *
 * # Preconditions
 * None; without a viewer nothing is shown.
 */
export function useEvaluateDisplay(viewer: Viewer | null): void {
  const section = useUi((state) => (state.sectionShown ? state.section : null));
  const connection = useAppState((state) => state.connection);
  const planes = basePlanesOf(connection);
  const cut = useMemo(() => (section === null ? null : viewerSection(section, planes)), [section, planes]);
  useEffect(() => {
    viewer?.setSection(cut);
  }, [viewer, cut]);
  const analysis = useFaceAnalysis();
  useEffect(() => {
    viewer?.setFaceAnalysis(analysis);
  }, [viewer, analysis]);
  const { app } = useUiContext();
  const judging = analysis?.kind === 'zebra' || analysis?.kind === 'contours';
  useEffect(() => {
    app.actions.setJudging(judging);
  }, [app, judging]);
  const display = useUi((state) => state.evaluateSettings.display);
  useEffect(() => {
    viewer?.setMaterialsShown(display.materials);
    viewer?.setLighting(display.lighting);
    viewer?.setRendering(display.rendering);
  }, [viewer, display]);
}
