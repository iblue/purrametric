// What the Evaluate tools show in the 3D view beyond their panels: the section, the analysis that colours the faces,
// and how the part is rendered (its materials, the lighting).
// Both stay on when their tool closes and also show while a feature's page is open, so they are kept in step with the
// state here, in the viewport, not in the panels. What an analysis colours the faces by (their curvatures, their normals)
// is asked of the kernel for the meshes the view holds, again whenever they change; while stripes or lines lie over the
// faces, the store asks it for finer meshes.
import type { ModelViews, NameId, ViewKind } from '@purrametric/protocol';
import { activeView, basePlanesOf, type EvaluationQuery, viewObjects } from '@purrametric/store';
import type { CurvatureAnalysis, FaceAnalysis, FaceValues, ValueRange, Viewer } from '@purrametric/viewer/api';
import { useEffect, useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { useStrainTint } from '../components/use-strain-tint';
import { useAppState, useUi, useUiContext } from '../context';
import { contourAnalysis, contourBounds } from './contours';
import { viewerSection } from './section';
import { type MapKind, type ShownMap, valuesOnMeshes, viewsOfMap } from './shown-meshes';
import { evaluatedView } from './views';
import { useStructuralResult } from './structural';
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

/** The view whose meshes a map is asked for; a new one whenever these change, so that the map is asked for again. */
interface ShownMeshes {
  readonly view: ViewKind;
}

/** The meshes shown while `on`; none without faces or without a kernel to ask. */
function useShownMeshes(on: boolean): ShownMeshes | null {
  const view = evaluatedView(useAppState((state) => state.mode));
  const shown = useAppState((state) => state.views[activeView(state.mode)]);
  const ready = useAppState((state) => state.connection.status === 'ready');
  return useMemo(() => (on && ready && shown.faces.size > 0 ? { view } : null), [on, ready, shown, view]);
}

/** Keeps the map `kind` asked of the kernel as `query` says, again with every new query, none with none. */
function useMapQuery<K extends MapKind>(kind: K, query: EvaluationQuery<K> | null): void {
  const { app } = useUiContext();
  useEffect(() => {
    void app.actions.evaluate(kind, query);
  }, [app, kind, query]);
  useEffect(() => () => void app.actions.evaluate(kind, null), [app, kind]);
}

/**
 * Keeps the curvature map asked of the kernel while it colours the faces: for the meshes of the view shown, and for
 * the selected faces only if the user chose so (none then without a selected face). It is asked again when the meshes,
 * the faces it is asked for or a fixed range change, not with every selection. The answer stays in the store's
 * evaluations for the panel's legend.
 */
function useCurvatureMap(on: boolean): void {
  const meshes = useShownMeshes(on);
  const { onlySelected, auto, fixed, quantity } = useUi((state) => state.evaluateSettings.curvature);
  const faces = useAppState(
    useShallow((state) =>
      onlySelected ? facesAmong(state.selection, viewObjects(state.views[activeView(state.mode)])) : [],
    ),
  );
  // The values are dense enough for the automatic ranges; a fixed one may be narrower.
  const range = auto ? undefined : fixed[quantity];
  const query = useMemo((): EvaluationQuery<'curvatureMap'> | null => {
    if (meshes === null || (onlySelected && faces.length === 0)) {
      return null;
    }
    const scale = range === undefined ? null : { quantity, range: [range.min, range.max] as [number, number] };
    return { type: 'curvatureMap', view: meshes.view, faces, scale };
  }, [meshes, onlySelected, faces, range, quantity]);
  useMapQuery('curvatureMap', query);
}

/** Keeps the normals of the faces shown asked of the kernel while an analysis colours by them. */
function useNormalMap(on: boolean): void {
  const meshes = useShownMeshes(on);
  const query = useMemo(
    (): EvaluationQuery<'normalMap'> | null =>
      meshes === null ? null : { type: 'normalMap', view: meshes.view, faces: [] },
    [meshes],
  );
  useMapQuery('normalMap', query);
}

/** The map of the kernel that colours the faces, as last answered; none without one. */
function useShownMap(): ShownMap | null {
  const kind = useUi((state) => state.faceAnalysis);
  return useAppState((state) =>
    kind === null
      ? null
      : (state.evaluations[
          kind === 'structural' ? 'optimizationMap' : kind === 'curvature' ? 'curvatureMap' : 'normalMap'
        ]?.shown ?? null),
  );
}

/**
 * The model views the 3D view shows: those of the store, or while the faces are coloured by a map whose values for finer
 * meshes of the same model are awaited, those the map is of (see `viewsOfMap`).
 */
export function useViewsOfMap(): ModelViews {
  const current = useAppState((state) => state.views);
  const shape = useAppState((state) => state.viewsShape);
  const map = useShownMap();
  return viewsOfMap(current, shape, map);
}

/** The values of the shown map on the meshes of the view shown; none before there is an answer. */
function useMapValues(): ReadonlyMap<NameId, FaceValues> {
  const map = useShownMap();
  const views = useViewsOfMap();
  const [shown, evaluated] = useAppState(useShallow(({ mode }) => [activeView(mode), evaluatedView(mode)]));
  return useMemo(
    () =>
      map === null
        ? new Map()
        : valuesOnMeshes(
            map.value.type === 'optimizationMap' ? map.value.faces : map.value.map.faces,
            map.views[evaluated],
            views[shown],
          ),
    [map, views, shown, evaluated],
  );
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
  const ranges = useAppState((state) => state.evaluations.curvatureMap?.shown?.value.map.ranges ?? null);
  const bounds = useAppState(contourBounds);
  useCurvatureMap(kind === 'curvature');
  useNormalMap(kind === 'zebra' || kind === 'draftAnalysis');
  const result = useStructuralResult();
  const meshes = useShownMeshes(kind === 'structural' && result !== null);
  const feature = result?.feature;
  const query = useMemo(
    (): EvaluationQuery<'optimizationMap'> | null =>
      meshes !== null && feature !== undefined ? { type: 'optimizationMap', view: meshes.view, feature } : null,
    [meshes, feature],
  );
  useMapQuery('optimizationMap', query);
  const values = useMapValues();
  return useMemo((): FaceAnalysis | null => {
    switch (kind) {
      case null:
        return null;
      case 'zebra': {
        const { mode, light, stripes, width, turned } = settings.zebra;
        return { kind: 'zebra', mode, light, stripes, width, turned, normals: values };
      }
      case 'contours':
        return contourAnalysis(settings.contours, bounds);
      case 'sides':
        return { kind: 'sides' };
      case 'draftAnalysis':
        return { kind: 'draft', pull: settings.draft.pull, angle: settings.draft.angle, normals: values };
      case 'structural':
        return result === null || values.size === 0
          ? null
          : {
              kind: 'field',
              channel: result.quantity === 'stress' ? 'first' : 'second',
              range: { min: 0, max: result.peak },
              values,
            };
      case 'curvature': {
        const range = curvatureRange(settings.curvature, ranges);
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
  }, [kind, settings, ranges, values, bounds, result]);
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
