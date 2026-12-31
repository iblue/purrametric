// The diagram is evaluated in the input of the feature, even while the draft is incomplete.
// It shows directions and manufacturing constraints before allocating a structural system.

import type { OptimizationMark, Revived, OptimizationGuidesView } from '@purrametric/protocol';
import { type CageStep, type FeatureDraft, type EvaluationQuery, draftEdit, shownAnswer } from '@purrametric/store';
import type { MarkStyle } from '@purrametric/viewer/api';
import { useEffect, useMemo } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { errorMessage } from '../../i18n/errors';
import { messageText } from '../../i18n/i18n';
import { changed, type Spec } from './definition';
import { elementAreas, SHELL } from './elements';

/** Stroke weights in CSS pixels. Conditions stay faintly visible through the design space. */
const MARKS: Record<OptimizationMark, MarkStyle> = {
  symmetry: { color: [0.07, 0.35, 0.85, 1], width: 2, dash: [7, 3] },
  axis: { color: [0.18, 0.28, 0.78, 1], width: 2, dash: [12, 3] },
  sector: { color: [0.02, 0.63, 0.76, 1], width: 2.5 },
  direction: { color: [0.1, 0.36, 0.85, 1], width: 2.5 },
  bed: { color: [0.02, 0.55, 0.63, 1], width: 2 },
  bead: { color: [0.76, 0.2, 0.56, 1], width: 2.5 },
  build: { color: [0.38, 0.18, 0.76, 1], width: 2.5 },
  fixed: { color: [0.02, 0.55, 0.33, 1], width: 3 },
  load: { color: [0.95, 0.29, 0.09, 1], width: 3 },
};

/** Draw the working hull over the smooth surface, including occluded edges. */
const CONTROL: MarkStyle = { color: [0.98, 0.45, 0.06, 1], width: 6, behind: 'faint' };
const WIRE: MarkStyle = { color: [0.07, 0.15, 0.29, 1], width: 1.5, behind: 'faint' };

/** Unfinished picks are omitted only from the diagram. Masks and limits need no direction marker. */
function diagram(spec: Spec): Spec {
  const { fixtures, loads } = spec.study;
  return changed(spec, {
    fixtures: fixtures.filter((f) => f.length > 0),
    regions: [],
    limits: [],
    loads: loads.filter((l) => l.faces.length > 0 && (l.loading.type !== 'circle' || l.loading.edge !== null)),
  });
}

/** Requests a diagram once for each draft and releases the marks when the page closes. */
export function useGuides(spec: Spec, draft: FeatureDraft, review: CageStep | undefined) {
  const { app } = useUiContext();
  const viewer = useUi((state) => state.viewer);
  const target = draft.target;
  const query = useMemo((): EvaluationQuery<'optimizationGuides'> | null => {
    if (spec.study.source === null) return null;
    const edit = draftEdit({ spec: diagram(spec), target, expressions: [] });
    return { type: 'optimizationGuides', edit };
  }, [spec, target]);
  useEffect(() => {
    void app.actions.evaluate('optimizationGuides', query);
  }, [app, query]);
  useEffect(() => () => void app.actions.evaluate('optimizationGuides', null), [app]);
  const answer = useAppState((state) => state.evaluations.optimizationGuides?.value);
  const shown = useAppState((state) => state.evaluations.optimizationGuides?.shown?.value.guides);
  const answerShown = shownAnswer(draft.preview);
  const on = answerShown?.status !== 'shown' || !answerShown.feature?.optimization || draft.compared;
  const progress = draft.preview.status === 'pending' ? draft.preview.optimization : null;
  const mesh = progress?.mesh;
  const net = progress ? progress.net : review?.net;
  const elements = progress?.net ? null : progress?.elements;
  useEffect(() => {
    if (viewer && (net || mesh || (on && shown))) {
      const wire =
        net?.edges.flatMap(([a, b]) => {
          const start = net.points[a];
          const end = net.points[b];
          return start && end ? [{ points: [start, end], style: WIRE }] : [];
        }) ?? [];
      const tiles = elements ? elementAreas(elements) : [];
      const opacity = net ? 0.65 : tiles.length > 0 ? SHELL : 1;
      viewer.setAnalysisMarks({
        points: net?.points.map((point) => ({ point, style: CONTROL })) ?? [],
        areas: [...tiles, ...(mesh ? [{ ...mesh, color: [0.4, 0.64, 0.88, opacity] as const }] : [])],
        lines: [
          ...wire,
          ...(on || progress ? (shown?.lines ?? []) : []).map(({ mark, points }) => ({
            points,
            style: { ...MARKS[mark], behind: 'faint' as const },
          })),
        ],
      });
      return () => viewer.setAnalysisMarks(null);
    }
    return undefined;
  }, [viewer, on, shown, mesh, net, elements, progress]);
  const locale = useUi((s) => s.locale);
  const name = useNameLabel();
  const error = answer?.error;
  return { guides: shown ?? null, error: error ? messageText(errorMessage(locale, error, name)) : null };
}

/** Small keyed legend of the conditions that are actually present. */
export function GuideKey({ guides }: { readonly guides: Revived<OptimizationGuidesView> }) {
  const t = useTranslate();
  const keys = new Set(guides.lines.map((l) => l.mark));
  if (keys.size === 0) return null;
  return (
    <div className="opt-keys">
      {[...keys].map((key) => {
        const [r, g, b] = MARKS[key].color;
        return (
          <span key={key}>
            <i style={{ backgroundColor: `rgb(${r * 100}% ${g * 100}% ${b * 100}%)` }} />
            {t(`opt.mark.${key}`)}
          </span>
        );
      })}
    </div>
  );
}
