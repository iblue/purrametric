// Contour lines as the viewer draws them: the model whose heights they show, and the distance between them that suits
// its size until the user sets one.
import type { ComposedView } from '@purrametric/protocol';
import { activeView, type AppState, type AssemblyDocument, modelAssembly, withPlaced } from '@purrametric/store';
import {
  type Bounds,
  boundsExtent,
  type ContourAnalysis,
  placedBounds,
  pointsBounds,
  srgbOfPacked,
  vec3,
} from '@purrametric/viewer/api';

import { drawnOccurrences } from '../assembly/shown';
import { roundStep } from '../round-step';
import type { ContourSettings } from './settings';

/** The box of a model without faces: the origin alone. */
const NO_FACES: Bounds = { min: [0, 0, 0], max: [0, 0, 0] };

/**
 * The boxes found so far, by the faces of a view and by the view of an assembly, which are replaced when they change.
 */
const found = new WeakMap<object, Bounds | null>();

/** The box kept for `key`, found by `find` the first time. */
function kept(key: object, find: () => Bounds | null): Bounds | null {
  const known = found.get(key);
  if (known !== undefined) {
    return known;
  }
  const bounds = find();
  found.set(key, bounds);
  return bounds;
}

/** The box around the meshes of the faces of a view: closer than the box the kernel sends, which may reach beyond. */
function facesBounds({ faces }: ComposedView): Bounds | null {
  return kept(faces, () => pointsBounds([...faces.values()].map((mesh) => mesh.positions)));
}

/** The box around the components of an assembly where its view places them, whatever a drag does with them now. */
function assemblyBounds(assembly: AssemblyDocument): Bounds | null {
  return kept(assembly.view, () =>
    placedBounds(
      drawnOccurrences(withPlaced(assembly, null)).flatMap(({ definition, pose, bodies }) => {
        const view = assembly.meshes.get(definition);
        const box = view === undefined ? null : facesBounds(view);
        return box === null ? [] : [pose, ...bodies.map((body) => body.pose)].map((at) => [box, at] as const);
      }),
    ),
  );
}

/**
 * The box the heights of the contour lines belong to: that of the model as it is without the change of an open page or
 * of a drag, so that neither the distance of the lines nor the colours of the bands move while the user drags; that of
 * the view shown where the part has no face yet. The same box for the same model.
 *
 * # Cost
 * O(n) for the n points of the meshes the first time after they changed, then O(1).
 */
export function contourBounds(state: Pick<AppState, 'views' | 'mode' | 'assembly'>): Bounds {
  const assembly = modelAssembly(state.assembly);
  return (
    (assembly === null ? null : assemblyBounds(assembly)) ??
    facesBounds(state.views.Main) ??
    facesBounds(state.views[activeView(state.mode)]) ??
    NO_FACES
  );
}

/**
 * About how many lines the automatic distance lays over the model: enough to read the form between two of them, few
 * enough to follow each.
 */
const LINES_OVER_MODEL = 24;

/**
 * The part of a round step by which the lines may lie closer than `LINES_OVER_MODEL` asks for: a hundredth, more than
 * the size of a model changes with the fineness of its meshes, so that a model whose size gives a round step keeps it.
 */
const STEP_SLACK = 0.01;

/**
 * The part of the model's diagonal below which it counts as flat along a direction: a thousandth. The lines of a flat
 * model are spaced by its whole size, as its height would only tell how flat it is.
 */
const FLAT_SHARE = 1e-3;

/** The automatic distance for a model without any size: a millimetre. */
const DISTANCE_WITHOUT_SIZE = 1;

/**
 * The distance between contour lines that suits a model: a round step (1, 2 or 5 times a power of ten) that lays about
 * `LINES_OVER_MODEL` lines or fewer over the height of the model along the direction. Along the view it is taken from
 * the diagonal of the model instead, so that it stays while the view turns.
 */
export function automaticDistance(settings: ContourSettings, bounds: Bounds): number {
  const diagonal = vec3.length(vec3.sub(bounds.max, bounds.min));
  if (diagonal === 0) {
    return DISTANCE_WITHOUT_SIZE;
  }
  const extent = boundsExtent(bounds, vec3.normalize(settings.direction));
  const height = extent.max - extent.min;
  const size = settings.along === 'view' || height < FLAT_SHARE * diagonal ? diagonal : height;
  return roundStep(((1 - STEP_SLACK) * size) / LINES_OVER_MODEL);
}

/** The distance between contour lines that is shown: the user's, or the automatic one. */
export function contourDistance(settings: ContourSettings, bounds: Bounds): number {
  return settings.auto ? automaticDistance(settings, bounds) : settings.distance;
}

/** The analysis of the contour lines of the settings on a model in the box `bounds`. */
export function contourAnalysis(settings: ContourSettings, bounds: Bounds): ContourAnalysis {
  return {
    kind: 'contours',
    axis: settings.along === 'view' ? 'view' : settings.direction,
    distance: contourDistance(settings, bounds),
    offset: settings.offset,
    strongEvery: settings.strong ? settings.every : 0,
    width: settings.width,
    color: settings.autoColor ? null : srgbOfPacked(settings.color),
    banded: settings.banded,
    bounds,
  };
}
