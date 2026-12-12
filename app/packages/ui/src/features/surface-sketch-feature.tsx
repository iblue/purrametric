// The Surface Sketch: a planar sketch on Faces that are not planar, laid flat from its origin on. It starts on a Face
// that is not planar: from the context menu of the 3D view, with its origin at the point under the pointer, or from the
// Sketch tab, which asks for the Face. Its page chooses the Faces, which the kernel lays flat together or refuses as a
// whole, and adds the Faces joined to them along smooth Edges. An existing one opens in the sketcher, which edits its
// content on the flat; editing, hiding and showing it are the commands of a sketch.
import type { NameId } from '@purrametric/protocol';
import { type App, type AppState, inputView } from '@purrametric/store';
import { useEffect } from 'react';

import { command, inModel } from '../commands/command';
import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { SelectionBox, Section } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameItems,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  type PickedObject,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { openSketcher } from './sketch-feature';

type SurfaceSketchSpec = SpecOf<'surfaceSketch'>;

/**
 * A new Surface Sketch without Faces, which waits for its first: the pick of that Face places the origin where it hit
 * the Face, so the origin here is none of a Face's and never reaches the kernel (the parameters are neither previewed
 * nor complete without Faces).
 */
const WITHOUT_FACES: SurfaceSketchSpec = {
  type: 'surfaceSketch',
  faces: [],
  origin: { type: 'near', face: 0, point: [0, 0, 0] },
};

/**
 * The parameters of a new Surface Sketch on `on`: a Face that is not planar, hit in the 3D view at the point that
 * becomes the origin; none for anything else, and for a Face without the point where it was hit.
 *
 * # Preconditions
 * None.
 */
export function surfaceSketchOn(state: AppState, on: PickedObject | null): SurfaceSketchSpec | null {
  if (on?.kind !== 'face' || on.point === undefined) {
    return null;
  }
  const planar = inputView(state).faces.get(on.name)?.planar ?? true;
  return planar
    ? null
    : { type: 'surfaceSketch', faces: [on.name], origin: { type: 'near', face: 0, point: on.point } };
}

/**
 * The parameters without the Face at `at` among the Faces: the origin counts its Face among those that remain. The
 * Face of the origin stays, since the origin lies on it: the parameters as they are.
 */
function withoutFace(spec: SurfaceSketchSpec, at: number): SurfaceSketchSpec {
  if (at === spec.origin.face) {
    return spec;
  }
  const origin = at < spec.origin.face ? { ...spec.origin, face: spec.origin.face - 1 } : spec.origin;
  return { ...spec, faces: spec.faces.filter((_, i) => i !== at), origin };
}

/**
 * The field of the Faces. A click on a Face adds it, or removes it if the field holds it, all but the Face of the
 * origin; the first Face places the origin where the click hit it. Whether the Faces lie flat together is the kernel's
 * decision (see `kernelDecides`).
 */
const FACES: SelectionField<'surfaceSketch'> = {
  id: 'faces',
  label: 'surfaceSketch.faces',
  hint: 'surfaceSketch.facesHint',
  kinds: ['face'],
  items: (spec) => nameItems(spec.faces),
  pick(spec, hit) {
    if (hit.kind !== 'face') {
      return null;
    }
    const at = spec.faces.indexOf(hit.name);
    if (at >= 0) {
      const removed = withoutFace(spec, at);
      return removed === spec ? null : removed;
    }
    if (spec.faces.length > 0) {
      return { ...spec, faces: [...spec.faces, hit.name] };
    }
    return hit.point === undefined
      ? null
      : { ...spec, faces: [hit.name], origin: { type: 'near', face: 0, point: hit.point } };
  },
  remove(spec, item) {
    const at = item.kind === 'name' ? spec.faces.indexOf(item.name) : -1;
    return at < 0 ? spec : withoutFace(spec, at);
  },
  renamed: (spec, rename) => ({ ...spec, faces: spec.faces.map(rename) }),
};

/**
 * Adds to the Faces of the open page every Face joined to `faces` along smooth Edges, as the kernel finds them, each
 * the page does not hold yet, by `change`, through which the kernel decides whether they lie flat together. Nothing if
 * the page changed to another feature meanwhile, or the kernel did not answer.
 */
async function addTangentFaces(
  app: App,
  target: NameId | null,
  faces: readonly NameId[],
  change: (spec: SurfaceSketchSpec) => void,
): Promise<void> {
  const neighbours = await app.actions.smoothNeighbours(target, faces);
  const { mode } = app.store.getState();
  if (neighbours === null || mode.kind !== 'editFeature' || mode.draft.spec.type !== 'surfaceSketch') {
    return;
  }
  const spec = mode.draft.spec;
  const added = neighbours.reachable.filter((face) => !spec.faces.includes(face));
  if (added.length > 0) {
    change({ ...spec, faces: [...spec.faces, ...added] });
  }
}

/**
 * The page of a Surface Sketch: its Faces, a note on what they must be, and the button that adds the Faces joined to
 * them along smooth Edges. While the field of the Faces is active, the Faces it can take next are outlined.
 */
function SurfaceSketchPage({ spec, change }: FeaturePageProps<'surfaceSketch'>) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const target = useAppState((state) => (state.mode.kind === 'editFeature' ? state.mode.draft.target : null));
  const active = useUi((state) => state.activeField === FACES.id);
  const faces = spec.faces;
  useEffect(() => {
    if (!active || faces.length === 0) {
      ui.setState({ offered: [] });
      return;
    }
    // The answer to Faces the page no longer holds is dropped.
    let current = true;
    void app.actions.smoothNeighbours(target, faces).then((neighbours) => {
      if (current) {
        ui.setState({ offered: neighbours?.adjacent ?? [] });
      }
    });
    return () => {
      current = false;
    };
  }, [app, ui, target, faces, active]);
  // Nothing is offered once the page closes.
  useEffect(() => () => ui.setState({ offered: [] }), [ui]);
  return (
    <Section title="surfaceSketch.facesSection" icon="surfaceSketch">
      <SelectionBox field={FACES} spec={spec} change={change} />
      <div className="pm-note">{t('surfaceSketch.facesNote')}</div>
      <div className="pm-buttons">
        <button
          type="button"
          className="pm-btn"
          disabled={faces.length === 0}
          onClick={() => void addTangentFaces(app, target, faces, change)}
        >
          <Icon name="tangentChain" />
          {t('surfaceSketch.addTangentFaces')}
        </button>
      </div>
    </Section>
  );
}

/** The Surface Sketch in the registry. */
export const SURFACE_SKETCH_FEATURE: FeatureModule<'surfaceSketch'> = {
  kind: 'surfaceSketch',
  icon: 'surfaceSketch',
  label: 'token.SurfaceSketch',
  numbers: noNumbers,
  fields: () => [FACES],
  // The kernel lays the Faces flat for the preview: what it refuses, the page does not take.
  previewable: (spec) => spec.faces.length > 0,
  previewModes: false,
  kernelDecides: true,
  focus: (spec) => spec.faces,
  complete: (spec) => spec.faces.length > 0,
  Page: SurfaceSketchPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'surfaceSketch',
      icon: 'surfaceSketch',
      label: 'token.SurfaceSketch',
      tip: 'tip.surfaceSketch',
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(
          app,
          ui,
          SURFACE_SKETCH_FEATURE,
          surfaceSketchOn(state, uiState.menu?.target ?? null) ?? WITHOUT_FACES,
          null,
        ),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['surfaceSketch'],
  group: 'sketches',
  tabs: ON_BOTH_TABS,
  // Edit, hide and show are the commands of a sketch, which act on a sketch of every kind.
  treeMenu: ['editSketch', 'hideSketch', 'showSketch'],
  placement: { command: 'surfaceSketch', spec: surfaceSketchOn },
  open: openSketcher,
};
