// The markers of the instances of a pattern in the 3D view while its page is open. With the preview the kernel tells
// where every instance but the seed lies, skipped ones included. A marker shows as a knob, a skipped instance as a ring
// of the same size. A click on a marker skips its instance, or brings it back. The UI computes only on the screen: which
// marker lies nearest to the pointer.
import type { InstanceIndex, InstanceMarkerView, Revived } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';
import { nearestOnScreen, type OverlayContext, type ScreenPoint, type Viewer } from '@purrametric/viewer/api';

import { changeDraft } from '../features/pages';
import { sameInstance, toggledSkip } from '../features/pattern';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import {
  KNOB_HIT_PX,
  KNOB_RADIUS_PX,
  KNOB_RIM_COLOR,
  KNOB_RIM_WIDTH,
  MARK_COLOR,
  MARK_HOVER_COLOR,
  MARK_LINE_WIDTH,
  paintKnob,
} from './parameter-marks';

/** A marker of an instance as the kernel reports it. */
type Marker = Revived<InstanceMarkerView>;

/** The index of an instance. */
type Index = Revived<InstanceIndex>;

/**
 * The markers of the open page of a pattern with its instances to skip, as the kernel placed them with the preview
 * shown (or the one still in view while the next is pending).
 *
 * # Preconditions
 * None; without a pattern's page or a preview, none; a pattern whose instances cannot be placed has no markers.
 */
export function pageMarkers(
  state: Pick<AppState, 'mode'>,
): { readonly markers: readonly Marker[]; readonly skip: readonly Index[] } | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature') {
    return null;
  }
  const { spec } = mode.draft;
  if (spec.type !== 'linearPattern' && spec.type !== 'circularPattern') {
    return null;
  }
  const answer = shownAnswer(mode.draft.preview);
  return answer?.status === 'shown' ? { markers: answer.instances, skip: spec.skip } : null;
}

/**
 * The marker under the pointer at `at` (within `KNOB_HIT_PX`), the nearest of several (the first at equal distance);
 * none if none.
 *
 * # Preconditions
 * None.
 */
export function markerAt(view: Pick<Viewer, 'project'>, markers: readonly Marker[], at: ScreenPoint): Marker | null {
  return nearestOnScreen(markers, at, KNOB_HIT_PX, (marker) => view.project(marker.position))?.item ?? null;
}

/**
 * Draws a marker in `color`: a knob for an instance that is made, a ring of the size of a knob for a skipped one.
 * Nothing for a marker behind the camera.
 *
 * # Preconditions
 * None.
 */
export function paintMarker(overlay: OverlayContext, marker: Marker, skipped: boolean, color: string): void {
  const at = overlay.project(marker.position);
  if (at === null) {
    return;
  }
  const { context } = overlay;
  if (!skipped) {
    paintKnob(context, at, color);
    return;
  }
  context.save();
  context.beginPath();
  context.arc(at.x, at.y, KNOB_RADIUS_PX, 0, 2 * Math.PI);
  context.strokeStyle = KNOB_RIM_COLOR;
  context.lineWidth = MARK_LINE_WIDTH + 2 * KNOB_RIM_WIDTH;
  context.stroke();
  context.strokeStyle = color;
  context.lineWidth = MARK_LINE_WIDTH;
  context.stroke();
  context.restore();
}

/**
 * The markers of the open pattern page, the one under the pointer emphasized. A press on a marker skips its instance
 * or brings it back (see `toggledSkip`), and the draft is previewed again. The overlay is drawn again whenever the
 * draft changes.
 *
 * # Preconditions
 * None; without a pattern's page the markers are none and take no input.
 */
export function markersController({ app, viewer }: HandlesDependencies): HandlesController {
  let hovered: Index | null = null;
  const setHovered = (index: Index | null) => {
    const same = index === null || hovered === null ? index === hovered : sameInstance(index, hovered);
    if (!same) {
      hovered = index;
      viewer.requestRender();
    }
  };
  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode) {
      viewer.requestRender();
    }
  });
  return {
    pointerDown(input) {
      const { mode } = app.store.getState();
      const found = pageMarkers(app.store.getState());
      if (input.button !== PRIMARY_BUTTON || found === null || mode.kind !== 'editFeature') {
        return false;
      }
      const marker = markerAt(viewer, found.markers, input.screen);
      const { spec } = mode.draft;
      if (marker === null || (spec.type !== 'linearPattern' && spec.type !== 'circularPattern')) {
        return false;
      }
      changeDraft(app, { ...spec, skip: toggledSkip(spec.skip, marker.index) });
      return true;
    },
    pointerMove(input) {
      const found = pageMarkers(app.store.getState());
      const marker = found === null ? null : markerAt(viewer, found.markers, input.screen);
      setHovered(marker?.index ?? null);
      return marker !== null;
    },
    pointerUp: () => false,
    pointerLeave() {
      setHovered(null);
    },
    wheel: () => false,
    paint(overlay) {
      const found = pageMarkers(app.store.getState());
      for (const marker of found?.markers ?? []) {
        const skipped = found?.skip.some((s) => sameInstance(s, marker.index)) ?? false;
        const emphasized = hovered !== null && sameInstance(hovered, marker.index);
        paintMarker(overlay, marker, skipped, emphasized ? MARK_HOVER_COLOR : MARK_COLOR);
      }
    },
    dragging: () => false,
    dispose() {
      unsubscribe();
    },
  };
}
