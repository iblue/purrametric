// The markers a feature's page shows in the 3D view for the user to click, as its module gives them (see
// `FeatureModule.markers`): e.g. a knob at every instance of a pattern, a ring at a skipped one, a tag with the
// continuity at the middle of every piece of the boundary of a fill. Where a marker stands the kernel tells; a click on
// it changes the draft as the module says. A marker that stands for an object of the model emphasizes it while the
// pointer is on the marker, and is emphasized while the object is hovered elsewhere. The UI computes only on the
// screen: which marker lies nearest to the pointer.
import type { NameId } from '@purrametric/protocol';
import type { AppState, Spec } from '@purrametric/store';
import {
  nearestOnScreen,
  type OverlayContext,
  type ScreenPoint,
  screenDistance,
  type Theme,
  type Viewer,
} from '@purrametric/viewer/api';

import type { FeatureMarker, MarkerLook, TagLook } from '../features/feature-module';
import { changeDraft } from '../features/pages';
import { withFeature } from '../features/registry';
import { type Locale, translate } from '../i18n/i18n';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import { KNOB_HIT_PX, MARK_HOVER_COLOR, markColor, paintKnob, paintRing } from './knob';
import { paintValueLabel } from './sketch/dimension-painter';

/** A marker of the open page. */
type Marker = FeatureMarker<Spec>;

/**
 * How far from the point of a tag the pointer takes it, in CSS pixels: about half the width of the box of a text of two
 * characters (13 pixels in the font of a dimension), and the margin of a knob for a shaky hand (`KNOB_HIT_PX` beyond
 * `KNOB_RADIUS_PX`).
 */
export const TAG_HIT_PX = 17;

/** The colour of a tag that warns by theme: an amber, readable on the box of a tag and apart from the red of an error. */
const WARNING_COLORS: Readonly<Record<Theme, string>> = { light: '#b45309', dark: '#e0962e' };

/** How far from its point a marker of a look takes the pointer, in CSS pixels. */
export function markerReach(look: MarkerLook): number {
  switch (look.kind) {
    case 'knob':
    case 'ring':
      return KNOB_HIT_PX;
    case 'tag':
      return TAG_HIT_PX;
  }
}

/** The text of a tag in the language `locale`, the texts it holds with it. */
function tagText(locale: Locale, { text, values = {} }: TagLook): string {
  const params = Object.entries(values).map(
    ([name, value]) => [name, typeof value === 'number' ? value : translate(locale, value.key)] as const,
  );
  return translate(locale, text, Object.fromEntries<string | number>(params));
}

/** The largest reach of a marker of any look (see `markerReach`). */
const LARGEST_REACH = Math.max(KNOB_HIT_PX, TAG_HIT_PX);

/**
 * The markers of the open page for its draft, as the module of its kind gives them.
 *
 * # Preconditions
 * None; without a page, or on the page of a kind that shows none, none.
 */
export function pageMarkers(state: AppState): readonly Marker[] {
  const { mode } = state;
  if (mode.kind !== 'editFeature') {
    return [];
  }
  return withFeature(mode.draft.spec, (module, spec): readonly Marker[] => module.markers?.(state, spec) ?? []);
}

/**
 * The marker under the pointer at `at` (within the reach of its look, see `markerReach`), the nearest of several (the
 * first at equal distance); none if none.
 *
 * # Preconditions
 * None.
 */
export function markerAt<S>(
  view: Pick<Viewer, 'project'>,
  markers: readonly FeatureMarker<S>[],
  at: ScreenPoint,
): FeatureMarker<S> | null {
  const screenOf = (marker: FeatureMarker<S>) => view.project(marker.position);
  const within = (marker: FeatureMarker<S>) => {
    const screen = screenOf(marker);
    return screen !== null && screenDistance(screen, at) <= markerReach(marker.look);
  };
  return nearestOnScreen(markers, at, LARGEST_REACH, screenOf, within)?.item ?? null;
}

/**
 * Draws a marker: a knob, a ring of the size of a knob, or the text of a tag in the language of the UI in a box centred
 * at its point, outlined when emphasized; in the colour of the marks, a tag that warns in that of a warning, emphasized
 * in that of the hover. Nothing for a marker behind the camera.
 *
 * # Preconditions
 * None.
 */
export function paintMarker<S>(
  overlay: OverlayContext,
  marker: FeatureMarker<S>,
  locale: Locale,
  emphasized: boolean,
): void {
  const at = overlay.project(marker.position);
  if (at === null) {
    return;
  }
  const { context } = overlay;
  const color = emphasized ? MARK_HOVER_COLOR : markColor(overlay.theme);
  switch (marker.look.kind) {
    case 'knob':
      paintKnob(context, at, color);
      return;
    case 'ring':
      paintRing(context, at, color);
      return;
    case 'tag':
      paintValueLabel(overlay, at, {
        text: tagText(locale, marker.look),
        color: marker.look.warns === true && !emphasized ? WARNING_COLORS[overlay.theme] : color,
        selected: false,
        outlined: emphasized,
      });
      return;
  }
}

/**
 * Whether a marker is emphasized: it is under the pointer (`hovered`, its key), or the object it stands for is hovered
 * (`hover` of the store, e.g. by its row on the page).
 *
 * # Preconditions
 * None.
 */
export function markerEmphasized<S>(marker: FeatureMarker<S>, hovered: string | null, hover: NameId | null): boolean {
  return marker.key === hovered || (marker.object !== null && marker.object === hover);
}

/**
 * The markers of the open page, the one under the pointer emphasized and standing for its object as hovered. A press
 * on a marker changes the draft to what the marker says (`FeatureMarker.clicked`), which is previewed again. The overlay
 * is drawn again whenever the draft or the hovered object changes.
 *
 * # Preconditions
 * None; without a page, or on the page of a kind that shows none, the markers are none and take no input.
 */
export function markersController({ app, ui, viewer }: HandlesDependencies): HandlesController {
  let hovered: Marker | null = null;
  const setHovered = (marker: Marker | null) => {
    if (marker?.key !== hovered?.key) {
      viewer.requestPaint();
    }
    hovered = marker;
  };
  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode || state.hover !== previous.hover) {
      viewer.requestPaint();
    }
  });
  return {
    pointerDown(input) {
      if (input.button !== PRIMARY_BUTTON) {
        return false;
      }
      const marker = markerAt(viewer, pageMarkers(app.store.getState()), input.screen);
      if (marker === null) {
        return false;
      }
      changeDraft(app, marker.clicked);
      return true;
    },
    pointerMove(input) {
      const marker = markerAt(viewer, pageMarkers(app.store.getState()), input.screen);
      setHovered(marker);
      return marker !== null;
    },
    pointerUp: () => false,
    pointerLeave() {
      setHovered(null);
    },
    wheel: () => false,
    paint(overlay) {
      const state = app.store.getState();
      const { locale } = ui.getState();
      for (const marker of pageMarkers(state)) {
        paintMarker(overlay, marker, locale, markerEmphasized(marker, hovered?.key ?? null, state.hover));
      }
    },
    dragging: () => false,
    hoveredObject: () => hovered?.object ?? null,
    dispose() {
      unsubscribe();
    },
  };
}
