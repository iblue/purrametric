// The control points of the X-Ray in the 3D view: the net of a NURBS Surface or the polygon of a NURBS Curve over the
// model, the lines along U and along V in a colour each, a dot at every control point and at the corner U = 0, V = 0 a
// ring with an arrow in each direction. The control point under the pointer, by its dot here or by its row in the list
// of the panel, is the hovered one of the UI; a press on a dot picks its control point, whose row and column of the net
// stand out while it stays picked. Nothing here changes the selection or the model.
import type { ControlPointsView, Revived } from '@purrametric/protocol';
import {
  emphasisCssColor,
  fillArrowHead,
  nearestOnScreen,
  type OverlayContext,
  type ScreenPoint,
  strokeScreenPath,
  type Vec3,
} from '@purrametric/viewer/api';

import { type Locale, translate } from '../i18n/i18n';
import type { UiState } from '../ui-store';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import { KNOB_HIT_PX, KNOB_RIM_COLOR, KNOB_RIM_WIDTH, MARK_HOVER_COLOR } from './knob';
import { linesOf, type NetAxis, type NetLine, strokeNetLines } from './net-lines';

/** The control points of a Surface or a Curve as the kernel sends them. */
export type ControlNet = Revived<ControlPointsView>;

/**
 * The colours of the lines along U and along V: a violet and a blue green, of different lightness for those who see no
 * red or green, and apart from the orange of the hover, the blue of the selection and the red of the drawn mesh.
 */
export const NET_COLORS: Readonly<Record<NetAxis, string>> = { u: '#7b1fa2', v: '#00796b' };

/** The colour of the control points: dark, so that they read on the lines of both colours and on a light model. */
export const NET_POINT_COLOR = '#22262e';

/** The colour of the picked control point: that of the selection. */
const PICKED_COLOR = emphasisCssColor('selected');

/** How a net is drawn, all in CSS pixels. */
interface NetStyle {
  /** The width of its lines. */
  readonly line: number;
  /** The radius of the dot of a control point. */
  readonly dot: number;
  /** Whether every dot has a light rim, which sets it off from the lines but takes room of its own. */
  readonly rim: boolean;
  /** How far from a control point the pointer takes it. */
  readonly hit: number;
}

/**
 * The number of control points from which a net is drawn fine: more than 12 × 12, where the marks of a net that fills
 * half a view of 600 pixels come closer than about 25 pixels and would start to hide the Surface between them.
 */
export const FINE_NET_FROM = 145;

/** The style of a net of few control points: as thin as a mark, its dots smaller than a knob, which could be dragged. */
const COARSE: NetStyle = { line: 1.25, dot: 3.5, rim: true, hit: KNOB_HIT_PX };

/** The style of a net of many: hair lines and dots of a quarter of the area without rims, and half the reach, so that Faces stay pickable. */
const FINE: NetStyle = { line: 0.75, dot: 1.75, rim: false, hit: KNOB_HIT_PX / 2 };

/** The width of the lines through the hovered or picked control point, as a multiple of the others. */
const EMPHASIS_WIDTH = 2;

/** The radius of the dot of the hovered or picked control point, in CSS pixels: found among many others at once. */
const EMPHASIS_DOT_PX = 5.5;

/** The radius of the ring at the corner U = 0, V = 0, in CSS pixels: around the largest dot. */
const CORNER_RING_PX = 8;

/** The length of the arrows at that corner from its point, in CSS pixels: past the ring, with room for the head. */
const CORNER_ARROW_PX = 34;

/** How far the letter of an arrow lies beyond its tip, in CSS pixels. */
const CORNER_LETTER_PX = 9;

/** The font of the letters of the arrows. */
const LETTER_FONT = 'bold 12px system-ui, sans-serif';

/** The least distance on the screen, in CSS pixels, that gives an arrow a direction: below it, points look as one. */
const DIRECTION_LEAST_PX = 1;

/** The style of a net with the counts of `net`. */
function styleOf(net: ControlNet): NetStyle {
  return net.counts[0] * net.counts[1] >= FINE_NET_FROM ? FINE : COARSE;
}

/**
 * The control point of the index `node` of `net`, in world coordinates; none for an index `net` does not have.
 *
 * # Preconditions
 * None.
 */
export function controlPoint(net: ControlNet, node: number): Vec3 | null {
  const [x, y, z] = net.points.subarray(3 * node, 3 * node + 3);
  return x === undefined || y === undefined || z === undefined ? null : [x, y, z];
}

/**
 * The net the X-Ray draws: that of the object it shows, unless the net is switched off; none for an object without
 * control points.
 *
 * # Preconditions
 * None.
 */
export function drawnNet(state: Pick<UiState, 'xray' | 'evaluateSettings'>): ControlNet | null {
  return state.evaluateSettings.xray.net ? (state.xray?.net ?? null) : null;
}

/** The positions of the control points of `net` on the screen; none for one behind the camera. */
function screensOf(net: ControlNet, project: (point: Vec3) => ScreenPoint | null): readonly (ScreenPoint | null)[] {
  return Array.from({ length: net.counts[0] * net.counts[1] }, (_, node) => {
    const at = controlPoint(net, node);
    return at === null ? null : project(at);
  });
}

/**
 * The index of the control point of `net` the pointer at `screen` is on, the nearest within the reach of its style, or
 * none.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(control points).
 */
export function controlPointAt(
  net: ControlNet,
  project: (point: Vec3) => ScreenPoint | null,
  screen: ScreenPoint,
): number | null {
  const screens = screensOf(net, project).map((at, node) => ({ at, node }));
  return nearestOnScreen(screens, screen, styleOf(net).hit, (candidate) => candidate.at)?.item.node ?? null;
}

/** Draws an arrow from `corner` towards the first of `line`'s other nodes that lies elsewhere, with `letter` beyond it. */
function paintDirection(
  context: CanvasRenderingContext2D,
  corner: ScreenPoint,
  line: NetLine | undefined,
  screens: readonly (ScreenPoint | null)[],
  letter: string,
): void {
  const distance = (at: ScreenPoint) => Math.hypot(at.x - corner.x, at.y - corner.y);
  const towards = line?.nodes
    .map((node) => screens[node] ?? null)
    .find((at): at is ScreenPoint => at !== null && distance(at) > DIRECTION_LEAST_PX);
  if (line === undefined || towards === undefined) {
    return;
  }
  const length = distance(towards);
  const along = (reach: number): ScreenPoint => ({
    x: corner.x + ((towards.x - corner.x) / length) * reach,
    y: corner.y + ((towards.y - corner.y) / length) * reach,
  });
  const tip = along(CORNER_ARROW_PX);
  context.strokeStyle = NET_COLORS[line.axis];
  context.fillStyle = NET_COLORS[line.axis];
  context.lineWidth = EMPHASIS_WIDTH;
  strokeScreenPath(context, [along(CORNER_RING_PX), tip]);
  fillArrowHead(context, corner, tip);
  const at = along(CORNER_ARROW_PX + CORNER_LETTER_PX);
  context.strokeStyle = KNOB_RIM_COLOR;
  context.lineWidth = 2 * KNOB_RIM_WIDTH;
  context.strokeText(letter, at.x, at.y);
  context.fillText(letter, at.x, at.y);
}

/**
 * Draws `net`: its lines in the colours of their directions, a dot at every control point, with a light rim in a net of few, the corner
 * U = 0, V = 0 with its directions; the lines through the control points `picked` and `hot` wider, the dot of `picked`
 * in the colour of the selection and that of `hot`, the hovered one, in that of the hover.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(control points): one projection of each, a path per line.
 */
export function paintControlNet(
  overlay: OverlayContext,
  net: ControlNet,
  picked: number | null,
  hot: number | null,
  locale: Locale,
): void {
  const { context } = overlay;
  const style = styleOf(net);
  const screens = screensOf(net, (point) => overlay.project(point));
  const lines = linesOf(net.counts, net.periodic);
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  for (const axis of ['u', 'v'] as const) {
    const along = lines.filter((line) => line.axis === axis);
    context.strokeStyle = NET_COLORS[axis];
    context.lineWidth = style.line;
    strokeNetLines(context, along, screens);
    context.lineWidth = style.line * EMPHASIS_WIDTH;
    const emphasized = along.filter(({ nodes }) => [picked, hot].some((node) => node !== null && nodes.includes(node)));
    strokeNetLines(context, emphasized, screens);
  }
  const paintDot = (node: number, color: string, radius: number, rim: boolean) => {
    const at = screens[node];
    if (at) {
      context.beginPath();
      context.arc(at.x, at.y, radius, 0, 2 * Math.PI);
      context.fillStyle = color;
      context.fill();
      if (rim) {
        context.strokeStyle = KNOB_RIM_COLOR;
        context.lineWidth = 1;
        context.stroke();
      }
    }
  };
  screens.forEach((_, node) => paintDot(node, NET_POINT_COLOR, style.dot, style.rim));
  const corner = screens[0];
  if (corner) {
    context.beginPath();
    context.arc(corner.x, corner.y, CORNER_RING_PX, 0, 2 * Math.PI);
    context.strokeStyle = NET_POINT_COLOR;
    context.lineWidth = EMPHASIS_WIDTH;
    context.stroke();
    context.font = LETTER_FONT;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    // The parameter of a Curve has no second one to be told apart from, so that its arrow needs no letter.
    const letter = (axis: NetAxis) =>
      net.counts[1] === 1 ? '' : translate(locale, axis === 'u' ? 'xray.u' : 'xray.v');
    for (const axis of ['u', 'v'] as const) {
      const first = lines.find((line) => line.axis === axis && line.nodes[0] === 0);
      paintDirection(context, corner, first, screens, letter(axis));
    }
  }
  if (picked !== null) {
    paintDot(picked, PICKED_COLOR, EMPHASIS_DOT_PX, true);
  }
  if (hot !== null) {
    paintDot(hot, MARK_HOVER_COLOR, EMPHASIS_DOT_PX, true);
  }
  context.restore();
}

/**
 * The control points of the X-Ray in the 3D view: drawn on the overlay (see `paintControlNet`), the one under the
 * pointer the hovered one of the UI (`UiState.hoverControlPoint`), a press on one picks it
 * (`UiState.pickedControlPoint`), a press beside them lets go of the picked one.
 *
 * # Preconditions
 * None; without a net to draw it takes no input.
 */
export function xrayNetController({ ui, viewer }: HandlesDependencies): HandlesController {
  const at = (screen: ScreenPoint) => {
    const net = drawnNet(ui.getState());
    return net === null ? null : controlPointAt(net, (point) => viewer.project(point), screen);
  };
  /** Whether the point under the pointer, not a row of the panel, is the hovered one. */
  let hovering = false;
  const setHovered = (node: number | null) => {
    if (node !== null || hovering) {
      hovering = node !== null;
      if (ui.getState().hoverControlPoint !== node) {
        ui.setState({ hoverControlPoint: node });
      }
    }
  };
  const unsubscribe = ui.subscribe((state, previous) => {
    if (
      drawnNet(state) !== drawnNet(previous) ||
      state.hoverControlPoint !== previous.hoverControlPoint ||
      state.pickedControlPoint !== previous.pickedControlPoint
    ) {
      viewer.requestPaint();
    }
  });
  return {
    pointerDown(input) {
      const node = input.button === PRIMARY_BUTTON ? at(input.screen) : null;
      if (ui.getState().pickedControlPoint !== node) {
        ui.setState({ pickedControlPoint: node });
      }
      return node !== null;
    },
    pointerMove(input) {
      const node = at(input.screen);
      setHovered(node);
      return node !== null;
    },
    pointerUp: () => false,
    pointerLeave() {
      setHovered(null);
    },
    wheel: () => false,
    paint(overlay) {
      const state = ui.getState();
      const net = drawnNet(state);
      if (net !== null) {
        paintControlNet(overlay, net, state.pickedControlPoint, state.hoverControlPoint, state.locale);
      }
    },
    dragging: () => false,
    hoveredObject: () => null,
    dispose() {
      setHovered(null);
      unsubscribe();
    },
  };
}
