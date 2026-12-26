// Draws the nets of the open Freeform page on the overlay of the 3D view: lines, control points by what they do (see
// `Role`), the picked ones with the manipulator, the box of a pick, and the needles that show how far each place of a
// face went. A control point that moves is a knob, one that slides a diamond, one that stays a dot.
import type { OverlayContext, ScreenPoint, Vec3 } from '@purrametric/viewer/api';
import { emphasisCssColor, strokeScreenPath } from '@purrametric/viewer/api';

import type { FaceNet, FreeformReport } from '../features/freeform';
import { roundStep } from '../round-step';
import { BASE_COLOR } from './control-points';
import { linesOf, type NetHit, type PickBox, type PickedPoints, roleOf } from './freeform-net';
import {
  KNOB_RADIUS_PX,
  KNOB_RIM_COLOR,
  KNOB_RIM_WIDTH,
  MARK_COLOR,
  MARK_HOVER_COLOR,
  MARK_LINE_WIDTH,
  paintKnob,
} from './knob';
import type { Handle, ManipulatorFrame, Projection } from './manipulator';
import { shownHandles } from './manipulator';
import { paintHandles } from './manipulator-paint';
import { shifting } from './offset-drag';
import { paintValueLabel } from './sketch/dimension-painter';

/** The colour of the picked control points: that of the selection. */
export const PICKED_COLOR = emphasisCssColor('selected');

/** The width of the lines of a net, in CSS pixels: thinner than a mark, as there are many over the shape judged. */
const NET_LINE_WIDTH = 1;

/** The radius of the dot of a control point that stays, in CSS pixels: smaller than what can be grabbed. */
const DOT_RADIUS_PX = 2.5;

/** The colour of the needles: apart from the net, the selection and the hover. */
const NEEDLE_COLOR = '#c026d3';

/** How long the longest needle is on the screen at least, in CSS pixels: long enough to compare needles by eye. */
const LONGEST_NEEDLE_PX = 40;

/** What the painter shows beside the nets. */
export interface NetsPaint {
  readonly picked: PickedPoints | null;
  readonly hovered: NetHit | null;
  /** The manipulator at the picked control points, with the handle under the pointer and the one dragged; or none. */
  readonly manipulator: {
    readonly frame: ManipulatorFrame;
    readonly hovered: Handle | null;
    readonly dragged: Handle | null;
  } | null;
  readonly box: PickBox | null;
}

/** Draws a diamond the size of a knob, the handle of a control point that slides. */
function paintDiamond(context: CanvasRenderingContext2D, at: ScreenPoint, color: string): void {
  // As wide as a knob from tip to tip and a little more, for the same area.
  const reach = KNOB_RADIUS_PX + KNOB_RIM_WIDTH;
  context.beginPath();
  context.moveTo(at.x, at.y - reach);
  context.lineTo(at.x + reach, at.y);
  context.lineTo(at.x, at.y + reach);
  context.lineTo(at.x - reach, at.y);
  context.closePath();
  context.fillStyle = KNOB_RIM_COLOR;
  context.fill();
  context.strokeStyle = color;
  context.lineWidth = KNOB_RIM_WIDTH;
  context.stroke();
}

/** Draws the dot of a control point that stays. */
function paintDot(context: CanvasRenderingContext2D, at: ScreenPoint): void {
  context.beginPath();
  context.arc(at.x, at.y, DOT_RADIUS_PX, 0, 2 * Math.PI);
  context.fillStyle = BASE_COLOR;
  context.fill();
}

/** Draws the lines of a net, the one under the pointer in the colour of the hover. */
function paintLines(
  context: CanvasRenderingContext2D,
  project: Projection,
  net: FaceNet,
  hovered: NetHit | null,
): void {
  const places = net.nodes.map(project);
  const hot = hovered?.kind === 'line' && hovered.net.face === net.face ? hovered.line.nodes.join() : null;
  for (const line of linesOf(net)) {
    const own = line.nodes.join() === hot;
    context.strokeStyle = own ? MARK_HOVER_COLOR : MARK_COLOR;
    context.lineWidth = own ? 2 * MARK_LINE_WIDTH : NET_LINE_WIDTH;
    strokeScreenPath(
      context,
      line.nodes.map((node) => places[node] ?? null),
    );
  }
}

/**
 * Draws the nets of the report and what the handles show of them (see `NetsPaint`).
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * A projection per control point for the lines and one for the points.
 */
export function paintNets(overlay: OverlayContext, report: FreeformReport, paint: NetsPaint): void {
  const { context } = overlay;
  const project = (point: Vec3) => overlay.project(point);
  const { picked, hovered, manipulator, box } = paint;
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  for (const net of report.faces) {
    paintLines(context, project, net, hovered);
  }
  for (const net of report.faces) {
    const chosen = new Set(picked?.face === net.face ? picked.nodes : []);
    const hot = hovered?.kind === 'node' && hovered.net.face === net.face ? hovered.node : null;
    net.nodes.forEach((at, node) => {
      const seen = project(at);
      if (seen === null) {
        return;
      }
      const role = roleOf(net, node);
      const color = node === hot ? MARK_HOVER_COLOR : chosen.has(node) ? PICKED_COLOR : MARK_COLOR;
      switch (role.kind) {
        case 'free':
          paintKnob(context, seen, color);
          break;
        case 'slide':
          paintDiamond(context, seen, color);
          break;
        case 'held':
          paintDot(context, seen);
          break;
      }
    });
  }
  if (box !== null) {
    context.strokeStyle = PICKED_COLOR;
    context.lineWidth = MARK_LINE_WIDTH;
    context.strokeRect(box.from.x, box.from.y, box.to.x - box.from.x, box.to.y - box.from.y);
  }
  context.restore();
  if (manipulator !== null) {
    const shown = shifting(shownHandles(project, manipulator.frame, overlay.pixel));
    paintHandles(overlay, shown, manipulator.dragged, manipulator.hovered);
  }
}

/**
 * How many times longer than the way they stand for the needles of a face are drawn: a round number, at least 1, that
 * makes the longest at least `LONGEST_NEEDLE_PX` long, `pixel` the size of a CSS pixel on the model in mm.
 *
 * # Preconditions
 * `pixel` is above 0.
 */
export function needleScale(largest: number, pixel: number): number {
  const wanted = LONGEST_NEEDLE_PX * pixel;
  return largest <= 0 || largest >= wanted ? 1 : roundStep(wanted / largest);
}

/**
 * Draws for every face of the report the needles from where it was to where it is, as many times longer as `needleScale`
 * says for the face that went farthest, and at the place that went farthest the text `label` makes of its distance and
 * that factor.
 *
 * # Preconditions
 * None.
 */
export function paintNeedles(
  overlay: OverlayContext,
  report: FreeformReport,
  label: (distance: number, scale: number) => string,
): void {
  const { context } = overlay;
  const farthest = report.faces.reduce<FaceNet | null>(
    (most, face) => (most === null || face.deviation > most.deviation ? face : most),
    null,
  );
  if (farthest === null) {
    return;
  }
  const scale = needleScale(farthest.deviation, overlay.pixel);
  context.save();
  context.strokeStyle = NEEDLE_COLOR;
  context.lineWidth = NET_LINE_WIDTH;
  for (const [foot, point] of report.faces.flatMap((face) => face.needles)) {
    const along = (k: 0 | 1 | 2) => foot[k] + (point[k] - foot[k]) * scale;
    strokeScreenPath(context, [overlay.project(foot), overlay.project([along(0), along(1), along(2)])]);
  }
  context.restore();
  const at = overlay.project(farthest.deviationAt);
  if (at !== null) {
    paintValueLabel(context, at, {
      text: label(farthest.deviation, scale),
      color: NEEDLE_COLOR,
      selected: false,
      outlined: true,
    });
  }
}
