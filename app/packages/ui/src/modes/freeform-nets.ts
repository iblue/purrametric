// The handles of the open Freeform page in the 3D view: the nets the kernel reports with the preview, and what a drag
// of them does. A click on a control point picks it, a click on a line of a net its row, a box drawn from beside the
// nets what lies in it; with the modifier that extends a selection each adds or takes away. The picked control points
// carry the manipulator: an arrow or a square moves them, an arc turns and a box scales them about the centre, which a
// click with Alt puts on any control point; a press on a handle that goes nowhere is a click on what lies under it. A
// drag of a picked control point itself moves them as the axes chosen say (see `knobHandle`). Shift makes a drag ten
// times finer. A drag of a diamond slides a control point an edge binds along the derivative across the edge and sets
// the tension or the fullness of the edge.
//
// A drag is one stroke: every step of it changes the draft, from what it was at the press, by the whole way of the
// pointer, and the kernel builds the net. Once the drag ended and the kernel answered, the layer it reported takes the
// place of the stroke. Where the kernel cannot build the net, e.g. because it folds, the stroke is taken back. While B is
// held the view shows the faces as they were before the feature.
import type { ErrorView, FreeformFrame, FreeformMotion, Revived } from '@purrametric/protocol';
import type { AppState, Spec } from '@purrametric/store';
import { type OverlayContext, type ScreenPoint, staysClick, type Vec3 } from '@purrametric/viewer/api';

import {
  type Component,
  COMPONENT_AXES,
  type FaceNet,
  freeformReportOf,
  type FreeformReport,
  type FreeformSpec,
  MIN_TENSION,
  type NetPoint,
  NEUTRAL_TENSION,
  newEntry,
  newTransform,
  settled,
  type Stroke,
  type TransformSettings,
  withComponent,
  withEdge,
  withStroke,
} from '../features/freeform';
import { ESCAPE_KEY } from '../commands/command';
import { type FreeformTools, PAGE_FREEFORM_TOOLS } from '../features/freeform-tools';
import { RADIANS_PER_DEGREE } from '../features/expression';
import { changeDraft } from '../features/pages';
import { onSteps } from '../features/stepping';
import { formatRoundedEntry, translate } from '../i18n/i18n';
import { roundStep } from '../round-step';
import { type PointerInput, PRIMARY_BUTTON } from './controller';
import { FINE_SHARE, type FinePointer, followFine } from './fine-drag';
import { looksBack } from './look-back';
import {
  boxed,
  faceIndex,
  freeOf,
  netFrame,
  type NetFrame,
  type NetHit,
  netHitAt,
  netPoint,
  nodeUnder,
  pageNets,
  type PageNets,
  pickedAfter,
  pickedNet,
  type PickedPoints,
  type Role,
  roleOf,
  rowOf,
  sameHit,
  type SlideKind,
} from './freeform-net';
import { paintNeedles, paintNets } from './freeform-paint';
import {
  type DraggedMotion,
  draggedMotion,
  type HandleDrag,
  isStill,
  lengthOf,
  numberOfMotion,
  withNumber,
} from './handle-drag';
import { hideHandleValue, showHandleValue } from './handle-value';
import type { HandlesController, HandlesDependencies } from './handles';
import { KNOB_HIT_PX } from './knob';
import {
  type AxisIndex,
  type Handle,
  handleBesideCentre,
  type ManipulatorFrame,
  moveAlong,
  offeredHandles,
  type Projection,
  sameHandle,
  screenPerMillimetre,
  type ShownHandle,
  shownHandles,
  type Vec,
  viewAxes,
} from './manipulator';
import { knobPlane } from './offset-drag';

/** How far the pointer goes from a press beside the nets before it draws a box, in CSS pixels: past a shaky click. */
const BOX_FROM_PX = 4;

/** The step of a tension and a fullness a drag sets: a hundredth, which moves a row by less than a pixel mostly. */
const JOINT_STEP = 0.01;

/** The step of a turn a drag makes, in radians: a tenth of a degree, about what a pixel turns at the arcs. */
const TURN_STEP = RADIANS_PER_DEGREE / 10;

/** The step of a factor a drag makes: a hundredth, about what a pixel scales at the boxes. */
const SCALE_STEP = 0.01;

/** The smallest factor of a scaling along one axis: nothing, which flattens the control points. */
const FLAT = 0;

/** The falloff from which on other control points follow the picked ones, in control points: the next one. */
const NEXT_POINT = 1;

/** The axis of the frames of the surface and of the rows along the outward normal. */
const NORMAL_AXIS = 2;

/** The picked control points as a stroke names them, with the axes, the centre and the falloff of the stroke. */
interface Held extends TransformSettings {
  readonly net: FaceNet;
  /** The index of the face among those of the parameters. */
  readonly face: number;
  readonly points: readonly NetPoint[];
}

/** A drag of the picked control points: what the draft was, and what a stroke added to it names. */
interface HandDrag extends HandleDrag {
  readonly kind: 'hand';
  readonly before: FreeformSpec;
  readonly held: Held;
  /** What the press is where it goes nowhere: a click on what lies under the handle; none for a press on the net. */
  readonly click: { readonly input: PointerInput; readonly hit: NetHit | null } | null;
  readonly pointer: FinePointer;
}

/** A stroke a drag made, for which the user can type a number. */
type MadeStroke = Pick<HandDrag, 'before' | 'held' | 'frame' | 'handle'>;

/** A drag of a control point that slides. */
interface SlideDrag {
  readonly kind: 'slide';
  readonly before: FreeformSpec;
  readonly role: Extract<Role, { kind: 'slide' }>;
  /** The value at the press. */
  readonly from: number;
  /** What the value grows by per millimetre of the way. */
  readonly perMillimetre: number;
  /** The control point with the direction it slides in as its first axis. */
  readonly frame: ManipulatorFrame;
  readonly grab: ScreenPoint;
  readonly pointer: FinePointer;
}

/** A press beside the nets, which becomes a box once the pointer went `BOX_FROM_PX`. */
interface BoxDrag {
  readonly kind: 'box';
  readonly from: ScreenPoint;
  readonly to: ScreenPoint;
  readonly toggle: boolean;
}

/** What the pointer drags. */
type NetDrag = HandDrag | SlideDrag | BoxDrag;

/** What the draft of the open Freeform page is; none without one. */
function openSpec(state: Pick<AppState, 'mode'>): FreeformSpec | null {
  const { mode } = state;
  return mode.kind === 'editFeature' && mode.draft.spec.type === 'freeform' ? mode.draft.spec : null;
}

/**
 * The error with which the kernel failed or refused the preview of the open page, or none; none while the answer to the
 * last change is still on its way.
 */
function failureOf(state: Pick<AppState, 'mode'>): Revived<ErrorView> | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature') {
    return null;
  }
  const { preview } = mode.draft;
  if (preview.status === 'refused') {
    return preview.error.type === 'refused' ? preview.error.error : null;
  }
  return preview.status === 'shown' && preview.feature?.status.type === 'failed' ? preview.feature.status.error : null;
}

/** The difference `a − b`. */
function between(a: Vec3, b: Vec3): Vec {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

/** The point `way` mm along the axes of `frame` from its origin. */
function pointAt({ origin, axes: [x, y, z] }: ManipulatorFrame, way: Vec): Vec {
  const along = (k: Component) => origin[k] + x[k] * way[0] + y[k] * way[1] + z[k] * way[2];
  return [along(0), along(1), along(2)];
}

/** The coordinate that names an axis of a frame on the wire. */
const coordinateOf = (axis: AxisIndex) => (['x', 'y', 'z'] as const)[axis];

/** The stroke that moves, turns or scales the control points `held` by `motion`. */
function strokeOf(held: Held, motion: DraggedMotion): Stroke {
  const { net, face, points } = held;
  const transform = (made: Revived<FreeformMotion>) => newTransform(net, face, points, held, made);
  switch (motion.kind) {
    case 'shift': {
      const still = newEntry(net, face, points, held);
      const entry = COMPONENT_AXES.reduce((next, { c }) => withComponent(next, c, motion.shift[c]), still);
      return { type: 'move', entry };
    }
    case 'turn':
      return transform({ type: 'turn', axis: coordinateOf(motion.axis), angle: motion.angle });
    case 'scale': {
      const axis = motion.axis === null ? null : coordinateOf(motion.axis);
      return transform({ type: 'scale', axis, factor: motion.factor });
    }
  }
}

/** The parameters `before` with the stroke of `motion`; as they are for one that moves nothing. */
function withMotion({ before, held }: Pick<MadeStroke, 'before' | 'held'>, motion: DraggedMotion): FreeformSpec {
  return isStill(motion) ? before : withStroke(before, strokeOf(held, motion));
}

/**
 * The motion on whole steps: of `length` mm, of `TURN_STEP` and of `SCALE_STEP`, the two times `share`, by which the
 * drag is finer.
 */
function stepped(motion: DraggedMotion, length: number, share: number): DraggedMotion {
  switch (motion.kind) {
    case 'shift': {
      const [x, y, z] = motion.shift;
      return { kind: 'shift', shift: [onSteps(x, length), onSteps(y, length), onSteps(z, length)] };
    }
    case 'turn':
      return { ...motion, angle: onSteps(motion.angle, TURN_STEP * share) };
    case 'scale':
      return { ...motion, factor: onSteps(motion.factor, SCALE_STEP * share) };
  }
}

/** The axes of a stroke for the axes chosen, those of the view as `axes` has them. */
function wireFrame(chosen: FreeformTools['frame'], [x, y]: ManipulatorFrame['axes']): Revived<FreeformFrame> {
  return chosen === 'view' ? { type: 'axes', x, y } : { type: chosen };
}

/** A tension or a fullness as a drag or an entry may set it. */
function heldValue(sets: SlideKind, value: number): number {
  return sets === 'tension' ? Math.max(value, MIN_TENSION) : value;
}

/** The parameters with the tension or the fullness of the edges of `role` set to `value`. */
function withSlide(spec: FreeformSpec, role: SlideDrag['role'], value: number): FreeformSpec {
  return role.edges.reduce((next, edge) => withEdge(next, edge, { [role.sets]: heldValue(role.sets, value) }), spec);
}

/**
 * The handle of the manipulator a drag of a picked control point itself stands for: in the axes of the surface the arrow
 * along the normal; in those of the rows the arrow along the row all the picked ones lie in (`row`), or the plane of the
 * two rows; in those of the view the plane of the view; in those of the world, and where the one named is seen on end or
 * on edge, the plane the view sees broadest.
 */
function knobHandle(
  project: Projection,
  frame: ManipulatorFrame,
  axes: FreeformTools['frame'],
  row: 0 | 1 | null,
  pixel: number,
): Handle {
  const wanted: Readonly<Record<FreeformTools['frame'], Handle | null>> = {
    surface: { kind: 'move', axis: NORMAL_AXIS },
    rows: row === null ? { kind: 'plane', axes: [0, 1] } : { kind: 'move', axis: row },
    view: { kind: 'plane', axes: [0, 1] },
    world: null,
  };
  const shown = shownHandles(project, frame, pixel).find(({ handle }) => sameHandle(handle, wanted[axes]));
  return shown?.handle ?? knobPlane(project, frame);
}

/** The drag of the control point `node` of `net`, which slides as `role` says; none where its direction has no length. */
function slideOf(
  found: PageNets,
  net: FaceNet,
  node: number,
  role: SlideDrag['role'],
  grab: ScreenPoint,
): SlideDrag | null {
  const [first, second, at] = [net.nodes[role.arm[0]], net.nodes[role.arm[1]], net.nodes[node]];
  const [edge] = role.edges;
  if (first === undefined || second === undefined || at === undefined || edge === undefined) {
    return null;
  }
  const arm = between(second, first);
  const length = lengthOf(arm);
  if (length === 0) {
    return null;
  }
  const asked = found.spec.edges.find((condition) => condition.edge === edge.edge);
  const from = role.sets === 'tension' ? (asked?.tension ?? NEUTRAL_TENSION) : (asked?.fullness ?? 0);
  const direction: Vec = [arm[0] / length, arm[1] / length, arm[2] / length];
  return {
    kind: 'slide',
    before: found.spec,
    role,
    from,
    // The arm is as long as the tension times the one the face has; the fullness counts in arms.
    perMillimetre: (role.sets === 'tension' ? from : 1) / length,
    frame: { origin: at, axes: [direction, direction, direction] },
    grab,
    pointer: followFine(grab),
  };
}

/**
 * The nets of the open Freeform page as handles (see the head of the module): drawn on the overlay, what is under the
 * pointer emphasized. The picked control points and the settings of the drags are those of `UiState.freeform`. The drag
 * tells the store while it lasts (`setDragging`), which previews coarse meanwhile. How far a drag went stands beside it
 * as a value that can be typed (see `showHandleValue`), until the draft changes otherwise.
 *
 * # Preconditions
 * None; without a Freeform's page the nets are none and take no input.
 */
export function freeformNetsController({ app, ui, viewer }: HandlesDependencies): HandlesController {
  let hovered: NetHit | null = null;
  let hotHandle: Handle | null = null;
  let drag: NetDrag | null = null;
  /** The nets the kernel reported last, which a drag goes on with while the kernel cannot build the net. */
  let last: FreeformReport | null = null;
  /** The parameters whose value stands beside the handle, or none without one. */
  let valued: Spec | null = null;
  /** Whether a stroke ended or was typed whose answer decides whether it stands. */
  let undecided = false;
  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });
  const project: Projection = (point) => viewer.project(point);
  const tools = () => ui.getState().freeform;
  const setTools = (change: Partial<FreeformTools>) => ui.setState({ freeform: { ...tools(), ...change } });

  /** The nets that take input now: none while they are hidden or the input of the page is shown. */
  const current = (): PageNets | null => {
    const { mode } = app.store.getState();
    const compared = mode.kind === 'editFeature' && mode.draft.compared === true;
    return compared || !tools().net ? null : pageNets(app.store.getState());
  };
  const setHovered = (hit: NetHit | null, handle: Handle | null) => {
    if (!sameHit(hit, hovered) || !(handle === hotHandle || sameHandle(handle, hotHandle))) {
      viewer.requestPaint();
    }
    hovered = hit;
    hotHandle = handle;
  };
  /** Picks control points; with others than before a centre on one of the net goes back to the middle. */
  const pick = (picked: PickedPoints | null, extended: boolean) => {
    const { centre } = tools();
    setTools({ picked, centre: extended || typeof centre !== 'number' ? centre : 'middle' });
    viewer.requestPaint();
  };
  /** Changes the parameters of the page as a step of a drag or of a typed value. */
  const change = (spec: FreeformSpec) => {
    valued = spec;
    changeDraft(app, spec);
  };
  const dropValue = () => {
    valued = null;
    hideHandleValue(ui);
  };

  /** Where the manipulator stands on the picked control points, or none. */
  const standing = (report: FreeformReport): (NetFrame & { readonly net: FaceNet }) | null => {
    const { picked } = tools();
    const net = pickedNet(report, picked);
    const stood =
      net === null || picked === null
        ? null
        : netFrame(net, picked.nodes, tools(), viewAxes(viewer.camera().orientation));
    return net === null || stood === null ? null : { ...stood, net };
  };

  /**
   * The handles at the picked control points. A single one is not turned or scaled about itself, unless others follow
   * it.
   */
  const handlesAt = (seen: Projection, { frame, at, centre }: NetFrame, size: number): readonly ShownHandle[] => {
    const { picked, falloff } = tools();
    const alone = picked?.nodes.length === 1 && (centre === null || centre === at) && falloff < NEXT_POINT;
    return offeredHandles(seen, frame, size, !alone);
  };

  /** Shows how far the stroke `made` went, or lets the user type it once it ended. */
  const showStroke = (made: MadeStroke, motion: DraggedMotion, ended: boolean) => {
    const { frame, handle } = made;
    const typed = (wanted: number) => {
      const next = withNumber(handle, motion, wanted);
      app.actions.undoDraft();
      if (isStill(next)) {
        dropValue();
        return;
      }
      undecided = true;
      change(withMotion(made, next));
      showStroke(made, next, true);
    };
    showHandleValue(ui, {
      ...numberOfMotion(handle, motion, true),
      at: motion.kind === 'shift' ? pointAt(frame, motion.shift) : frame.origin,
      apply: ended ? typed : null,
    });
  };

  /** Shows the value the slide `drag` set, or lets the user type it once it ended. */
  const showSlide = (slide: SlideDrag, value: number, ended: boolean) => {
    const { sets } = slide.role;
    showHandleValue(ui, {
      label: sets === 'tension' ? 'freeform.tension' : 'freeform.fullness',
      unit: 'factor',
      value,
      range: sets === 'tension' ? 'positive' : 'any',
      at: slide.frame.origin,
      apply: ended
        ? (wanted) => {
            app.actions.undoDraft();
            undecided = true;
            change(withSlide(slide.before, slide.role, wanted));
            showSlide(slide, heldValue(sets, wanted), true);
          }
        : null,
    });
  };

  /** The drag of the picked control points by `handle`; `click` is what a press that goes nowhere clicks. */
  const handOf = (
    found: PageNets,
    { net, frame, at, centre }: NetFrame & { readonly net: FaceNet },
    handle: Handle,
    grab: ScreenPoint,
    click: HandDrag['click'],
  ): HandDrag | null => {
    const { picked, frame: axes, falloff } = tools();
    const face = faceIndex(found.spec, net);
    if (picked === null || face === null) {
      return null;
    }
    const held: Held = {
      net,
      face,
      points: picked.nodes.map((node) => netPoint(net, node)),
      frame: wireFrame(axes, frame.axes),
      falloff,
      at: netPoint(net, at),
      centre: centre === null ? null : netPoint(net, centre),
    };
    return {
      kind: 'hand',
      before: found.spec,
      held,
      handle,
      frame,
      grab,
      last: grab,
      turn: 0,
      click,
      pointer: followFine(grab),
    };
  };

  /** Follows the pointer with the drag of the picked control points or of a slide. */
  const follow = (dragged: HandDrag | SlideDrag, input: PointerInput) => {
    const at = dragged.pointer.move(input.screen, input.fine);
    const share = input.fine ? FINE_SHARE : 1;
    if (dragged.kind === 'hand') {
      const step = draggedMotion(viewer, dragged, at, FLAT);
      drag = step.drag;
      const motion = step.motion === null ? null : stepped(step.motion, roundStep(pixel * share), share);
      // Up to the first step there is no change to take back.
      if (motion !== null && !(reached === null && isStill(motion))) {
        change(withMotion(dragged, motion));
        reached = { kind: 'hand', motion };
        showStroke(dragged, motion, false);
      }
      return;
    }
    const axis = screenPerMillimetre(project, dragged.frame, 0);
    if (axis !== null && Math.hypot(axis.x, axis.y) > 0) {
      const way = moveAlong(axis, dragged.grab, at) * dragged.perMillimetre;
      const value = heldValue(dragged.role.sets, onSteps(dragged.from + way, JOINT_STEP * share));
      change(withSlide(dragged.before, dragged.role, value));
      reached = { kind: 'slide', value };
      showSlide(dragged, value, false);
    }
  };
  /** Where the drag of the picked control points or of a slide got to, none before it changed something. */
  let reached:
    | { readonly kind: 'hand'; readonly motion: DraggedMotion }
    | { readonly kind: 'slide'; readonly value: number }
    | null = null;

  /** Whether the pointer went farther since the press than a click does. */
  let travelled = false;

  /** Picks what a click on the net hit: a control point, or the free ones of a line. */
  const click = ({ net, ...hit }: NetHit, toggle: boolean) => {
    const nodes = hit.kind === 'node' ? [hit.node] : freeOf(net, hit.line.nodes);
    pick(pickedAfter(tools().picked, net.face, nodes, toggle), toggle);
  };

  /** Ends the drag in progress, if one is: a stroke waits for its answer, a box picks what lies in it. */
  const endDrag = () => {
    const ended = drag;
    drag = null;
    if (ended === null) {
      return;
    }
    if (ended.kind === 'box') {
      const found = current();
      const far = Math.hypot(ended.to.x - ended.from.x, ended.to.y - ended.from.y) >= BOX_FROM_PX;
      const inside = far && found !== null ? boxed(project, found.report, ended) : null;
      const before = tools().picked;
      if (inside !== null) {
        pick(pickedAfter(before, inside.face, inside.nodes, ended.toggle), ended.toggle);
      } else if (!ended.toggle) {
        pick(null, false);
      }
    } else {
      if (reached !== null) {
        undecided = true;
        if (ended.kind === 'hand' && reached.kind === 'hand') {
          showStroke(ended, reached.motion, true);
        } else if (ended.kind === 'slide' && reached.kind === 'slide') {
          showSlide(ended, reached.value, true);
        }
      }
      reached = null;
      app.actions.setDragging(false);
      if (!travelled && ended.kind === 'hand' && ended.click !== null) {
        const { hit, input } = ended.click;
        if (hit === null && !input.toggle) {
          pick(null, false);
        } else if (hit !== null && !(hit.kind === 'node' && roleOf(hit.net, hit.node).kind !== 'free')) {
          click(hit, input.toggle);
        }
      }
    }
    viewer.requestPaint();
  };

  /** Puts the reported layers in the place of answered strokes, or takes a stroke back that the kernel cannot build. */
  const decide = () => {
    const state = app.store.getState();
    const spec = openSpec(state);
    const { mode } = state;
    const answered =
      mode.kind === 'editFeature' && (mode.draft.preview.status === 'shown' || mode.draft.preview.status === 'refused');
    if (drag !== null || spec === null || !answered) {
      return;
    }
    const error = failureOf(state);
    if (error !== null) {
      if (undecided) {
        undecided = false;
        dropValue();
        app.actions.undoDraft();
        app.actions.notify('error', { kind: 'moveTakenBack', error });
      }
      return;
    }
    undecided = false;
    const report = freeformReportOf(state);
    const summed = report === null ? null : settled(spec, report);
    if (summed !== null) {
      valued = valued === spec ? summed : valued;
      app.actions.settleDraft(summed);
    }
  };

  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode === previous.mode) {
      return;
    }
    const spec = openSpec(state);
    if (spec === null) {
      if (openSpec(previous) !== null) {
        drag = null;
        reached = null;
        undecided = false;
        last = null;
        dropValue();
        setHovered(null, null);
        setTools(PAGE_FREEFORM_TOOLS);
      }
      return;
    }
    // A stroke of a tool of the page, whose answer decides as that of a drag does.
    const before = openSpec(previous);
    undecided ||= drag === null && (spec.strokes?.length ?? 0) > (before?.strokes?.length ?? 0);
    if (spec !== valued && drag === null && ui.getState().handleValue !== null) {
      dropValue();
    }
    const report = freeformReportOf(state);
    const { picked } = tools();
    if (report !== null) {
      const net = pickedNet(report, picked);
      const was = last?.faces.find((face) => face.face === picked?.face);
      last = report;
      if (picked !== null && (net === null || (was !== undefined && was.counts.some((n, k) => n !== net.counts[k])))) {
        pick(null, false);
      }
    }
    viewer.requestPaint();
    // Not within the notification of the store, whose other listeners would hear of the later change first.
    queueMicrotask(decide);
  });
  const unsubscribeTools = ui.subscribe((state, previous) => {
    if (state.freeform !== previous.freeform || state.locale !== previous.locale) {
      viewer.requestPaint();
    }
  });

  /**
   * What of the nets and of the handles lies under the pointer: a handle goes first, but at the centre, where the control
   * points themselves are dragged.
   */
  const under = (
    found: PageNets,
    screen: ScreenPoint,
  ): { readonly hit: NetHit | null; readonly handle: Handle | null } => {
    const stood = standing(found.report);
    const handle =
      stood === null
        ? null
        : handleBesideCentre(project, stood.frame, handlesAt(project, stood, pixel), screen, KNOB_HIT_PX);
    return { hit: netHitAt(project, found.report, screen), handle };
  };

  /** The control point a click with Alt at `screen` makes the centre: any of the net with the picked ones. */
  const centreUnder = (screen: ScreenPoint): number | null => {
    const found = current();
    const net = found === null ? null : pickedNet(found.report, tools().picked);
    return net === null ? null : nodeUnder(project, net, screen);
  };
  // With Alt the view turns, but for a press that is the net's.
  viewer.setAltPressTaken((at) => centreUnder(at) !== null);

  /** Whether a press where nothing of the nets lies is for the active field of the page: an object it takes is there. */
  const forField = (found: PageNets, screen: ScreenPoint): boolean => {
    const hit = viewer.pick(screen);
    return hit !== null && !(hit.kind === 'face' && found.spec.faces.includes(hit.name));
  };

  /** Begins what a press on a control point or a line of a net does. */
  const pressNet = (found: PageNets, hit: NetHit, input: PointerInput) => {
    const { net } = hit;
    const role = hit.kind === 'node' ? roleOf(net, hit.node) : null;
    if (hit.kind === 'node' && role?.kind === 'slide') {
      drag = slideOf(found, net, hit.node, role, input.screen);
      return;
    }
    const nodes = hit.kind === 'node' ? [hit.node] : freeOf(net, hit.line.nodes);
    const { picked } = tools();
    const already = picked?.face === net.face && nodes.every((node) => picked.nodes.includes(node));
    if (input.toggle || !already) {
      click(hit, input.toggle);
    }
    const stood = input.toggle ? null : standing(found.report);
    const row = rowOf(net, tools().picked?.nodes ?? []);
    drag =
      stood === null
        ? null
        : handOf(found, stood, knobHandle(project, stood.frame, tools().frame, row, pixel), input.screen, null);
  };

  return {
    pointerDown(input) {
      const found = current();
      if (input.button !== PRIMARY_BUTTON || found === null) {
        return false;
      }
      const centre = input.behind ? centreUnder(input.screen) : null;
      if (centre !== null) {
        // On the centre itself it goes back to the middle.
        setTools({ centre: tools().centre === centre ? 'middle' : centre });
        viewer.requestPaint();
        return true;
      }
      travelled = false;
      const { hit, handle } = under(found, input.screen);
      const stood = standing(found.report);
      if (handle !== null && stood !== null) {
        drag = handOf(found, stood, handle, input.screen, { input, hit });
      } else if (hit !== null && !(hit.kind === 'line' && forField(found, input.screen))) {
        pressNet(found, hit, input);
      } else if (forField(found, input.screen)) {
        return false;
      } else {
        drag = { kind: 'box', from: input.screen, to: input.screen, toggle: input.toggle };
      }
      if (drag !== null && drag.kind !== 'box') {
        app.actions.setDragging(true);
      }
      setHovered(handle === null ? hit : null, handle);
      viewer.requestPaint();
      return true;
    },
    pointerMove(input) {
      if (drag === null) {
        const found = current();
        const { hit, handle } = found === null ? { hit: null, handle: null } : under(found, input.screen);
        const line = hit?.kind === 'line' && found !== null && forField(found, input.screen);
        setHovered(line || handle !== null ? null : hit, handle);
        return handle !== null || (hit !== null && !line);
      }
      if (drag.kind === 'box') {
        drag = { ...drag, to: input.screen };
        viewer.requestPaint();
      } else if (travelled || drag.kind === 'slide' || !staysClick(drag.grab, input.screen)) {
        // A press on a control point that slides is no click, so that it follows from the first pixel.
        travelled = true;
        follow(drag, input);
      }
      return true;
    },
    pointerUp() {
      const dragging = drag !== null;
      endDrag();
      return dragging;
    },
    pointerLeave() {
      endDrag();
      setHovered(null, null);
    },
    wheel: () => false,
    keyDown({ key }) {
      if (current() !== null && looksBack(key)) {
        app.actions.setCompared(true);
        return true;
      }
      const given = current() !== null && tools().picked !== null && key === ESCAPE_KEY;
      if (given) {
        pick(null, false);
      }
      return given;
    },
    keyUp({ key }) {
      if (looksBack(key)) {
        app.actions.setCompared(false);
      }
    },
    paint(overlay: OverlayContext) {
      const { picked, net, needles } = tools();
      const { mode } = app.store.getState();
      const spec = openSpec(app.store.getState());
      const report = spec === null ? null : (freeformReportOf(app.store.getState()) ?? (drag === null ? null : last));
      if (report === null || (mode.kind === 'editFeature' && mode.draft.compared === true)) {
        return;
      }
      if (needles) {
        const { locale } = ui.getState();
        paintNeedles(overlay, report, (distance, scale) =>
          translate(locale, scale === 1 ? 'freeform.farthest' : 'freeform.farthestScaled', {
            n0: formatRoundedEntry(locale, distance),
            n1: scale,
          }),
        );
      }
      if (net) {
        const stood = standing(report);
        const hand = drag?.kind === 'hand' ? drag : null;
        // The axes a drag began with stay while it lasts, as the drag is read in them.
        const at =
          stood === null || hand === null ? stood : { ...stood, frame: { ...stood.frame, axes: hand.frame.axes } };
        const shown = at === null ? [] : handlesAt((point) => overlay.project(point), at, overlay.pixel);
        paintNets(overlay, report, {
          picked,
          hovered,
          manipulator: at === null ? null : { shown, hovered: hotHandle, dragged: hand?.handle ?? null },
          box: drag?.kind === 'box' ? drag : null,
        });
      }
    },
    dragging: () => drag !== null,
    hoveredObject: () => null,
    dispose() {
      drag = null;
      app.actions.setDragging(false);
      dropValue();
      viewer.setAltPressTaken(null);
      stopPixel();
      unsubscribe();
      unsubscribeTools();
    },
  };
}
