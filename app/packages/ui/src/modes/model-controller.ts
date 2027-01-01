// The controllers of the model, of a feature's page and of a bug report: hovering emphasizes the object under the
// pointer (or, for a drawn debug value, tells the UI which of its shapes is under it); a click selects it (in the
// model, where a press and a move on a component of an assembly drags it by its mates), puts it into the page's active
// field, or marks it in the report. On a feature's page the marks of its lengths and angles, the connectors of a loft,
// the control points of an Edit Curve, the markers of the page (e.g. of the instances of a pattern) and the manipulator
// of its motion come first: their knobs and handles are dragged, those of the marks stepped by the wheel, the markers
// clicked.
import type { NameId } from '@purrametric/protocol';
import type { App, BugReporter } from '@purrametric/store';
import type { PickHit, PickKind } from '@purrametric/viewer/api';

import { componentDrag } from '../assembly/drag';
import { placedComponent } from '../assembly/shown';
import { fitsActiveField, pickableOnPage, pickIntoDraft } from '../features/pages';
import { openFeature, shapingFeature } from '../features/registry';
import { controlPointsController } from './control-points';
import { freeformNetsController } from './freeform-nets';
import { combinedHandles } from './handles';
import { connectorsController } from './loft-connectors';
import { marksController } from './parameter-marks';
import { manipulatorController } from './page-manipulator';
import { markersController } from './page-markers';
import { xrayNetController } from './xray-net';
import {
  type ControllerDependencies,
  hitName,
  type ModeController,
  type PointerInput,
  PRIMARY_BUTTON,
} from './controller';

/**
 * What can be picked in the model: what a click selects (a construction plane selects its plane feature, a construction
 * curve its helix), and the base planes, which the hover emphasizes and a right click offers to sketch on, though they
 * are values and cannot be selected.
 */
export const MODEL_PICKABLE: readonly PickKind[] = ['face', 'edge', 'vertex', 'region', 'plane', 'curve', 'basePlane'];

/**
 * What can be picked in the model while the session holds an assembly: what a part offers, and the placements of the
 * assembly, which stand for components of the assembly that is the model or are the context of a part edited in it.
 */
export const ASSEMBLY_PICKABLE: readonly PickKind[] = [...MODEL_PICKABLE, 'placement'];

/**
 * The name a hit stands for in the model: that of the object hit, and for a placement of the assembly that is the model
 * the component of the root it belongs to (see `hitName`, `placedComponent`).
 */
function pickedName(app: App, hit: PickHit | null): NameId | null {
  return hit?.kind === 'placement' ? placedComponent(app.store.getState().assembly, hit.placement) : hitName(hit);
}

/** Hovering, shared by the controllers: of what is under the pointer and `fits`, by default everything. */
function hoverController(
  { app, ui, viewer }: ControllerDependencies,
  pickable: () => readonly PickKind[],
  fits: (hit: PickHit) => boolean = () => true,
) {
  return {
    pickable,
    pointerMove(input: PointerInput) {
      const under = viewer.pick(input.screen);
      const hit = under !== null && fits(under) ? under : null;
      app.actions.setHover(pickedName(app, hit));
      const plane = hit?.kind === 'basePlane' ? hit.plane : null;
      if (ui.getState().hoverPlane !== plane) {
        ui.setState({ hoverPlane: plane });
      }
      const debug = hit?.kind === 'debug' ? { hit, at: input.screen } : null;
      if (debug !== null || ui.getState().debugHover !== null) {
        ui.setState({ debugHover: debug });
      }
    },
    pointerUp() {},
    doubleClick() {},
    pointerLeave() {
      app.actions.setHover(null);
      ui.setState({ hoverPlane: null, debugHover: null });
    },
    wheel: () => false,
    keyDown: () => false,
    paint() {},
    dispose() {},
  };
}

/**
 * The model: a click selects the object under the pointer (a component of an assembly that is the model), with a
 * modifier it toggles it, on empty space it clears the selection. A press on a component of an assembly that is the
 * model and a move drags it by its mates (see `componentDrag`). A double click opens the feature that shaped the
 * object under the pointer as a double click on its row in the tree does (see `shapingFeature`): that of a Face, the
 * plane or the curve of a construction feature; on any other object it does nothing. The control points the X-Ray
 * draws lie in front of the model: a press on one picks it there instead (see `xrayNetController`), and Escape lets go
 * of it.
 *
 * # Preconditions
 * None.
 */
export function modelController(dependencies: ControllerDependencies): ModeController {
  const { app, ui, viewer } = dependencies;
  const hover = hoverController(dependencies, () =>
    app.store.getState().assembly === null ? MODEL_PICKABLE : ASSEMBLY_PICKABLE,
  );
  const drag = componentDrag(app, viewer);
  const net = xrayNetController(dependencies);
  return {
    ...hover,
    pointerDown(input) {
      if (input.button !== PRIMARY_BUTTON || net.pointerDown(input)) {
        return;
      }
      const hit = viewer.pick(input.screen);
      const name = pickedName(app, hit);
      if (name === null) {
        if (!input.toggle) {
          app.actions.select([]);
        }
      } else if (input.toggle) {
        app.actions.toggleSelected(name);
      } else {
        app.actions.select([name]);
      }
      drag.press(input.toggle ? null : hit, input.screen);
    },
    pointerMove(input) {
      if (drag.move(input.screen)) {
        return;
      }
      if (net.pointerMove(input)) {
        hover.pointerLeave();
      } else {
        hover.pointerMove(input);
      }
    },
    pointerUp() {
      drag.release();
    },
    doubleClick(input) {
      if (net.pointerMove(input)) {
        return;
      }
      const name = pickedName(app, viewer.pick(input.screen));
      const feature = name === null ? null : shapingFeature(app.store.getState(), name);
      if (feature !== null) {
        openFeature(app, ui, feature);
      }
    },
    pointerLeave() {
      drag.release();
      net.pointerLeave();
      hover.pointerLeave();
    },
    keyDown({ key }) {
      if (key !== 'Escape' || ui.getState().pickedControlPoint === null) {
        return false;
      }
      ui.setState({ pickedControlPoint: null });
      return true;
    },
    paint: (overlay) => net.paint(overlay),
    dispose() {
      net.dispose();
    },
  };
}

/**
 * A feature's page: a press on the knob of a mark drags its value, the wheel over it steps it (see `marksController`);
 * a press on the knob of a connector of a loft slides it along its section (see `connectorsController`); a press on a
 * control point of an Edit Curve or on an arrow of its axes drags it (see `controlPointsController`); a press on a
 * control point or a line of the net of a Freeform picks and drags it, one beside the net draws a box that picks (see
 * `freeformNetsController`); a press on
 * a marker of the page changes the draft as the marker says, e.g. skips an instance of a pattern (see
 * `markersController`); a press on a handle of the manipulator of a motion drags it (see `manipulatorController`), after
 * the knobs, which are smaller and lie in front of it; elsewhere a click puts the object under the pointer into the
 * active selection field, or takes it out; an object the field does not take is not hovered. While a handle has the
 * pointer, the hovered object is the one it stands for, if any.
 *
 * # Preconditions
 * The mode is `editFeature`.
 */
export function featureController(dependencies: ControllerDependencies): ModeController {
  const { app, ui, viewer } = dependencies;
  // A debug value or a placement is no object a field takes; the page lets the viewer pick no placement.
  const hover = hoverController(
    dependencies,
    () => pickableOnPage(app, ui),
    (hit) => hit.kind === 'debug' || hit.kind === 'placement' || fitsActiveField(app, ui, hit),
  );
  const marks = combinedHandles([
    marksController(dependencies),
    connectorsController(dependencies),
    controlPointsController(dependencies),
    freeformNetsController(dependencies),
    markersController(dependencies),
    manipulatorController(dependencies),
  ]);
  return {
    ...hover,
    pointerMove(input) {
      if (marks.pointerMove(input)) {
        // The handle is in front of the model: nothing of the model is under the pointer, only what it stands for.
        hover.pointerLeave();
        app.actions.setHover(marks.hoveredObject());
      } else {
        hover.pointerMove(input);
      }
    },
    pointerUp() {
      marks.pointerUp();
    },
    pointerLeave() {
      marks.pointerLeave();
      hover.pointerLeave();
    },
    wheel: (input) => marks.wheel(input),
    keyDown: (input) => marks.keyDown?.(input) ?? false,
    keyUp: (input) => marks.keyUp?.(input),
    paint: (overlay) => marks.paint(overlay),
    dispose() {
      marks.dispose();
    },
    pointerDown(input) {
      if (input.button !== PRIMARY_BUTTON || marks.pointerDown(input)) {
        return;
      }
      const hit = viewer.pick(input.screen);
      // The page lets the viewer pick only the kinds of its active field, never a debug value or a placement.
      if (hit !== null && hit.kind !== 'debug' && hit.kind !== 'placement') {
        pickIntoDraft(app, ui, hit);
      }
    },
  };
}

/** What a bug report can mark: the objects of the model with a name, not regions or base planes. */
export const REPORT_PICKABLE: readonly PickKind[] = ['face', 'edge', 'vertex'];

/**
 * A bug report while its form is open, in any mode: a click marks the face, edge or vertex under the pointer in the
 * report, or takes the mark away; the mode's own selection and fields stay as they are.
 *
 * # Preconditions
 * The form of the report is open.
 */
export function bugReportController(dependencies: ControllerDependencies, reporter: BugReporter): ModeController {
  const { viewer } = dependencies;
  return {
    ...hoverController(dependencies, () => REPORT_PICKABLE),
    pointerDown(input) {
      if (input.button !== PRIMARY_BUTTON) {
        return;
      }
      const hit = viewer.pick(input.screen);
      if (hit?.kind === 'face' || hit?.kind === 'edge' || hit?.kind === 'vertex') {
        reporter.actions.toggleObject(hit.name, hit.kind);
      }
    },
  };
}
