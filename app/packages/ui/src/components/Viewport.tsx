// The 3D view with what floats over it: the buttons of the view (HUD), OK and Cancel of the open page or sketch, the
// messages, the badge of a running request, the editor of a dimension and the request log. The viewport creates the
// viewer on its canvases, feeds it the model views, and passes pointer and key events to the controller of the mode.
import { fullModelView, hoveredObjects, shownAnswer, VIEW_KINDS, viewChoice } from '@purrametric/store';
import type { EmphasisSet, PickKind, Viewer } from '@purrametric/viewer/api';
import {
  type MouseEvent as ReactMouseEvent,
  type PointerEvent as ReactPointerEvent,
  type RefObject,
  useEffect,
  useMemo,
  useRef,
  useState,
} from 'react';

import { currentCommandContext, runShortcut } from '../commands/current-context';
import { PLANE_MENU, VIEW_MENU } from '../commands/registry';
import { useAppState, useBugReporterState, useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { withFeature } from '../features/registry';
import { canSketchOn } from '../features/sketch-feature';
import { createController } from '../modes/create-controller';
import type { ModeController, PointerInput } from '../modes/controller';
import { bugReportController } from '../modes/model-controller';
import { sketchLabels } from '../modes/sketch/labels';
import { BusyBadge } from './BusyBadge';
import { CommandButton } from './CommandButton';
import { ConnectionBanner } from './ConnectionBanner';
import { DebugHoverCard } from './DebugHoverCard';
import { useShownDebugValues } from './debug-values';
import { DimensionEditor } from './DimensionEditor';
import { RequestLog } from './RequestLog';
import { Toasts } from './Toasts';
import { useCommandContext } from './use-commands';
import { forgetCamera, restoredSketchOpened } from '../view-memory';

/** Whether a key event belongs to a text field, where keys are typed and are no commands. */
function typing(target: EventTarget | null): boolean {
  return (
    target instanceof HTMLInputElement || target instanceof HTMLTextAreaElement || target instanceof HTMLSelectElement
  );
}

/** The pointer input of a pointer event, relative to the canvas. */
function pointerInput(event: ReactPointerEvent | ReactMouseEvent): PointerInput {
  const rect = event.currentTarget.getBoundingClientRect();
  return {
    screen: { x: event.clientX - rect.left, y: event.clientY - rect.top },
    button: event.button,
    toggle: event.ctrlKey || event.metaKey || event.shiftKey,
  };
}

/** Creates the viewer and keeps it fed with the model views; the UI's state holds it while it lives. */
function useViewer(model: HTMLCanvasElement | null, overlay: HTMLCanvasElement | null): Viewer | null {
  const { app, ui, createViewer } = useUiContext();
  useEffect(() => {
    if (!createViewer || !model || !overlay) {
      return;
    }
    const created = createViewer({ model, overlay });
    if (!created) {
      ui.setState({ viewerUnavailable: true });
      return;
    }
    created.enableNavigation();
    const views = app.store.getState().views;
    for (const kind of VIEW_KINDS) {
      created.applyModelView(fullModelView(kind, views[kind]));
    }
    const unsubscribe = app.onModelView((view) => created.applyModelView(view));
    // The viewer measures its canvases only when told to; the layout decides their size.
    const observer = new ResizeObserver(() => created.resize());
    observer.observe(model);
    // After a reload the view starts where it was; otherwise isometric.
    const restored = ui.getState().restoring?.camera ?? null;
    if (restored === null) {
      created.showStandardView('isometric');
    } else {
      created.setCamera(restored);
      forgetCamera(ui);
    }
    ui.setState({ viewer: created });
    return () => {
      unsubscribe();
      observer.disconnect();
      ui.setState({ viewer: null });
      created.dispose();
    };
  }, [app, ui, createViewer, model, overlay]);
  return useUi((state) => state.viewer);
}

/** Keeps what the viewer shows in step with the state: views, emphasis, base planes, the open sketch's plane. */
function useViewerState(viewer: Viewer | null) {
  const { app, ui } = useUiContext();
  const mode = useAppState((state) => state.mode);
  const applied = useAppState((state) => state.selection);
  // While a bug report is open, the objects it marks are shown as selected instead of the selection of the mode.
  const report = useBugReporterState();
  const selection = useMemo(
    () => (report?.open === true ? report.objects.map((o) => o.name) : applied),
    [report, applied],
  );
  const hover = useAppState((state) => state.hover);
  const views = useAppState((state) => state.views);
  const part = useAppState((state) => state.part);
  const names = useAppState((state) => state.names);
  // A hovered feature or body (e.g. a row of the tree) stands for the objects it consists of.
  const hovered = useMemo(() => hoveredObjects({ hover, views, part, mode, names }), [hover, views, part, mode, names]);
  const connection = useAppState((state) => state.connection);
  const basePlanesShown = useUi((state) => state.basePlanesShown);
  const hoverPlane = useUi((state) => state.hoverPlane);
  const errorObjects = useMemo(() => {
    const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
    if (answer?.status !== 'shown') {
      return [];
    }
    const status = answer.feature?.status;
    return status?.type === 'failed' ? status.error.objects : [];
  }, [mode]);
  useEffect(() => {
    viewer?.setVisibility(viewChoice(mode));
  }, [viewer, mode]);
  const placedOn = useMemo(() => {
    const spec = mode.kind === 'editFeature' ? mode.draft.spec : null;
    return spec?.type === 'sketch' && spec.placement.type === 'base' ? [spec.placement.plane] : [];
  }, [mode]);
  useEffect(() => {
    const sets: EmphasisSet[] = [
      { emphasis: 'selected', names: [...selection], basePlanes: placedOn },
      { emphasis: 'error', names: [...errorObjects] },
      { emphasis: 'hover', names: hovered, basePlanes: hoverPlane === null ? [] : [hoverPlane] },
    ];
    viewer?.setEmphasis(sets);
  }, [viewer, selection, hovered, hoverPlane, errorObjects, placedOn]);
  useEffect(() => {
    const planes = connection.status === 'ready' ? connection.basePlanes : [];
    viewer?.setBasePlanes(basePlanesShown && mode.kind !== 'sketch' ? planes : []);
  }, [viewer, connection, basePlanesShown, mode.kind]);
  const t = useTranslate();
  useEffect(() => {
    viewer?.setAxisLabels([t('axis.x'), t('axis.y'), t('axis.z')]);
  }, [viewer, t]);
  // In the sketcher the sketch draws its own origin (see the sketch painter), in the sketch's frame.
  const originShown = useUi((state) => state.originShown);
  useEffect(() => {
    viewer?.setOriginShown(originShown && mode.kind !== 'sketch');
  }, [viewer, originShown, mode.kind]);
  const sketchFeature = mode.kind === 'sketch' ? mode.feature : null;
  useEffect(() => {
    const frame = app.store.getState().sketch?.frame;
    // A sketch opened again after a reload keeps the camera where it was.
    if (viewer && sketchFeature !== null && frame && !restoredSketchOpened(app.store.getState(), ui)) {
      viewer.lookAt(frame);
    }
  }, [viewer, sketchFeature, app, ui]);
}

/**
 * Keeps the debug values in the view (the variables the debugger draws and the inspected object), and hides the model
 * while the Debug tab asks so.
 */
function useDebugDrawing(viewer: Viewer | null) {
  const values = useShownDebugValues();
  const modelHidden = useUi((state) => state.commandTab === 'debug' && state.debugModelHidden);
  useEffect(() => {
    viewer?.setDebug(values);
  }, [viewer, values]);
  useEffect(() => {
    viewer?.setModelShown(!modelHidden);
  }, [viewer, modelHidden]);
}

/** Whether two lists of pick kinds are the same. */
function samePickable(a: readonly PickKind[], b: readonly PickKind[]): boolean {
  return a.length === b.length && a.every((kind, i) => kind === b[i]);
}

/**
 * Creates the controller of the mode with its overlay, and keeps what the viewer lets the user pick in step with it.
 * The controller lives in a ref: it is used by event handlers, never for rendering.
 */
function useController(viewer: Viewer | null): RefObject<ModeController | null> {
  const { app, ui, bugReporter } = useUiContext();
  const modeKind = useAppState((state) => state.mode.kind);
  // While the form of a bug report is open, a click marks objects in the report instead of acting in the mode.
  const reporting = useBugReporterState()?.open ?? false;
  const controller = useRef<ModeController | null>(null);
  useEffect(() => {
    if (!viewer) {
      return;
    }
    const dependencies = { app, ui, viewer, labels: () => sketchLabels(ui.getState().locale) };
    const created =
      reporting && bugReporter !== null
        ? bugReportController(dependencies, bugReporter)
        : createController(modeKind, dependencies);
    controller.current = created;
    const removeOverlay = viewer.addOverlay((overlay) => created.paint(overlay));
    // On the Debug tab the drawn debug values are pickable too, so that hovering one tells what it is.
    const kinds = (): readonly PickKind[] =>
      ui.getState().commandTab === 'debug' ? [...created.pickable(), 'debug'] : created.pickable();
    let pickable: readonly PickKind[] = kinds();
    viewer.setPickable(pickable);
    const updatePickable = () => {
      const next = kinds();
      if (!samePickable(next, pickable)) {
        pickable = next;
        viewer.setPickable(next);
      }
    };
    const unsubscribeApp = app.store.subscribe(updatePickable);
    const unsubscribeUi = ui.subscribe(updatePickable);
    viewer.requestRender();
    return () => {
      unsubscribeApp();
      unsubscribeUi();
      removeOverlay();
      created.dispose();
      controller.current = null;
    };
  }, [viewer, modeKind, app, ui, reporting, bugReporter]);
  return controller;
}

/** Passes keys to the controller first, then to the shortcuts of the commands. */
function useKeyboard(controller: RefObject<ModeController | null>) {
  const { app, ui, environment, debugger: debug, partTests, bugReporter } = useUiContext();
  useEffect(() => {
    const listener = (event: KeyboardEvent) => {
      if (typing(event.target) || ui.getState().dimension) {
        return;
      }
      if (event.key === 'Escape' && ui.getState().menu) {
        ui.setState({ menu: null });
        return;
      }
      const plain = !event.ctrlKey && !event.metaKey && !event.altKey;
      const handled = plain && (controller.current?.keyDown({ key: event.key }) ?? false);
      if (handled || runShortcut(event, currentCommandContext(app, ui, environment, debug, partTests, bugReporter))) {
        event.preventDefault();
      }
    };
    window.addEventListener('keydown', listener);
    return () => window.removeEventListener('keydown', listener);
  }, [app, ui, environment, debug, partTests, bugReporter, controller]);
}

/** OK and Cancel of the open page or sketch, at the corner of the view. */
function Confirm() {
  const t = useTranslate();
  const { app } = useUiContext();
  const mode = useAppState((state) => state.mode);
  if (mode.kind === 'model') {
    return null;
  }
  const sketching = mode.kind === 'sketch';
  const complete = mode.kind !== 'editFeature' || withFeature(mode.draft.spec, (module, spec) => module.complete(spec));
  return (
    <div className="confirm">
      <button
        className="cc-btn ok"
        title={t(sketching ? 'command.finishSketch' : 'common.ok')}
        aria-label={t(sketching ? 'command.finishSketch' : 'common.ok')}
        disabled={!complete}
        onClick={() => void (sketching ? app.actions.finishSketch() : app.actions.commitFeature())}
      >
        <Icon name={sketching ? 'exitSketch' : 'ok'} />
      </button>
      <button
        className="cc-btn"
        title={t(sketching ? 'command.cancelSketch' : 'common.cancel')}
        aria-label={t(sketching ? 'command.cancelSketch' : 'common.cancel')}
        onClick={() => void (sketching ? app.actions.cancelSketch() : app.actions.cancelFeature())}
      >
        <Icon name="cancel" />
      </button>
    </div>
  );
}

/** The buttons of the view. */
function Hud() {
  const context = useCommandContext();
  const [views, setViews] = useState(false);
  return (
    <div className="hud">
      <CommandButton id="fit" context={context} look="hud" />
      <CommandButton id="normalTo" context={context} look="hud" />
      <button
        className={`hud-btn${views ? ' active' : ''}`}
        title={context.t('view.orientation')}
        aria-label={context.t('view.orientation')}
        aria-expanded={views}
        disabled={context.viewer === null}
        onClick={() => setViews(!views)}
      >
        <Icon name="views" />
      </button>
      {views &&
        VIEW_MENU.filter((id) => id.startsWith('view.')).map((id) => (
          <span key={id} onClick={() => setViews(false)}>
            <CommandButton id={id} context={context} look="hud" />
          </span>
        ))}
      <CommandButton id="basePlanes" context={context} look="hud" />
      <CommandButton id="origin" context={context} look="hud" />
    </div>
  );
}

/**
 * How far in pixels the pointer may move between pressing and releasing the right button for the release to open the
 * context menu; farther, the right button pans the view. As far as a press on a point may shake before it drags.
 */
export const MENU_CLICK_PX = 3;

/** The right mouse button, which pans the view and opens the context menu. */
const SECONDARY_BUTTON = 2;

/**
 * Opens the context menu of the view on a release of the right button that did not move: the viewer's navigation
 * pans with a right drag and suppresses the browser's context menu on the overlay. Opened in the model on a base plane
 * or a planar face, the menu offers a sketch on it first; a face it is opened on becomes the selection, as a feature
 * does in the tree.
 */
function useContextMenu(viewer: Viewer | null) {
  const { app, ui } = useUiContext();
  const pressed = useRef<{ readonly x: number; readonly y: number } | null>(null);
  return {
    down(event: ReactPointerEvent) {
      if (event.button === SECONDARY_BUTTON) {
        pressed.current = { x: event.clientX, y: event.clientY };
      }
    },
    up(event: ReactPointerEvent) {
      const start = pressed.current;
      if (event.button !== SECONDARY_BUTTON || !start) {
        return;
      }
      pressed.current = null;
      if (Math.hypot(event.clientX - start.x, event.clientY - start.y) > MENU_CLICK_PX) {
        return;
      }
      const state = app.store.getState();
      const hit = state.mode.kind === 'model' ? (viewer?.pick(pointerInput(event).screen) ?? null) : null;
      const target = hit !== null && canSketchOn(state, hit) ? hit : null;
      if (target?.kind === 'face') {
        app.actions.select([target.name]);
      }
      ui.setState({
        menu: { at: { x: event.clientX, y: event.clientY }, commands: target ? PLANE_MENU : VIEW_MENU, target },
      });
    },
  };
}

/** The viewport. */
export function Viewport() {
  const t = useTranslate();
  const { createViewer } = useUiContext();
  const unavailable = useUi((state) => state.viewerUnavailable);
  const [model, setModel] = useState<HTMLCanvasElement | null>(null);
  const [overlay, setOverlay] = useState<HTMLCanvasElement | null>(null);
  const viewer = useViewer(model, overlay);
  const menu = useContextMenu(viewer);
  const controller = useController(viewer);
  useViewerState(viewer);
  useDebugDrawing(viewer);
  useKeyboard(controller);
  const logOpen = useUi((state) => state.logOpen);
  return (
    <section className="viewport" aria-label={t('viewport.label')}>
      <canvas className="gl" ref={setModel} />
      <canvas
        className="overlay"
        ref={setOverlay}
        onPointerDown={(event) => {
          menu.down(event);
          controller.current?.pointerDown(pointerInput(event));
        }}
        onPointerMove={(event) => controller.current?.pointerMove(pointerInput(event))}
        onPointerUp={(event) => {
          controller.current?.pointerUp(pointerInput(event));
          menu.up(event);
        }}
        onPointerLeave={() => controller.current?.pointerLeave()}
        onDoubleClick={(event) => controller.current?.doubleClick(pointerInput(event))}
        onContextMenu={(event) => event.preventDefault()}
      />
      {!createViewer && <div className="viewport-missing">{t('viewport.missing')}</div>}
      {unavailable && <div className="viewport-missing">{t('viewport.unavailable')}</div>}
      <Hud />
      <Confirm />
      <ConnectionBanner />
      <Toasts />
      <BusyBadge />
      <DebugHoverCard />
      <DimensionEditor />
      {logOpen && <RequestLog />}
    </section>
  );
}
