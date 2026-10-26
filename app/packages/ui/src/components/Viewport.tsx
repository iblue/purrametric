// The 3D view with what floats over it: the buttons of the view (HUD), OK and Cancel of the open page or sketch, the
// messages, the badge of a running request, the editor of a dimension and the request log. The viewport creates the
// viewer on its canvases, feeds it the model views, and passes pointer and key events to the controller of the mode.
import { fullModelView, VIEW_KINDS, viewChoice } from '@purrametric/store';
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
import { VIEW_MENU } from '../commands/registry';
import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { withFeature } from '../features/registry';
import { createController } from '../modes/create-controller';
import type { ModeController, PointerInput } from '../modes/controller';
import { sketchLabels } from '../modes/sketch/labels';
import { basePlanesForViewer, frameForViewer } from '../viewer-values';
import { BusyBadge } from './BusyBadge';
import { CommandButton } from './CommandButton';
import { ConnectionBanner } from './ConnectionBanner';
import { DimensionEditor } from './DimensionEditor';
import { RequestLog } from './RequestLog';
import { Toasts } from './Toasts';
import { useCommandContext } from './use-commands';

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
    created.enableNavigation();
    const views = app.store.getState().views;
    for (const kind of VIEW_KINDS) {
      created.applyModelView(fullModelView(kind, views[kind]));
    }
    const unsubscribe = app.onModelView((view) => created.applyModelView(view));
    const observer = new ResizeObserver(() => created.resize());
    observer.observe(model);
    created.showStandardView('isometric');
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
  const { app } = useUiContext();
  const mode = useAppState((state) => state.mode);
  const selection = useAppState((state) => state.selection);
  const hover = useAppState((state) => state.hover);
  const connection = useAppState((state) => state.connection);
  const basePlanesShown = useUi((state) => state.basePlanesShown);
  const errorObjects = useMemo(() => {
    if (mode.kind !== 'editFeature' || mode.draft.preview.status !== 'shown') {
      return [];
    }
    const status = mode.draft.preview.feature?.status;
    return status?.type === 'failed' ? status.error.objects : [];
  }, [mode]);
  useEffect(() => {
    viewer?.setVisibility(viewChoice(mode));
  }, [viewer, mode]);
  useEffect(() => {
    const sets: EmphasisSet[] = [
      { emphasis: 'selected', names: [...selection] },
      { emphasis: 'error', names: [...errorObjects] },
      { emphasis: 'hover', names: hover === null ? [] : [hover] },
    ];
    viewer?.setEmphasis(sets);
  }, [viewer, selection, hover, errorObjects]);
  useEffect(() => {
    const planes = connection.status === 'ready' ? connection.basePlanes : [];
    viewer?.setBasePlanes(basePlanesShown && mode.kind !== 'sketch' ? basePlanesForViewer(planes) : []);
  }, [viewer, connection, basePlanesShown, mode.kind]);
  const sketchFeature = mode.kind === 'sketch' ? mode.feature : null;
  useEffect(() => {
    const frame = app.store.getState().sketch?.frame;
    if (viewer && sketchFeature !== null && frame) {
      viewer.lookAt(frameForViewer(frame));
    }
  }, [viewer, sketchFeature, app]);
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
  const { app, ui } = useUiContext();
  const modeKind = useAppState((state) => state.mode.kind);
  const controller = useRef<ModeController | null>(null);
  useEffect(() => {
    if (!viewer) {
      return;
    }
    const created = createController(modeKind, {
      app,
      ui,
      viewer,
      labels: () => sketchLabels(ui.getState().locale),
    });
    controller.current = created;
    const removeOverlay = viewer.addOverlay((overlay) => created.paint(overlay));
    let pickable: readonly PickKind[] = created.pickable();
    viewer.setPickable(pickable);
    const updatePickable = () => {
      const next = created.pickable();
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
  }, [viewer, modeKind, app, ui]);
  return controller;
}

/** Passes keys to the controller first, then to the shortcuts of the commands. */
function useKeyboard(controller: RefObject<ModeController | null>) {
  const { app, ui, environment } = useUiContext();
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
      if (handled || runShortcut(event, currentCommandContext(app, ui, environment))) {
        event.preventDefault();
      }
    };
    window.addEventListener('keydown', listener);
    return () => window.removeEventListener('keydown', listener);
  }, [app, ui, environment, controller]);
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
    </div>
  );
}

/** The viewport. */
export function Viewport() {
  const t = useTranslate();
  const { ui, createViewer } = useUiContext();
  const [model, setModel] = useState<HTMLCanvasElement | null>(null);
  const [overlay, setOverlay] = useState<HTMLCanvasElement | null>(null);
  const viewer = useViewer(model, overlay);
  const controller = useController(viewer);
  useViewerState(viewer);
  useKeyboard(controller);
  const logOpen = useUi((state) => state.logOpen);
  return (
    <section className="viewport" aria-label={t('viewport.label')}>
      <canvas className="gl" ref={setModel} />
      <canvas
        className="overlay"
        ref={setOverlay}
        onPointerDown={(event) => controller.current?.pointerDown(pointerInput(event))}
        onPointerMove={(event) => controller.current?.pointerMove(pointerInput(event))}
        onPointerUp={(event) => controller.current?.pointerUp(pointerInput(event))}
        onPointerLeave={() => controller.current?.pointerLeave()}
        onDoubleClick={(event) => controller.current?.doubleClick(pointerInput(event))}
        onContextMenu={(event) => {
          event.preventDefault();
          ui.setState({ menu: { at: { x: event.clientX, y: event.clientY }, commands: VIEW_MENU } });
        }}
      />
      {!createViewer && <div className="viewport-missing">{t('viewport.missing')}</div>}
      <Hud />
      <Confirm />
      <ConnectionBanner />
      <Toasts />
      <BusyBadge />
      <DimensionEditor />
      {logOpen && <RequestLog />}
    </section>
  );
}
