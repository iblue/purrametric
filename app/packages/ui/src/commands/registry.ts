// The registry of commands, and the tabs of the command toolbar that list them. Commands act on the state of the
// application through the store's actions; none talks to the kernel itself.
import type { DerivationKindSpec, FeatureView, Revived } from '@purrametric/protocol';
import { type AppState, isReady, type Op, viewObjects } from '@purrametric/store';

import { newExtrude } from '../features/extrude-feature';
import { newBoolean } from '../features/boolean-feature';
import { newFillet } from '../features/fillet-feature';
import { openFeaturePage } from '../features/pages';
import { newSketch } from '../features/sketch-feature';
import type { MessageKey } from '../i18n/i18n';
import type { IconName } from '../icons';
import { CONSTRAINT_KINDS, type ConstraintKind, constraintOps } from '../modes/sketch/constraints';
import { OFFSET_PAGE, offsetDraft } from '../modes/sketch/dimensions';
import { derivationOps, derivationSources, deletionOps } from '../modes/sketch/selection-ops';
import { lookupSketch } from '../modes/sketch/sketch-model';
import type { SketchToolId } from '../modes/sketch/tools';
import type { CommandTab } from '../ui-store';
import { type Command, type CommandContext, ctrl, DELETE_KEY, key, type Shortcut } from './command';

/** Step out: Shift with the key of step into, as in common debuggers. */
const STEP_OUT_SHORTCUT: Shortcut = { key: 'f11', ctrl: false, shift: true };

/**
 * The extension of part files. The content is the kernel's own format; the extension only lets the file dialog offer
 * the user's parts.
 */
export const PART_FILE_EXTENSION = '.purr';

/** The standard views of the view menu and the HUD, in this order. */
const STANDARD_VIEWS = ['front', 'top', 'right', 'isometric'] as const;

/** The commands that turn the view to a standard view, in the order of `STANDARD_VIEWS`. */
export const STANDARD_VIEW_COMMANDS: readonly string[] = STANDARD_VIEWS.map((view) => `view.${view}`);

/** A command with defaults for what it leaves out. */
function command(
  definition: Pick<Command, 'id' | 'icon' | 'label' | 'tip' | 'run'> &
    Partial<Pick<Command, 'enabled' | 'active'>> & { readonly shortcut?: Shortcut },
): Command {
  return {
    shortcut: definition.shortcut ?? null,
    enabled: () => true,
    active: () => false,
    ...definition,
  };
}

/** Whether the model is shown with no page or sketch open, and the kernel ready. */
function inModel({ state }: CommandContext): boolean {
  return isReady(state) && state.mode.kind === 'model';
}

/** Whether a sketch is open. */
function inSketch({ state }: CommandContext): boolean {
  return state.mode.kind === 'sketch' && state.sketch !== null;
}

/** Whether the applied part has a body. */
function hasBody(state: AppState): boolean {
  return state.views.Main.bodies.length > 0;
}

/** The selected feature with its position, if exactly one feature is selected. */
export function selectedFeature(
  state: AppState,
): { readonly feature: Revived<FeatureView>; readonly index: number } | null {
  const [name] = state.selection;
  if (state.selection.length !== 1 || name === undefined || !state.part) {
    return null;
  }
  const index = state.part.features.findIndex((feature) => feature.name === name);
  const feature = state.part.features[index];
  return feature ? { feature, index } : null;
}

const FILE_COMMANDS: readonly Command[] = [
  command({
    id: 'newPart',
    icon: 'new',
    label: 'command.newPart',
    tip: 'tip.newPart',
    enabled: inModel,
    run({ app, environment, t }) {
      if (environment.confirm(t('confirm.newPart'))) {
        void app.actions.newPart();
      }
    },
  }),
  command({
    id: 'openPart',
    icon: 'open',
    label: 'command.openPart',
    tip: 'tip.openPart',
    shortcut: ctrl('o'),
    enabled: inModel,
    run({ app, environment }) {
      void environment.openFile().then((opened) => {
        switch (opened.kind) {
          case 'read':
            return app.actions.openPart(opened.content);
          case 'unreadable':
            app.actions.notify('error', { kind: 'fileUnreadable' });
            return undefined;
          case 'cancelled':
            return undefined;
        }
      });
    },
  }),
  command({
    id: 'savePart',
    icon: 'save',
    label: 'command.savePart',
    tip: 'tip.savePart',
    shortcut: ctrl('s'),
    enabled: inModel,
    run({ app, environment, t }) {
      void app.actions.savePart().then((content) => {
        if (content !== null) {
          environment.saveFile(content, `${t('file.defaultName')}${PART_FILE_EXTENSION}`);
        }
      });
    },
  }),
  command({
    id: 'undo',
    icon: 'undo',
    label: 'command.undo',
    tip: 'tip.undo',
    shortcut: ctrl('z'),
    enabled: (context) =>
      inSketch(context) ? (context.state.sketch?.canUndo ?? false) : inModel(context) && !!context.state.part?.canUndo,
    run: ({ app, state }) => void (state.mode.kind === 'sketch' ? app.actions.undoSketch() : app.actions.undo()),
  }),
  command({
    id: 'redo',
    icon: 'redo',
    label: 'command.redo',
    tip: 'tip.redo',
    shortcut: ctrl('y'),
    enabled: (context) =>
      inSketch(context) ? (context.state.sketch?.canRedo ?? false) : inModel(context) && !!context.state.part?.canRedo,
    run: ({ app, state }) => void (state.mode.kind === 'sketch' ? app.actions.redoSketch() : app.actions.redo()),
  }),
  command({
    id: 'bugReport',
    icon: 'bugReport',
    label: 'command.bugReport',
    tip: 'tip.bugReport',
    shortcut: ctrl('b', true),
    enabled: ({ bugReporter }) => bugReporter !== null,
    run: ({ bugReporter }) => bugReporter?.actions.open(),
  }),
  command({
    id: 'requestLog',
    icon: 'log',
    label: 'command.requestLog',
    tip: 'tip.requestLog',
    active: ({ uiState }) => uiState.logOpen,
    run: ({ ui, uiState }) => ui.setState({ logOpen: !uiState.logOpen }),
  }),
];

const FEATURE_COMMANDS: readonly Command[] = [
  command({
    id: 'sketch',
    icon: 'sketch',
    label: 'command.sketch',
    tip: 'tip.sketch',
    shortcut: key('s'),
    enabled: inModel,
    run: ({ app, ui, state, uiState }) =>
      openFeaturePage(app, ui, newSketch(state, uiState.menu?.target ?? null), null),
  }),
  command({
    id: 'extrude',
    icon: 'extrude',
    label: 'command.extrude',
    tip: 'tip.extrude',
    shortcut: key('e'),
    enabled: inModel,
    run: ({ app, ui, state }) => openFeaturePage(app, ui, newExtrude(state, 'newBody'), null),
  }),
  command({
    id: 'cut',
    icon: 'cut',
    label: 'command.cut',
    tip: 'tip.cut',
    enabled: (context) => inModel(context) && hasBody(context.state),
    run: ({ app, ui, state }) => openFeaturePage(app, ui, newExtrude(state, 'remove'), null),
  }),
  command({
    id: 'boolean',
    icon: 'boolean',
    label: 'command.boolean',
    tip: 'tip.boolean',
    enabled: (context) => inModel(context) && hasBody(context.state),
    run: ({ app, ui, state }) => openFeaturePage(app, ui, newBoolean(state), null),
  }),
  command({
    id: 'fillet',
    icon: 'fillet',
    label: 'command.fillet',
    tip: 'tip.fillet',
    enabled: (context) => inModel(context) && hasBody(context.state),
    run: ({ app, ui, state }) => openFeaturePage(app, ui, newFillet(state), null),
  }),
];

/** The command that chooses a tool of the sketcher. */
function toolCommand(tool: SketchToolId, icon: IconName, label: MessageKey, tip: MessageKey, shortcut?: Shortcut) {
  return command({
    id: `tool.${tool}`,
    icon,
    label,
    tip,
    ...(shortcut ? { shortcut } : {}),
    enabled: inSketch,
    active: ({ uiState }) => uiState.sketchTool === tool,
    run: ({ ui }) => ui.setState({ sketchTool: tool, dimension: null }),
  });
}

/** The icon and texts of each constraint kind. */
const CONSTRAINT_LOOK: { readonly [K in ConstraintKind]: { icon: IconName; label: MessageKey; tip: MessageKey } } = {
  horizontal: { icon: 'horizontal', label: 'constraint.horizontal', tip: 'tip.constraint.horizontal' },
  vertical: { icon: 'vertical', label: 'constraint.vertical', tip: 'tip.constraint.vertical' },
  parallel: { icon: 'parallel', label: 'constraint.parallel', tip: 'tip.constraint.parallel' },
  perpendicular: { icon: 'perpendicular', label: 'constraint.perpendicular', tip: 'tip.constraint.perpendicular' },
  tangent: { icon: 'tangent', label: 'constraint.tangent', tip: 'tip.constraint.tangent' },
  equalLength: { icon: 'equalLength', label: 'constraint.equalLength', tip: 'tip.constraint.equalLength' },
  equalRadius: { icon: 'equalRadius', label: 'constraint.equalRadius', tip: 'tip.constraint.equalRadius' },
  pointOnCurve: { icon: 'pointOnCurve', label: 'constraint.pointOnCurve', tip: 'tip.constraint.pointOnCurve' },
  fix: { icon: 'fix', label: 'constraint.fix', tip: 'tip.constraint.fix' },
  coincident: { icon: 'coincident', label: 'constraint.coincident', tip: 'tip.constraint.coincident' },
  midpoint: { icon: 'midpoint', label: 'constraint.midpoint', tip: 'tip.constraint.midpoint' },
  concentric: { icon: 'concentric', label: 'constraint.concentric', tip: 'tip.constraint.concentric' },
};

/** The open sketch by name, with the objects of the model before it, or none if no sketch is open. */
function openLookup(state: AppState) {
  return state.sketch ? lookupSketch(state.sketch, viewObjects(state.views.Base)) : null;
}

/** The operations of a constraint kind on the sketch's selection. */
function selectionConstraints(kind: ConstraintKind, { state }: CommandContext) {
  const lookup = openLookup(state);
  return lookup ? constraintOps(kind, state.selection, lookup) : [];
}

const CONSTRAINT_COMMANDS: readonly Command[] = CONSTRAINT_KINDS.map((kind) =>
  command({
    id: `constraint.${kind}`,
    ...CONSTRAINT_LOOK[kind],
    enabled: (context) => inSketch(context) && selectionConstraints(kind, context).length > 0,
    run(context) {
      // All operations of one command are one batch: one step of the sketch's history.
      void context.app.actions.editSketch(selectionConstraints(kind, context));
    },
  }),
);

/** The operations that delete what can be deleted of the open sketch's selection. */
function deletable({ state }: CommandContext): readonly Op[] {
  return state.sketch ? deletionOps(state.selection, lookupSketch(state.sketch)) : [];
}

/** The operation that takes the objects of the model among the open sketch's selection into it by a derivation. */
function derivation(kind: DerivationKindSpec, { state, uiState }: CommandContext): readonly Op[] {
  const lookup = openLookup(state);
  return lookup ? derivationOps(state.selection, lookup, kind, uiState.construction) : [];
}

/** The objects of the model among the open sketch's selection that an offset takes. */
function offsetSources({ state }: CommandContext): readonly number[] {
  const lookup = openLookup(state);
  return lookup ? derivationSources(state.selection, lookup, 'offset') : [];
}

const SKETCH_COMMANDS: readonly Command[] = [
  command({
    id: 'finishSketch',
    icon: 'exitSketch',
    label: 'command.finishSketch',
    tip: 'tip.finishSketch',
    enabled: inSketch,
    run: ({ app }) => void app.actions.finishSketch(),
  }),
  command({
    id: 'cancelSketch',
    icon: 'cancel',
    label: 'command.cancelSketch',
    tip: 'tip.cancelSketch',
    enabled: inSketch,
    run: ({ app }) => void app.actions.cancelSketch(),
  }),
  toolCommand('select', 'select', 'tool.select', 'tip.tool.select'),
  toolCommand('line', 'line', 'tool.line', 'tip.tool.line', key('l')),
  toolCommand('rect', 'rect', 'tool.rect', 'tip.tool.rect', key('r')),
  toolCommand('circle', 'circle', 'tool.circle', 'tip.tool.circle', key('c')),
  toolCommand('arc', 'arc', 'tool.arc', 'tip.tool.arc', key('a')),
  toolCommand('threePointArc', 'threePointArc', 'tool.threePointArc', 'tip.tool.threePointArc'),
  toolCommand('point', 'point', 'tool.point', 'tip.tool.point', key('p')),
  toolCommand('dimension', 'dimension', 'tool.dimension', 'tip.tool.dimension', key('d')),
  toolCommand('trim', 'trim', 'tool.trim', 'tip.tool.trim', key('t')),
  command({
    id: 'construction',
    icon: 'construction',
    label: 'command.construction',
    tip: 'tip.construction',
    shortcut: key('g'),
    enabled: inSketch,
    active: ({ uiState }) => uiState.construction,
    run: ({ ui, uiState }) => ui.setState({ construction: !uiState.construction }),
  }),
  ...CONSTRAINT_COMMANDS,
  command({
    id: 'convertEntities',
    icon: 'convert',
    label: 'command.convertEntities',
    tip: 'tip.convertEntities',
    enabled: (context) => inSketch(context) && derivation({ type: 'convert' }, context).length > 0,
    run: (context) => void context.app.actions.editSketch(derivation({ type: 'convert' }, context)),
  }),
  command({
    id: 'offsetEntities',
    icon: 'offset',
    label: 'command.offsetEntities',
    tip: 'tip.offsetEntities',
    enabled: (context) => inSketch(context) && offsetSources(context).length > 0,
    run: (context) =>
      context.ui.setState({
        dimension: {
          draft: offsetDraft(offsetSources(context), context.uiState.construction),
          place: OFFSET_PAGE,
        },
      }),
  }),
  command({
    id: 'silhouetteEntities',
    icon: 'silhouette',
    label: 'command.silhouetteEntities',
    tip: 'tip.silhouetteEntities',
    enabled: (context) => inSketch(context) && derivation({ type: 'silhouette' }, context).length > 0,
    run: (context) => void context.app.actions.editSketch(derivation({ type: 'silhouette' }, context)),
  }),
  command({
    id: 'intersectionPoints',
    icon: 'pierce',
    label: 'command.intersectionPoints',
    tip: 'tip.intersectionPoints',
    enabled: (context) => inSketch(context) && derivation({ type: 'intersection' }, context).length > 0,
    run: (context) => void context.app.actions.editSketch(derivation({ type: 'intersection' }, context)),
  }),
  command({
    id: 'deleteSelection',
    icon: 'trash',
    label: 'command.deleteSelection',
    tip: 'tip.deleteSelection',
    shortcut: key(DELETE_KEY),
    enabled: (context) => inSketch(context) && deletable(context).length > 0,
    run: (context) => void context.app.actions.editSketch(deletable(context)),
  }),
];

const FEATURE_TREE_COMMANDS: readonly Command[] = [
  command({
    id: 'editFeature',
    icon: 'edit',
    label: 'command.editFeature',
    tip: 'tip.editFeature',
    enabled: (context) => inModel(context) && selectedFeature(context.state) !== null,
    run({ app, ui, state }) {
      const selected = selectedFeature(state);
      if (selected) {
        openFeaturePage(app, ui, selected.feature.spec, selected.feature.name);
      }
    },
  }),
  command({
    id: 'editSketch',
    icon: 'sketch',
    label: 'command.editSketch',
    tip: 'tip.editSketch',
    enabled: (context) => inModel(context) && selectedFeature(context.state)?.feature.spec.type === 'sketch',
    run({ app, ui, state }) {
      const selected = selectedFeature(state);
      if (selected) {
        ui.setState({ sketchTool: 'select' });
        void app.actions.openSketch(selected.feature.name);
      }
    },
  }),
  command({
    id: 'suppress',
    icon: 'suppress',
    label: 'command.suppress',
    tip: 'tip.suppress',
    enabled: (context) => inModel(context) && selectedFeature(context.state)?.feature.suppressed === false,
    run({ app, state }) {
      const selected = selectedFeature(state);
      if (selected) {
        void app.actions.edit({ type: 'suppress', feature: selected.feature.name, suppressed: true });
      }
    },
  }),
  command({
    id: 'unsuppress',
    icon: 'unsuppress',
    label: 'command.unsuppress',
    tip: 'tip.unsuppress',
    enabled: (context) => inModel(context) && selectedFeature(context.state)?.feature.suppressed === true,
    run({ app, state }) {
      const selected = selectedFeature(state);
      if (selected) {
        void app.actions.edit({ type: 'suppress', feature: selected.feature.name, suppressed: false });
      }
    },
  }),
  ...([true, false] as const).map((hidden) =>
    command({
      id: hidden ? 'hideSketch' : 'showSketch',
      icon: hidden ? 'hide' : 'show',
      label: hidden ? 'command.hideSketch' : 'command.showSketch',
      tip: hidden ? 'tip.hideSketch' : 'tip.showSketch',
      enabled(context) {
        const feature = selectedFeature(context.state)?.feature;
        return inModel(context) && feature?.spec.type === 'sketch' && feature.hidden !== hidden;
      },
      run({ app, state }) {
        const selected = selectedFeature(state);
        if (selected) {
          void app.actions.edit({ type: 'hideSketch', feature: selected.feature.name, hidden });
        }
      },
    }),
  ),
  command({
    id: 'rollbackHere',
    icon: 'rollback',
    label: 'command.rollbackHere',
    tip: 'tip.rollbackHere',
    enabled: (context) => inModel(context) && selectedFeature(context.state) !== null,
    run({ app, state }) {
      const selected = selectedFeature(state);
      if (selected) {
        void app.actions.edit({ type: 'setRollback', position: selected.index });
      }
    },
  }),
  command({
    id: 'rollbackToEnd',
    icon: 'rollback',
    label: 'command.rollbackToEnd',
    tip: 'tip.rollbackToEnd',
    enabled: (context) =>
      inModel(context) && !!context.state.part && context.state.part.rollback < context.state.part.features.length,
    run({ app, state }) {
      if (state.part) {
        void app.actions.edit({ type: 'setRollback', position: state.part.features.length });
      }
    },
  }),
  command({
    id: 'deleteFeature',
    icon: 'trash',
    label: 'command.deleteFeature',
    tip: 'tip.deleteFeature',
    shortcut: key(DELETE_KEY),
    enabled: (context) => inModel(context) && selectedFeature(context.state) !== null,
    run({ app, state }) {
      const selected = selectedFeature(state);
      if (selected) {
        void app.actions.edit({ type: 'remove', feature: selected.feature.name });
      }
    },
  }),
];

const VIEW_COMMANDS: readonly Command[] = [
  command({
    id: 'fit',
    icon: 'fit',
    label: 'command.fit',
    tip: 'tip.fit',
    shortcut: key('f'),
    enabled: ({ viewer }) => viewer !== null,
    run: ({ viewer }) => viewer?.fit(),
  }),
  command({
    id: 'normalTo',
    icon: 'normalTo',
    label: 'command.normalTo',
    tip: 'tip.normalTo',
    shortcut: key('n'),
    enabled: (context) => context.viewer !== null && inSketch(context),
    run({ viewer, state }) {
      if (viewer && state.sketch) {
        viewer.lookAt(state.sketch.frame);
      }
    },
  }),
  command({
    id: 'basePlanes',
    icon: 'planes',
    label: 'command.basePlanes',
    tip: 'tip.basePlanes',
    active: ({ uiState }) => uiState.basePlanesShown,
    run: ({ ui, uiState }) => ui.setState({ basePlanesShown: !uiState.basePlanesShown }),
  }),
  command({
    id: 'origin',
    icon: 'origin',
    label: 'command.origin',
    tip: 'tip.origin',
    active: ({ uiState }) => uiState.originShown,
    run: ({ ui, uiState }) => ui.setState({ originShown: !uiState.originShown }),
  }),
  ...STANDARD_VIEWS.map((view) =>
    command({
      id: `view.${view}`,
      icon: 'views',
      label: `view.${view}`,
      tip: 'tip.standardView',
      enabled: ({ viewer }) => viewer !== null,
      run: ({ viewer }) => viewer?.showStandardView(view),
    }),
  ),
];

/** Whether the kernel is stopped under the debugger. */
function debugStopped({ debug }: CommandContext): boolean {
  return debug?.state.status === 'stopped';
}

/**
 * The commands of the debugger of the kernel: run, stop and step the kernel while the Debug tab is open. The keys are
 * those of common debuggers (F5 continue, F6 pause, F10 step over, F11 step into, Shift+F11 step out).
 */
const DEBUG_COMMANDS: readonly Command[] = [
  command({
    id: 'debug.continue',
    icon: 'continue',
    label: 'command.debugContinue',
    tip: 'tip.debugContinue',
    shortcut: key('f5'),
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.continue(),
  }),
  command({
    id: 'debug.pause',
    icon: 'pause',
    label: 'command.debugPause',
    tip: 'tip.debugPause',
    shortcut: key('f6'),
    enabled: ({ debug }) => debug?.state.status === 'running',
    run: ({ debug }) => void debug?.debugger.actions.pause(),
  }),
  command({
    id: 'debug.stepOver',
    icon: 'stepOver',
    label: 'command.debugStepOver',
    tip: 'tip.debugStepOver',
    shortcut: key('f10'),
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.stepOver(),
  }),
  command({
    id: 'debug.stepInto',
    icon: 'stepInto',
    label: 'command.debugStepInto',
    tip: 'tip.debugStepInto',
    shortcut: key('f11'),
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.stepInto(),
  }),
  command({
    id: 'debug.stepOut',
    icon: 'stepOut',
    label: 'command.debugStepOut',
    tip: 'tip.debugStepOut',
    shortcut: STEP_OUT_SHORTCUT,
    enabled: debugStopped,
    run: ({ debug }) => void debug?.debugger.actions.stepOut(),
  }),
  command({
    id: 'xray',
    icon: 'xray',
    label: 'command.xray',
    tip: 'tip.xray',
    active: ({ uiState }) => uiState.xrayOpen,
    run: ({ ui, uiState }) => ui.setState({ xrayOpen: !uiState.xrayOpen }),
  }),
  command({
    id: 'debug.hideModel',
    icon: 'hide',
    label: 'command.debugHideModel',
    tip: 'tip.debugHideModel',
    active: ({ uiState }) => uiState.debugModelHidden,
    run: ({ ui, uiState }) => ui.setState({ debugModelHidden: !uiState.debugModelHidden }),
  }),
];

/** The tests that changed in the last run of the part tests. */
function changedTests({ partTests }: CommandContext): string[] {
  return partTests?.state.report?.tests.filter((t) => t.verdict === 'changed').map((t) => t.test) ?? [];
}

/**
 * The commands of the part tests on the Debug tab: show them (and run them the first time), keep the open part as a
 * new test, and approve every changed test.
 */
const PART_TEST_COMMANDS: readonly Command[] = [
  command({
    id: 'tests.show',
    icon: 'tests',
    label: 'command.partTests',
    tip: 'tip.partTests',
    enabled: ({ partTests }) => partTests !== null,
    active: ({ uiState }) => uiState.debugColumn === 'tests',
    run({ ui, uiState, partTests }) {
      if (uiState.debugColumn === 'tests') {
        void partTests?.partTests.actions.run();
      }
      ui.setState({ debugColumn: 'tests' });
    },
  }),
  command({
    id: 'tests.save',
    icon: 'save',
    label: 'command.saveAsTest',
    tip: 'tip.saveAsTest',
    enabled: (context) =>
      context.partTests !== null && inModel(context) && (context.state.part?.features.length ?? 0) > 0,
    run({ ui, partTests }) {
      ui.setState({ debugColumn: 'tests' });
      partTests?.partTests.actions.startDraft();
    },
  }),
  command({
    id: 'tests.approve',
    icon: 'ok',
    label: 'command.approveChanged',
    tip: 'tip.approveChanged',
    enabled: (context) => context.partTests?.state.status === 'idle' && changedTests(context).length > 0,
    run: (context) => void context.partTests?.partTests.actions.approve(changedTests(context)),
  }),
];

/** Every command. */
export const COMMANDS: readonly Command[] = [
  ...FILE_COMMANDS,
  ...FEATURE_COMMANDS,
  ...SKETCH_COMMANDS,
  ...FEATURE_TREE_COMMANDS,
  ...VIEW_COMMANDS,
  ...DEBUG_COMMANDS,
  ...PART_TEST_COMMANDS,
];

const BY_ID = new Map(COMMANDS.map((entry) => [entry.id, entry]));

/**
 * The command with an id.
 *
 * # Preconditions
 * `id` is the id of a command of the registry.
 */
export function commandById(id: string): Command {
  const found = BY_ID.get(id);
  if (!found) {
    throw new Error(`no command ${id}`);
  }
  return found;
}

/** A separator between groups of commands in the command toolbar. */
export const SEPARATOR = '|';

/** The commands of each tab of the command toolbar, in order. */
export const COMMAND_TABS: { readonly [T in CommandTab]: readonly string[] } = {
  debug: [
    'debug.continue',
    'debug.pause',
    SEPARATOR,
    'debug.stepOver',
    'debug.stepInto',
    'debug.stepOut',
    SEPARATOR,
    'debug.hideModel',
    SEPARATOR,
    'tests.show',
    'tests.save',
    'tests.approve',
  ],
  evaluate: ['xray'],
  features: ['sketch', SEPARATOR, 'extrude', 'cut', 'boolean', 'fillet'],
  sketch: [
    'finishSketch',
    SEPARATOR,
    'tool.select',
    'tool.line',
    'tool.rect',
    'tool.circle',
    'tool.arc',
    'tool.threePointArc',
    'tool.point',
    SEPARATOR,
    'tool.dimension',
    ...CONSTRAINT_KINDS.map((kind) => `constraint.${kind}`),
    SEPARATOR,
    'tool.trim',
    'convertEntities',
    'offsetEntities',
    'silhouetteEntities',
    'intersectionPoints',
    'construction',
    'deleteSelection',
  ],
};

/** The commands of the title bar. */
export const TITLE_COMMANDS: readonly string[] = [
  'newPart',
  'openPart',
  'savePart',
  SEPARATOR,
  'undo',
  'redo',
  SEPARATOR,
  'bugReport',
];

/** The commands of the context menu of a feature in the tree. */
export const FEATURE_MENU: readonly string[] = [
  'editFeature',
  'editSketch',
  'hideSketch',
  'showSketch',
  'suppress',
  'unsuppress',
  'rollbackHere',
  'rollbackToEnd',
  'deleteFeature',
];

/** The commands of the context menu of the 3D view, by mode. */
export const VIEW_MENU: readonly string[] = ['fit', ...STANDARD_VIEW_COMMANDS];

/** The commands of the context menu of the 3D view opened on a base plane or a planar face of the model. */
export const PLANE_MENU: readonly string[] = ['sketch', SEPARATOR, ...VIEW_MENU];
